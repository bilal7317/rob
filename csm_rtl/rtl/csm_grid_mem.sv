// ============================================================================
// csm_grid_mem.sv - grid_mem of the C model (ip/s2dip_build.c) as the banked
// correlation memory of CSM_Grid_Memory_Datapath.svg.
//
// Cells: 7 bits, flattened address A = row*wstep + col (22 bits).
// Packing: word = floor(A/5), cell = A mod 5, bank = word mod 8,
//          bank address = floor(word/8). 8 banks x 40-bit words x BANK_DEPTH.
// One physical access = 8 consecutive words (one per bank) = a 40-cell
// window starting at word w0: bank b holds window word j = (b - w0) mod 8 at
// address (w0>>3) + (b < w0 mod 8). 320 physical bits per access.
//
// Row tags ("epoch / row-valid"): each row has a TAG_W-bit tag; a row reads
// as zero unless its tag equals the epoch. new_epoch at every match start
// makes every row empty at once; when the epoch wraps, all tags are swept to
// zero (as the C model's memset) and the epoch restarts at 1. Two tag RAM
// copies give the scorer the tags of row and row+1 in the same cycle (a lane
// group may cross a row end: C model flattened-address semantics).
//
// Writer port: beat commands, RMW pipeline, 1 beat/cycle without hazards:
//   op MAX : cell = force ? data : max(old, data)  where mask
//   op ZERO: cell = 0                               where mask (row clear)
//   op READ: return the window (smear-skip test)
// A beat stalls while an in-flight beat (not yet written) overlaps its 8
// words. Scorer port: window + tag flags of row0 / row0+1, latency GRID_LAT.
// ============================================================================
module csm_grid_mem
  import csm_pkg::*;
#(
  parameter int TAG_W = 32
) (
  input  logic          clk,
  input  logic          rst,
  input  logic          search,        // 1: scorer owns the read port
  input  logic          new_epoch,
  output logic          busy,          // tag sweep running
  // writer beats
  input  logic          wc_valid,
  output logic          wc_ready,
  input  logic [1:0]    wc_op,
  input  logic [19:0]   wc_w0,
  input  logic [39:0]   wc_mask,
  input  logic [279:0]  wc_data,
  input  logic [39:0]   wc_force,
  output logic          wr_rvalid,
  output logic [279:0]  wr_rdata,
  output logic          rmw_idle,
  // writer tags
  input  logic [10:0]   wt_raddr,
  output logic          wt_ok,         // TAGW_LAT after wt_raddr
  input  logic          wt_we,
  input  logic [10:0]   wt_waddr,
  // scorer reads
  input  logic [19:0]   sr_w0,
  input  logic [10:0]   sr_row,
  output logic [279:0]  sr_win,        // GRID_LAT after sr_w0
  output logic          sr_tag_a,      // tag(row0)   == epoch
  output logic          sr_tag_b,      // tag(row0+1) == epoch
  // trace
  input  logic          trace_grid,
  input  logic [10:0]   tr_width,
  input  logic [10:0]   tr_wstep
);
  localparam logic [1:0] OP_MAX = 2'd0, OP_ZERO = 2'd1, OP_READ = 2'd2;
  localparam int BAW = $clog2(BANK_DEPTH);

  // ---------------------------------------------------------------- epoch
  logic [TAG_W-1:0] epoch;
  logic             sweep;
  logic [10:0]      sweep_a;
  logic             epoch_ones;    // == (epoch == '1): wrap test without the incrementer
  assign busy = sweep;

  always_ff @(posedge clk) begin
    if (rst) begin
      epoch   <= '0;
      epoch_ones <= 1'b0;
      sweep   <= 1'b1;
      sweep_a <= '0;
    end else begin
      if (sweep) begin
        sweep_a <= sweep_a + 1'b1;
        if (sweep_a == 11'h7FF) sweep <= 1'b0;
      end else if (new_epoch) begin
        if (epoch_ones) begin
          epoch   <= {{(TAG_W-1){1'b0}}, 1'b1};
          epoch_ones <= (TAG_W == 1);
          sweep   <= 1'b1;
          sweep_a <= '0;
        end else begin
          epoch <= epoch + 1'b1;
          epoch_ones <= (~epoch == TAG_W'(1));          // next epoch is all ones
        end
      end
    end
  end

  // Read pipeline (GRID_LAT = AREG+BLAT+1 = 7): issue t, AREG bank address
  // registers (the 141-deep M20K cascade has a large address fan-out), BLAT
  // RAM cycles (address register + output registers for the cascade mux),
  // window register. Write: merged in the window cycle, WREG write register
  // stages, RAM write at the next edge.
  localparam int AREG = 2;                 // address register stages (fan-out to 141 M20K)
  localparam int BLAT = 4;                 // bank RAM read latency (cascade output mux)
  localparam int WREG = 3;                 // write register stages (RAM -> merge -> RAM)
  localparam int WIN  = AREG + BLAT + 1;   // = GRID_LAT (window register)
  localparam int PD   = WIN + WREG;        // meta stages up to the write registers
  localparam int HZ   = WIN + WREG - AREG; // in-flight beats whose writes a new read could miss

  // ---------------------------------------------------------------- tags
  logic             tg_we;
  logic [10:0]      tg_wa;
  logic [TAG_W-1:0] tg_wd, tga_q, tgb_q;
  logic [10:0]      tga_ra, tgb_ra;
  assign tg_we  = sweep || wt_we;
  assign tg_wa  = sweep ? sweep_a : wt_waddr;
  assign tg_wd  = sweep ? '0 : epoch;
  logic [10:0] tga_p [AREG], tgb_p [AREG];
  always_ff @(posedge clk) begin            // address registers, aligned with the banks
    tga_p[0] <= search ? sr_row : wt_raddr;
    tgb_p[0] <= sr_row + 1'b1;
    for (int i = 1; i < AREG; i++) begin tga_p[i] <= tga_p[i-1]; tgb_p[i] <= tgb_p[i-1]; end
  end
  assign tga_ra = tga_p[AREG-1];
  assign tgb_ra = tgb_p[AREG-1];
  csm_ram_sdp #(.W(TAG_W), .D(2048), .LAT(BLAT)) u_tag_a (
    .clk, .we(tg_we), .waddr(tg_wa), .wdata(tg_wd), .raddr(tga_ra), .rdata(tga_q));
  csm_ram_sdp #(.W(TAG_W), .D(2048), .LAT(BLAT)) u_tag_b (
    .clk, .we(tg_we), .waddr(tg_wa), .wdata(tg_wd), .raddr(tgb_ra), .rdata(tgb_q));
  always_ff @(posedge clk) begin
    sr_tag_a <= (tga_q == epoch);
    sr_tag_b <= (tgb_q == epoch);
  end
  assign wt_ok = sr_tag_a;

  // ---------------------------------------------------------------- command queue
  // 2-entry register queue: decouples the writer's beat logic from the hazard
  // check, and the head (h_*) is a register (not an MLAB read) for timing
  localparam int CW = 2 + 20 + 40 + 280 + 40;
  logic          cq_v0, cq_v1, cq_pop, cq_push;
  logic [CW-1:0] cq_e0, cq_e1, cq_in;
  logic          cq_empty, cq_full;
  logic [1:0]    h_op;
  logic [19:0]   h_w0;
  logic [39:0]   h_mask, h_force;
  logic [279:0]  h_data;
  // input register stage ir: the writer's beat (built combinationally from its
  // emitter state) is registered before the queue (timing). Ready comes from
  // registers only: refused while ir is full and the queue is full.
  logic          ir_v;
  logic [CW-1:0] ir_e;
  logic [16:0]   ir_b;
  wire           wc_acc = wc_valid && wc_ready;
  assign cq_in    = ir_e;
  assign cq_empty = !cq_v0;
  assign cq_full  = cq_v1;
  assign cq_push  = ir_v && (!cq_v1 || cq_pop);          // ir moves into the queue
  always_ff @(posedge clk) begin
    if (rst) ir_v <= 1'b0;
    else if (wc_acc) ir_v <= 1'b1;
    else if (cq_push) ir_v <= 1'b0;
    if (wc_acc) begin
      ir_e <= {wc_op, wc_w0, wc_mask, wc_data, wc_force};
      ir_b <= wc_w0[19:3] + 17'd1;
    end
  end
  assign {h_op, h_w0, h_mask, h_data, h_force} = cq_e0;
  // window index + 1 of each queued beat (w0 = 8*B + x), computed at entry so the
  // overlap test below needs no subtraction
  logic [16:0] cq_b0, cq_b1, in_b1;
  assign in_b1 = ir_b;
  assign wc_ready = !(ir_v && cq_v1) && !search;
  always_ff @(posedge clk) begin
    if (rst) begin
      cq_v0 <= 1'b0; cq_v1 <= 1'b0;
    end else begin
      case ({cq_push, cq_pop})
        2'b10: if (!cq_v0) begin cq_v0 <= 1'b1; cq_e0 <= cq_in; cq_b0 <= in_b1; end
               else        begin cq_v1 <= 1'b1; cq_e1 <= cq_in; cq_b1 <= in_b1; end
        2'b01: begin cq_v0 <= cq_v1; cq_e0 <= cq_e1; cq_b0 <= cq_b1; cq_v1 <= 1'b0; end
        2'b11: if (cq_v1)  begin cq_e0 <= cq_e1; cq_b0 <= cq_b1; cq_e1 <= cq_in; cq_b1 <= in_b1; end
               else        begin cq_e0 <= cq_in; cq_b0 <= in_b1; end
        default: ;
      endcase
    end
  end

  // ---------------------------------------------------------------- RMW pipeline
  logic        pv    [1:PD];
  logic [1:0]  pop_  [1:PD];
  logic [19:0] pw0   [1:PD];
  logic [16:0] pb1   [1:PD];                // window index + 1 of each stage
  logic [39:0] pmask [1:PD];
  logic [39:0] pfrc  [1:PD];
  logic [279:0] pdat [1:PD];

  // |a - b| < 8 for a = 8A + x, b = 8B + y (0 <= x, y < 8):
  //   A == B, or A == B+1 and x < y, or B == A+1 and x > y
  // a1 = A + 1, b1 = B + 1 precomputed: equality compares only (timing)
  function automatic logic near(input logic [19:0] a, input logic [16:0] a1,
                                input logic [19:0] b, input logic [16:0] b1);
    return (a[19:3] == b[19:3]) ||
           ((a[19:3] == b1) && (a[2:0] < b[2:0])) ||
           ((b[19:3] == a1) && (a[2:0] > b[2:0]));
  endfunction

  // a beat issued at t reads the RAM at edge t+AREG+1; a beat issued at t0
  // writes at edge t0+WIN+WREG+1: the HZ previous beats may still be unwritten,
  // an overlap with any of them stalls the queue head
  // The check is computed one cycle ahead and registered (timing):
  //   h0: head  vs in-flight beats,  h1: 2nd entry vs in-flight beats + head.
  // Next cycle the head is the old head (no pop: h0) or the old 2nd entry
  // (pop: h1); the beats in flight then are a subset of those checked (plus
  // the popped head for h1), so the registered result is exact or safe.
  // A head that entered an empty queue waits one cycle for its check.
  logic h0_c, h1_c, h0_r, h1_r, popped_r, fresh_r, hazard;
  logic [19:0] e1_w0;
  logic [1:0]  e1_op;
  assign e1_op = cq_e1[CW-1 -: 2];
  assign e1_w0 = cq_e1[CW-3 -: 20];
  always_comb begin
    h0_c = 1'b0;
    h1_c = cq_v0 && (h_op != OP_READ) && near(e1_w0, cq_b1, h_w0, cq_b0);
    for (int i = 1; i <= HZ; i++)
      if (pv[i] && pop_[i] != OP_READ) begin
        if (near(h_w0, cq_b0, pw0[i], pb1[i]))  h0_c = 1'b1;
        if (near(e1_w0, cq_b1, pw0[i], pb1[i])) h1_c = 1'b1;
      end
  end
  always_ff @(posedge clk) begin
    h0_r     <= h0_c;
    h1_r     <= h1_c;
    popped_r <= cq_pop;
    fresh_r  <= rst || (!cq_v0) || (cq_pop && !cq_v1);   // next head not yet checked
  end
  assign hazard   = fresh_r || (popped_r ? h1_r : h0_r);
  assign cq_pop   = !cq_empty && !hazard && !search && !sweep;
  wire   issue_w  = cq_pop;
  logic  any_v;
  always_comb begin
    any_v = 1'b0;
    for (int i = 1; i <= PD; i++) any_v = any_v | pv[i];
  end
  assign rmw_idle = cq_empty && !any_v && !ir_v && !(wc_valid && wc_ready);

  always_ff @(posedge clk) begin
    if (rst) begin
      for (int i = 1; i <= PD; i++) pv[i] <= 1'b0;
    end else begin
      pv[1] <= issue_w;
      for (int i = 2; i <= PD; i++) pv[i] <= pv[i-1];
    end
    pop_[1] <= h_op; pw0[1] <= h_w0; pb1[1] <= cq_b0; pmask[1] <= h_mask; pfrc[1] <= h_force; pdat[1] <= h_data;
    for (int i = 2; i <= PD; i++) begin
      pop_[i] <= pop_[i-1]; pw0[i] <= pw0[i-1]; pb1[i] <= pb1[i-1]; pmask[i] <= pmask[i-1];
      pfrc[i] <= pfrc[i-1]; pdat[i] <= pdat[i-1];
    end
  end

  // ---------------------------------------------------------------- banks
  logic [19:0]    rd_w0;
  logic [19:0]    rw0 [1:WIN];                // window base of any read, per stage
  logic [BAW-1:0] b_ra [N_BANKS];
  logic [BAW-1:0] b_wa [N_BANKS];
  logic [39:0]    b_q  [N_BANKS];
  logic [39:0]    b_wd [N_BANKS];
  logic           b_we [N_BANKS];
  assign rd_w0 = search ? sr_w0 : h_w0;

  function automatic logic [BAW-1:0] baddr(input logic [19:0] w0, input int b);
    return BAW'(w0 >> 3) + ((3'(b) < w0[2:0]) ? BAW'(1) : BAW'(0));
  endfunction

  always_ff @(posedge clk) begin
    rw0[1] <= rd_w0;
    for (int i = 2; i <= WIN; i++) rw0[i] <= rw0[i-1];
  end

  generate for (genvar b = 0; b < N_BANKS; b++) begin : g_bank
    logic [BAW-1:0] ra_p [AREG];
    always_ff @(posedge clk) begin                            // address registers
      ra_p[0] <= baddr(rd_w0, b);
      for (int i = 1; i < AREG; i++) ra_p[i] <= ra_p[i-1];
    end
    assign b_ra[b] = ra_p[AREG-1];
    csm_ram_sdp #(.W(40), .D(BANK_DEPTH), .LAT(BLAT)) u_ram (
      .clk, .we(b_we[b]), .waddr(b_wa[b]), .wdata(b_wd[b]), .raddr(b_ra[b]), .rdata(b_q[b]));
  end endgenerate

  // window = 8 words starting at the read's w0, registered (cycle WIN)
  logic [279:0] winr;
  always_ff @(posedge clk) begin
    for (int j = 0; j < N_BANKS; j++)
      winr[35*j +: 35] <= b_q[3'(rw0[WIN-1][2:0] + 3'(j))][34:0];
  end
  assign sr_win    = winr;
  assign wr_rdata  = winr;
  assign wr_rvalid = pv[WIN] && (pop_[WIN] == OP_READ);

  // merge (cycle WIN), write registers (cycle WIN+1), RAM write at the next edge
  logic [279:0] merged;
  always_comb begin
    for (int c = 0; c < WIN_CELLS; c++) begin
      logic [6:0] o, d;
      o = winr[7*c +: 7];
      d = pdat[WIN][7*c +: 7];
      if (!pmask[WIN][c])            merged[7*c +: 7] = o;
      else if (pfrc[WIN][c])         merged[7*c +: 7] = d;
      else if (pop_[WIN] == OP_ZERO) merged[7*c +: 7] = 7'd0;
      else                           merged[7*c +: 7] = (d > o) ? d : o;
    end
  end
  logic           w_we [WREG][N_BANKS];
  logic [BAW-1:0] w_wa [WREG][N_BANKS];
  logic [39:0]    w_wd [WREG][N_BANKS];
  always_ff @(posedge clk) begin
    for (int b = 0; b < N_BANKS; b++) begin
      w_we[0][b] <= !rst && pv[WIN] && (pop_[WIN] != OP_READ);
      w_wa[0][b] <= baddr(pw0[WIN], b);
      w_wd[0][b] <= {5'd0, merged[35*(3'(3'(b) - pw0[WIN][2:0])) +: 35]};
      for (int i = 1; i < WREG; i++) begin
        w_we[i][b] <= !rst && w_we[i-1][b];
        w_wa[i][b] <= w_wa[i-1][b];
        w_wd[i][b] <= w_wd[i-1][b];
      end
    end
  end
  always_comb for (int b = 0; b < N_BANKS; b++) begin
    b_we[b] = w_we[WREG-1][b];
    b_wa[b] = w_wa[WREG-1][b];
    b_wd[b] = w_wd[WREG-1][b];
  end

`ifdef CSM_TRACE
  // ---------------------------------------------------------------- trace
  // Shadow of every bank write and tag write, to hash the grid as the
  // scorer sees it (C model: grid_hash in s2dip_top.c).
  localparam int SH_CELLS = BANK_DEPTH * N_BANKS * CELLS_PER_WORD;
  logic [6:0]       shadow [0:SH_CELLS-1];
  logic [TAG_W-1:0] stag   [0:2047];
  always_ff @(posedge clk) begin
    for (int b = 0; b < N_BANKS; b++)
      if (b_we[b] && int'(b_wa[b]) < BANK_DEPTH)
        for (int c = 0; c < CELLS_PER_WORD; c++)
          shadow[(int'(b_wa[b]) * N_BANKS + b) * CELLS_PER_WORD + c] <= b_wd[b][7*c +: 7];
    if (tg_we) stag[tg_wa] <= tg_wd;
  end
  function automatic longint grid_hash(input int width, input int wstep);
    logic [63:0] h;
    logic [7:0]  v;
    h = FNV_OFF;
    for (int row = 0; row < width; row++) begin
      for (int c = 0; c < width; c++) begin
        v = (stag[row] == epoch) ? {1'b0, shadow[row * wstep + c]} : 8'd0;
        h = (h ^ {56'd0, v}) * FNV_PRIME;
      end
    end
    return h;
  endfunction
  always_ff @(posedge clk) if (trace_grid) csm_dpi_grid(grid_hash(int'(tr_width), int'(tr_wstep)));
`endif
endmodule
