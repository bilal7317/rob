// ============================================================================
// csm_offset_gen.sv - offset_gen of the C model (ip/s2dip_search.c).
//
// LOCAL (once per match): new scan in its own frame
//   lok[i] = code != none;  lx, ly = rsr(rc * cos/sin(beam_angle(i)), 30)
// TABLE (once per angle th):
//   ox = rsr(cs*lx - sn*ly, 46),  oy = rsr(sn*lx + cs*ly, 46)
//   off = ox + oy*wstep                                    (C: int64)
// Table entry (2048 x 50 bits): {lok, reach, off[23:0], oq[12:0], orr[10:0]}
//   reach: some lane of some group can hit the grid. idx_k = base0 + off +
//          k*step with base0 in [0,size), k*step <= 30, so a lane can be in
//          [0,size) only if -(size+30) < off < size. Otherwise every lane is
//          off the grid (the C model skips them one by one: same sums).
//          Within reach |off| < 2^22+30, so 24 bits signed are exact
//          ("24-bit signed + valid" of the envelope).
//   oq, orr: off = oq*wstep + orr, 0 <= orr < wstep (floor division). The
//          scorer derives the row of each lane from them without dividing.
//          q' = (off * inv) >>> 32, inv = floor(2^32/wstep)+1, is q or q+-1
//          (|off| < 2^23, error < 2^-9); one correction step makes it exact.
// Widths: lx, ly 34 b; products 66 b; ox, oy 21 b (|.| <= 2^17+1).
// The trace hash (OFFSETS line) is over off of every lok beam, as the C model.
// ============================================================================
module csm_offset_gen
  import csm_pkg::*;
(
  input  logic               clk,
  input  logic               rst,
  input  logic               clr,
  input  logic               start_local,
  input  logic               start_table,
  input  logic [4:0]         new_slot,
  input  logic [31:0]        th,
  input  logic [11:0]        n_beams,
  input  logic [31:0]        beam0,
  input  logic [63:0]        beam_inc,
  input  logic [31:0]        r2c,
  input  geom_t              g,
  output logic               busy,
  // scan store and trig ports
  output logic [15:0]        st_addr,
  input  logic [15:0]        st_data,
  output logic [31:0]        trig_angle,
  input  logic signed [31:0] trig_cs,
  input  logic signed [31:0] trig_sn,
  // table read port (scorer), latency RAM_LAT
  input  logic [10:0]        tb_raddr,
  output logic [49:0]        tb_rdata,
  // counter
  output logic [31:0]        cnt_offsets
);
  localparam int POLAR_LAT = 9;
  localparam int LOC_LAT   = TRIG_LAT + POLAR_LAT + 1; // issue -> local write (+1: wdata register)
  typedef enum logic [2:0] {S_IDLE, S_LOC, S_LDRAIN, S_TTRIG, S_TAB, S_TDRAIN} st_t;
  st_t st;
  logic [11:0] nb, i;
  logic [11:0] left;   // nb-1-i while in S_LOC / S_TAB
  logic        last;   // registered (i + 1 == nb)
  logic [63:0] acc;
  logic [4:0]  sl;
  logic [31:0] thr;
  logic [3:0]  tw;
  logic [5:0]  dr;
  logic signed [31:0] tcs, tsn;

  assign busy = (st != S_IDLE);
  assign st_addr = {sl, i[10:0]};
  assign trig_angle = (st == S_LOC) ? beam0 + acc[63:32] : thr;

  // ================================================================ LOCAL
  logic [15:0] code_d, code_o;
  logic signed [33:0] lxr, lyr;
  logic        lv;
  logic [10:0] lbeam;
  wire  loc_issue = (st == S_LOC);
  csm_delay #(.W(16), .N(TRIG_LAT - STORE_LAT)) u_dcode (.clk, .rst(1'b0), .d(st_data), .q(code_d));
  csm_polar u_polar (.clk, .code(code_d), .cs(trig_cs), .sn(trig_sn), .r2c, .xr(lxr), .yr(lyr));
  csm_delay #(.W(1), .N(LOC_LAT), .RST(1)) u_lv (.clk, .rst, .d(loc_issue), .q(lv));
  csm_delay #(.W(11), .N(LOC_LAT)) u_lb (.clk, .rst(1'b0), .d(i[10:0]), .q(lbeam));
  csm_delay #(.W(16), .N(POLAR_LAT)) u_lc (.clk, .rst(1'b0), .d(code_d), .q(code_o));

  logic [68:0] loc_q;
  logic [68:0] loc_wd;   // write-data register before u_local (no reset: retimable)
  always_ff @(posedge clk) loc_wd <= {code_o != RANGE_NONE, lxr, lyr};
  logic [10:0] loc_ra;
  csm_ram_sdp #(.W(69), .D(MAX_BEAMS), .LAT(RAM_LAT)) u_local (
    .clk, .we(lv), .waddr(lbeam), .wdata(loc_wd),
    .raddr(loc_ra), .rdata(loc_q));

  // ================================================================ TABLE
  // t0: local read address; t2: {lok, lx, ly}
  wire tab_issue = (st == S_TAB);
  assign loc_ra = i[10:0];
  logic        lok2;
  logic signed [33:0] lx2, ly2;
  assign {lok2, lx2, ly2} = loc_q;

  // stage times (cycles after the local-RAM read address, data at t2)
  localparam int ML = 5;                     // 32x34 products (multi-DSP + adder)
  localparam int OL = 4;                     // oy * wstep
  localparam int QL = 5;                     // off * inv (2 DSPs + soft adder register)
  localparam int WL = 4;                     // q' * wstep
  localparam int TP = RAM_LAT + ML;          // products
  localparam int TO = TP + 2;                // ox, oy (difference, then rounding)
  localparam int TF = TO + OL + 1;           // off, reach
  localparam int TQ = TF + QL;               // q'
  localparam int TW = TQ + WL;               // q' * wstep
  localparam int TAB_LAT = TW + 2;           // remainder reg, corrected oq/orr -> table write
  logic signed [65:0] p_cx, p_sy, p_sx, p_cy;
  csm_mul #(.AW(32), .BW(34), .LAT(ML)) u_cx (.clk, .a(tcs), .b(lx2), .p(p_cx));
  csm_mul #(.AW(32), .BW(34), .LAT(ML)) u_sy (.clk, .a(tsn), .b(ly2), .p(p_sy));
  csm_mul #(.AW(32), .BW(34), .LAT(ML)) u_sx (.clk, .a(tsn), .b(lx2), .p(p_sx));
  csm_mul #(.AW(32), .BW(34), .LAT(ML)) u_cy (.clk, .a(tcs), .b(ly2), .p(p_cy));
  // TO: ox = rsr(cs*lx - sn*ly, 46), oy = rsr(sn*lx + cs*ly, 46)
  logic signed [66:0] dx_r, dy_r;
  logic signed [20:0] ox7, oy7;
  always_ff @(posedge clk) begin
    dx_r <= 67'(p_cx) - 67'(p_sy);
    dy_r <= 67'(p_sx) + 67'(p_cy);
    ox7  <= 21'((dx_r + 67'sd35184372088832) >>> 46);
    oy7  <= 21'((dy_r + 67'sd35184372088832) >>> 46);
  end
  // TO -> TF: off = ox + oy*wstep (34 b exact), reach
  logic signed [32:0] p_oyw;
  csm_mul #(.AW(21), .BW(12), .LAT(OL)) u_oyw (.clk, .a(oy7), .b({1'b0, g.wstep}), .p(p_oyw));
  logic signed [20:0] ox10;
  csm_delay #(.W(21), .N(OL)) u_dox (.clk, .rst(1'b0), .d(ox7), .q(ox10));
  logic signed [33:0] off11;
  logic               reach11;
  always_ff @(posedge clk) off11 <= 34'(ox10) + 34'(p_oyw);
  logic signed [33:0] gsz;
  assign gsz     = $signed({12'd0, g.size});
  assign reach11 = (off11 > -(gsz + 34'sd30)) && (off11 < gsz);
  // TF -> TQ: q' = (off * inv) >>> 32
  logic signed [52:0] p_q;
  csm_mul #(.AW(24), .BW(29), .LAT(QL)) u_q (.clk, .a(off11[23:0]), .b({1'b0, g.inv}), .p(p_q));
  logic signed [23:0] off14;
  logic               reach14;
  csm_delay #(.W(25), .N(QL)) u_doff (.clk, .rst(1'b0), .d({reach11, off11[23:0]}), .q({reach14, off14}));
  logic signed [13:0] q14;
  assign q14 = 14'(p_q >>> 32);
  // TQ -> TW: r = off - q'*wstep; TAB_LAT: one correction step, registered
  logic signed [25:0] p_qw;
  csm_mul #(.AW(14), .BW(12), .LAT(WL)) u_qw (.clk, .a(q14), .b({1'b0, g.wstep}), .p(p_qw));
  logic signed [13:0] q17;
  logic signed [23:0] off17;
  logic               reach17;
  csm_delay #(.W(39), .N(WL)) u_dq (.clk, .rst(1'b0), .d({q14, reach14, off14}), .q({q17, reach17, off17}));
  logic signed [25:0] r17;
  logic signed [13:0] oq_c, oq, q18;
  logic [10:0]        orr_c, orr;
  logic signed [23:0] off_t, off18;
  logic               reach_t, reach18;
  always_ff @(posedge clk) begin               // remainder registered (DSP -> RAM path)
    r17     <= 26'(off17) - p_qw;
    q18     <= q17;
    off18   <= off17;
    reach18 <= reach17;
  end
  always_comb begin
    if (r17 < 0) begin
      oq_c  = q18 - 14'sd1;
      orr_c = 11'(r17 + $signed({15'd0, g.wstep}));
    end else if (r17 >= $signed({15'd0, g.wstep})) begin
      oq_c  = q18 + 14'sd1;
      orr_c = 11'(r17 - $signed({15'd0, g.wstep}));
    end else begin
      oq_c  = q18;
      orr_c = 11'(r17);
    end
  end
  always_ff @(posedge clk) begin
    oq <= oq_c; orr <= orr_c; off_t <= off18; reach_t <= reach18;
  end
  // valid / beam / lok alongside
  logic        tv11, tv17, lok17;
  csm_delay #(.W(1), .N(TF), .RST(1)) u_tv11 (.clk, .rst, .d(tab_issue), .q(tv11));
  csm_delay #(.W(1), .N(TAB_LAT), .RST(1)) u_tv (.clk, .rst, .d(tab_issue), .q(tv17));
  csm_delay #(.W(1), .N(TAB_LAT - RAM_LAT)) u_tb (.clk, .rst(1'b0), .d(lok2), .q(lok17));
  logic [10:0] tbeam17;
  csm_delay #(.W(11), .N(TAB_LAT)) u_tbeam (.clk, .rst(1'b0), .d(i[10:0]), .q(tbeam17));
  logic lok11;
  csm_delay #(.W(1), .N(TF - RAM_LAT)) u_lok11 (.clk, .rst(1'b0), .d(lok2), .q(lok11));

  csm_ram_sdp #(.W(50), .D(MAX_BEAMS), .LAT(RAM_LAT)) u_table (
    .clk, .we(tv17), .waddr(tbeam17), .wdata({lok17, reach_t, off_t, oq[12:0], orr}),
    .raddr(tb_raddr), .rdata(tb_rdata));

`ifdef CSM_TRACE
  logic [63:0] thash;
  always_ff @(posedge clk) begin
    if (st == S_TTRIG) thash <= 64'd0;
    else if (tv11 && lok11)
      thash <= fnv_bytes((thash == 0) ? FNV_OFF : thash, 64'(off11), 8);
  end
`endif

  // ================================================================ control
  always_ff @(posedge clk) begin
    if (rst || clr) begin
      st <= S_IDLE;
      if (clr) cnt_offsets <= '0;
    end else begin
      case (st)
        S_IDLE: begin
          if (start_local) begin
            sl <= new_slot; nb <= n_beams; i <= '0; acc <= '0; st <= S_LOC;
            left <= n_beams - 12'd1; last <= (n_beams == 12'd1);
          end else if (start_table) begin
            thr <= th; nb <= n_beams; i <= '0; tw <= '0; st <= S_TTRIG;
            left <= n_beams - 12'd1; last <= (n_beams == 12'd1);
          end
        end
        S_LOC: begin
          acc  <= acc + beam_inc;
          i    <= i + 1'b1;
          left <= left - 12'd1;
          last <= (left == 12'd1);
          if (last) begin st <= S_LDRAIN; dr <= '0; end
        end
        S_LDRAIN: begin
          dr <= dr + 1'b1;
          if (dr == 6'(LOC_LAT + 1)) st <= S_IDLE;
        end
        S_TTRIG: begin                      // trig latency for th
          tw <= tw + 1'b1;
          if (tw == 4'(TRIG_LAT)) begin
            tcs <= trig_cs; tsn <= trig_sn; st <= S_TAB;
          end
        end
        S_TAB: begin
          i    <= i + 1'b1;
          left <= left - 12'd1;
          last <= (left == 12'd1);
          if (last) begin st <= S_TDRAIN; dr <= '0; end
        end
        S_TDRAIN: begin
          dr <= dr + 1'b1;
          if (dr == 6'(TAB_LAT + 1)) begin
            st <= S_IDLE;
            cnt_offsets <= cnt_offsets + 32'(nb);
`ifdef CSM_TRACE
            csm_dpi_offsets(int'(thr), thash);
`endif
          end
        end
        default: st <= S_IDLE;
      endcase
    end
  end
endmodule
