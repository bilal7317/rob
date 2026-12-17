// ============================================================================
// csm_scorer.sv - scorer of the C model (ip/s2dip_search.c: scorer_run) with
// its address generation unit ("Scoring AGU").
//
// A group = up to LANES candidates on one row of positions, same angle,
// `step` cells apart; lane k's cell for beam i is idx0 + k*step, where
// idx0 = base0 + off[i]. Per beam (II = 1), one window read serves all lanes:
//   idx0 = base0 + off            row0 = gy + oq, col0 = gx0 + orr
//   if col0 >= wstep: col0 -= wstep, row0++          (exact floor division)
//   w0 = floor(max(idx0,0)/5), s0 = idx0 - 5*w0 (or idx0 if idx0 < 0)
//   lane k: in grid  = 0 <= idx0+k*step < size
//           its row  = row0 + (col0 + k*step >= wstep)  -> tag of row0 or row0+1
//           value    = window[s0 + k*step] if in grid, lok, and tag == epoch
//   sums[k] += value                     (18-bit accumulators: 2048 x 127)
// Lane cells span at most (LANES-1)*2+1 = 31 cells; with s0 <= 4 they lie in
// the 40-cell window. The validator guarantees wstep >= 32 so a lane is at
// most one row past row0.
// ============================================================================
module csm_scorer
  import csm_pkg::*;
#(
  parameter int LANES = 16,
  parameter int MW    = 8          // group metadata width (passed through)
) (
  input  logic                  clk,
  input  logic                  rst,
  input  logic                  clr,
  // groups
  input  logic                  g_valid,
  output logic                  g_ready,
  input  logic [21:0]           g_base0,
  input  logic [10:0]           g_gx0,
  input  logic [10:0]           g_gy,
  input  logic [4:0]            g_n,
  input  logic [1:0]            g_step,
  input  logic                  g_ang,      // angular re-score: counted apart
  input  logic [MW-1:0]         g_meta,
  input  logic [11:0]           n_beams,
  input  geom_t                 g,
  // offset table
  output logic [10:0]           tb_raddr,
  input  logic [49:0]           tb_rdata,
  // grid
  output logic [19:0]           sr_w0,
  output logic [10:0]           sr_row,
  input  logic [279:0]          sr_win,
  input  logic                  sr_tag_a,
  input  logic                  sr_tag_b,
  // results
  output logic                  o_valid,
  output logic [LANES*18-1:0]   o_sums,
  output logic [MW-1:0]         o_meta,
  input  logic                  o_pop,
  output logic                  o_n1,      // head result is a 1-lane group (from registers)
  output logic                  pipe_empty,
  // counters
  output logic [63:0]           cnt_wide,
  output logic [31:0]           cnt_ang
);
  localparam int QD = 4;
  localparam int GP = 22 + 11 + 11 + 5 + 2 + 1;   // per-beam group parameters

  // ---------------------------------------------------------------- issue
  logic        run;
  logic [11:0] i, nbm2;         // nbm2 = nb - 2 (nb = n_beams latched at accept)
  logic        last_r;          // invariant: last_r == (i + 1 == nb), updated with i/nb
  logic [GP-1:0] gp;
  logic [2:0]  outst;           // groups accepted, results not yet popped
  logic        fin;             // group end at the accumulator
  logic [6:0]  inflight;
  logic        infl_z;          // invariant: infl_z == (inflight == 0)

  wire accept = !run && g_valid && (outst < 3'(QD));
  assign g_ready  = !run && (outst < 3'(QD));
  wire issue = run;
  wire first0 = (i == 0);
  wire last0  = last_r;
  assign tb_raddr = i[10:0];

  always_ff @(posedge clk) begin
    if (rst || clr) begin
      run <= 1'b0; outst <= '0; inflight <= '0; infl_z <= 1'b1;
    end else begin
      outst <= outst + {2'd0, accept} - {2'd0, o_pop && o_valid};
      if (accept) begin
        run <= 1'b1; i <= '0; nbm2 <= n_beams - 12'd2;
        last_r <= (n_beams == 12'd1);           // (0 + 1 == n_beams)
        gp  <= {g_base0, g_gx0, g_gy, g_n, g_step, g_ang};
      end else if (run) begin
        i <= i + 1'b1;
        last_r <= (i == nbm2);                  // (i + 2 == nb), mod 2^12
        if (last0) run <= 1'b0;
      end
      inflight <= inflight + {6'd0, issue} - {6'd0, v11};
      // next inflight == 0: +1 from 7'h7F, -1 from 1, else unchanged
      if (issue && !v11)      infl_z <= (inflight == 7'h7F);
      else if (!issue && v11) infl_z <= (inflight == 7'd1);
    end
  end

  // metadata FIFO (in order)
  logic          mq_empty, mq_full;
  logic [2:0]    mq_cnt;
  logic [MW-1:0] mq_dout;
  logic          mq_n1;
  csm_fifo #(.W(MW + 1), .DEPTH(QD)) u_mq (
    .clk, .rst(rst || clr), .push(accept), .din({g_n == 5'd1, g_meta}), .pop(fin), .dout({mq_n1, mq_dout}),
    .empty(mq_empty), .full(mq_full), .count(mq_cnt));

  // ---------------------------------------------------------------- t2: entry
  logic          v2, f2, l2, v11, f11, l11;
  logic [GP-1:0] gp2;
  csm_delay #(.W(3), .N(2), .RST(1)) u_d2 (.clk, .rst(rst || clr), .d({issue, first0, last0}), .q({v2, f2, l2}));
  csm_delay #(.W(GP), .N(2)) u_g2 (.clk, .rst(1'b0), .d(gp), .q(gp2));
  logic [21:0] base0_2;
  logic [10:0] gx0_2, gy_2;
  logic [4:0]  n_2;
  logic [1:0]  step_2;
  logic        ang_2;
  assign {base0_2, gx0_2, gy_2, n_2, step_2, ang_2} = gp2;
  logic        lok2, reach2;
  logic signed [23:0] off2;
  logic signed [12:0] oq2;
  logic [10:0] orr2;
  assign {lok2, reach2, off2, oq2, orr2} = tb_rdata;

  always_ff @(posedge clk) begin
    if (rst || clr) begin
      cnt_wide <= '0; cnt_ang <= '0;
    end else if (v2 && lok2) begin
      if (ang_2) cnt_ang <= cnt_ang + 1'b1;
      else       cnt_wide <= cnt_wide + 1'b1;
    end
  end

  // ---------------------------------------------------------------- t3
  logic signed [24:0] idx3;
  logic [11:0]        col3;
  logic signed [13:0] row3;
  logic               ok3;
  logic [4:0]         n3;
  logic [1:0]         st3;
  always_ff @(posedge clk) begin
    idx3 <= $signed({3'b000, base0_2}) + 25'(off2);
    col3 <= {1'b0, gx0_2} + {1'b0, orr2};
    row3 <= $signed({3'b000, gy_2}) + 14'(oq2);
    ok3  <= lok2 && reach2;
    n3   <= n_2;
    st3  <= step_2;
  end

  // ---------------------------------------------------------------- t4
  logic signed [24:0] idx4;
  logic [11:0]        col4;
  logic signed [13:0] row4;
  logic [LANES-1:0]   inr4;
  logic               ok4;
  logic [4:0]         n4;
  logic [1:0]         st4;
  always_ff @(posedge clk) begin
    idx4 <= idx3;
    if (col3 >= {1'b0, g.wstep}) begin
      col4 <= col3 - {1'b0, g.wstep};
      row4 <= row3 + 14'sd1;
    end else begin
      col4 <= col3;
      row4 <= row3;
    end
    for (int k = 0; k < LANES; k++) begin
      logic signed [25:0] ik;
      ik = 26'(idx3) + 26'(k * int'(st3));
      inr4[k] <= (ik >= 0) && (ik < $signed({4'd0, g.size})) && (k < int'(n3));
    end
    ok4 <= ok3; n4 <= n3; st4 <= st3;
  end

  // ---------------------------------------------------------------- t4 -> TR (div5)
  // TR: grid read issue, TW: window back, TACC: accumulate (two-stage lane mux)
  localparam int TR   = 4 + DIV5_LAT;
  localparam int TW   = TR + GRID_LAT;
  localparam int TACC = TW + 2;
  // div5 started one cycle early (operand = clamp(idx3) at t3) and registered
  // once in front of the grid read port: same TR, one more retimable register
  logic [21:0] as3;
  logic [19:0] w6, w7;
  logic [2:0]  r6, r7;
  assign as3 = (idx3 < 0 || idx3 >= 25'sd4194304) ? 22'd0 : 22'(idx3);
  csm_div5 u_d5 (.clk, .a(as3), .q(w6), .r(r6));
  always_ff @(posedge clk) begin
    w7 <= w6;
    r7 <= r6;
  end
  logic [LANES-1:0] sel5;
  always_ff @(posedge clk)
    for (int k = 0; k < LANES; k++) sel5[k] <= ({1'b0, col4} + 13'(k * int'(st4))) >= {2'b00, g.wstep};
  logic [LANES-1:0] sel7, inr7;
  logic signed [24:0] idx7;
  logic signed [13:0] row7;
  logic ok7;
  logic [1:0] st7;
  csm_delay #(.W(LANES), .N(TR - 5)) u_ds (.clk, .rst(1'b0), .d(sel5), .q(sel7));
  csm_delay #(.W(LANES + 25 + 14 + 1 + 2), .N(TR - 4)) u_d7 (.clk, .rst(1'b0),
    .d({inr4, idx4, row4, ok4, st4}), .q({inr7, idx7, row7, ok7, st7}));

  // grid read at TR
  assign sr_w0  = w7;
  assign sr_row = row7[10:0];
  logic signed [7:0] s7;
  assign s7 = (idx7 < 0) ? ((idx7 < -25'sd64) ? -8'sd64 : 8'(idx7)) : 8'(r7);

  // ---------------------------------------------------------------- TW: lanes, stage 1
  // lane k's cell is window[s0 + k*step]; stage 1 keeps the 8-cell group of
  // that position, stage 2 picks the cell (40:1 mux split for 300 MHz)
  // lane positions in the window are known at TR: compute them while the
  // grid read is in flight; at TW only the 5:1 group mux and the tag select
  logic [LANES-1:0] lok7;
  logic [2:0]       lg7 [LANES], lo7 [LANES];
  always_comb begin
    for (int k = 0; k < LANES; k++) begin
      logic signed [8:0] pos;
      pos = 9'(s7) + 9'(k * int'(st7));
      lok7[k] = ok7 && inr7[k] && (pos >= 0) && (pos < 9'sd40);
      lg7[k]  = pos[5:3];
      lo7[k]  = pos[2:0];
    end
  end
  logic [LANES-1:0] sel10, lok10;
  logic [6*LANES-1:0] lgo7, lgo10;
  always_comb for (int k = 0; k < LANES; k++) lgo7[6*k +: 6] = {lg7[k], lo7[k]};
  csm_delay #(.W(2*LANES + 6*LANES), .N(GRID_LAT)) u_d10 (.clk, .rst(1'b0),
    .d({sel7, lok7, lgo7}), .q({sel10, lok10, lgo10}));
  logic [55:0] grp8 [LANES];
  logic [2:0]  lo3  [LANES];
  logic [LANES-1:0] lv;
  always_ff @(posedge clk) begin
    for (int k = 0; k < LANES; k++) begin
      grp8[k] <= '0;
      for (int q = 0; q < 5; q++) if (lgo10[6*k+3 +: 3] == 3'(q)) grp8[k] <= sr_win[56*q +: 56];
      lo3[k] <= lgo10[6*k +: 3];
      lv[k]  <= lok10[k] && (sel10[k] ? sr_tag_b : sr_tag_a);
    end
  end
  // ---------------------------------------------------------------- TW+2: lanes, stage 2
  logic [6:0] v11a [LANES];
  always_ff @(posedge clk)
    for (int k = 0; k < LANES; k++) v11a[k] <= lv[k] ? grp8[k][7*lo3[k] +: 7] : 7'd0;

  // ---------------------------------------------------------------- TACC: accumulate
  csm_delay #(.W(3), .N(TACC - 2), .RST(1)) u_d11 (.clk, .rst(rst || clr), .d({v2, f2, l2}), .q({v11, f11, l11}));
  logic [17:0] acc [LANES];
  logic [17:0] nsum [LANES];
  always_comb for (int k = 0; k < LANES; k++) nsum[k] = (f11 ? 18'd0 : acc[k]) + 18'(v11a[k]);
  assign fin = v11 && l11;
  logic [LANES*18-1:0] fin_sums;
  always_comb for (int k = 0; k < LANES; k++) fin_sums[18*k +: 18] = nsum[k];
  always_ff @(posedge clk) if (v11) for (int k = 0; k < LANES; k++) acc[k] <= nsum[k];
`ifdef CSM_DEBUG
  always_ff @(posedge clk) begin
    if (accept) $display("%0t SC accept nb=%0d outst=%0d", $time, n_beams, outst);
    if (fin) $display("%0t SC fin mq_empty=%0d", $time, mq_empty);
    if (o_pop && o_valid) $display("%0t SC pop", $time);
  end
`endif

  // ---------------------------------------------------------------- results
  logic oq_empty, oq_full;
  logic [2:0] oq_cnt;
  csm_fifo #(.W(MW + LANES*18), .DEPTH(QD)) u_oq (
    .clk, .rst(rst || clr), .push(fin), .din({mq_dout, fin_sums}), .pop(o_pop),
    .dout({o_meta, o_sums}), .empty(oq_empty), .full(oq_full), .count(oq_cnt));
  // 1-lane flag of each queued result in registers, pointers mirror u_oq:
  // the consumer decides its pop without reading the u_oq MLAB (timing)
  localparam int QA = $clog2(QD);
  logic [QD-1:0] n1q;
  logic [QA-1:0] n1_wp, n1_rp;
  always_ff @(posedge clk) if (fin && !oq_full) n1q[n1_wp] <= mq_n1;
  always_ff @(posedge clk) begin
    if (rst || clr) begin n1_wp <= '0; n1_rp <= '0; end
    else begin
      if (fin && !oq_full)    n1_wp <= n1_wp + 1'b1;
      if (o_pop && !oq_empty) n1_rp <= n1_rp + 1'b1;
    end
  end
  assign o_n1 = n1q[n1_rp];
  assign o_valid    = !oq_empty;
  assign pipe_empty = !run && infl_z;
endmodule
