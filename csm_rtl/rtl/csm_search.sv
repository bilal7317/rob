// ============================================================================
// csm_pen.sv - penalty() of the C model (ip/s2dip_search.c):
//   p = (1 << 15) - ((coef * (a*a + b*b)) >> 48);  p < min ? min : p
// a, b: 26-bit signed (|ex|,|ey| < 2^25, |du| < 2^24 after validation);
// coef in [0, 2^32), min in [0, 32768] (validated) -> p in [min, 32768].
// Operands at cycle 0, p at cycle PEN_LAT = 13 (4-stage squares, 6-stage
// 33x54 product: several DSP blocks plus an adder tree, then subtract, clamp).
// ============================================================================
module csm_pen (
  input  logic               clk,
  input  logic signed [25:0] a,
  input  logic signed [25:0] b,
  input  logic [31:0]        coef,
  input  logic [15:0]        pmin,
  output logic [15:0]        p
);
  logic signed [51:0] sa, sb;
  logic        [52:0] d2;
  logic signed [86:0] t;
  csm_mul #(.AW(26), .BW(26), .LAT(4)) u_sa (.clk, .a(a), .b(a), .p(sa));
  csm_mul #(.AW(26), .BW(26), .LAT(4)) u_sb (.clk, .a(b), .b(b), .p(sb));
  always_ff @(posedge clk) d2 <= 53'(sa) + 53'(sb);                      // cycle 5
  csm_mul #(.AW(33), .BW(54), .LAT(6)) u_t (.clk, .a({1'b0, coef}), .b({1'b0, d2}), .p(t));
  logic signed [39:0] pv;
  always_ff @(posedge clk) pv <= 40'sd32768 - 40'(t >>> 48);             // cycle 12
  always_ff @(posedge clk) p <= (pv < $signed({24'd0, pmin})) ? pmin : 16'(pv);  // 13
endmodule

// ============================================================================
// csm_search.sv - one pass of the C model's search (ip/s2dip_search.c):
// cand_gen (C), penalty (D), reducer (E) and the pass loop of pass_run, plus
// moments_ang (angular re-score at the best cell, one lane).
//
// PASS mode (pass_run):
//   reducer_begin: best = -1, sums = 0, position table cleared (fill_table)
//   for a: th = cth + ang_start + a*ang_step
//          offset table(th)                          -> csm_offset_gen
//          pa = penalize ? penalty(ang_coef, ang_min, rsr(int32(rel),8)) : 1
//          for yi, for xi0 += LANES: group -> csm_scorer
//   each lane: score = sum << 8;  penalize && sum != 0:
//              score = (score * pd * pa) >> 30, pd = penalty(dist, ex^2+ey^2)
//              table[pos] = max; best / ties sums (exact ties only)
//   mx = div_round(sx, cnt), my = ..., mth = cth + int32(div_round(sa, cnt))
// Groups are checked against the grid ("candidate outside the grid": the C
// model aborts; here E_CAND). Lanes are reduced in order.
//
// ANG mode (moments_ang): for every fine angle, offset table and one lane at
// (rsr(mx,16)+half+border, rsr(my,16)+half+border); v = sum << 8 (no
// penalty); if v >= best - cov_band: v = rsr(v, 8), du = rsr(int32(th-mth),12)
// ang_norm += v, ang_tt += du*du*v.
// ============================================================================
module csm_search
  import csm_pkg::*;
#(
  parameter int LANES = 16
) (
  input  logic               clk,
  input  logic               rst,
  input  logic               clr,
  // command
  input  logic               start,
  input  logic               mode_ang,
  input  logic [6:0]         nx,
  input  logic signed [24:0] xy_start,
  input  logic [1:0]         step,
  input  logic [6:0]         n_ang,
  input  logic [31:0]        ang_start,
  input  logic [31:0]        ang_step,
  input  logic signed [28:0] cx,
  input  logic signed [28:0] cy,
  input  logic [31:0]        cth,
  input  logic               penalize,
  input  logic               fill,
  // fine-pass result (ANG mode)
  input  logic signed [28:0] po_best,
  input  logic signed [28:0] po_mx,
  input  logic signed [28:0] po_my,
  input  logic [31:0]        po_mth,
  // registers
  input  logic [31:0]        dist_coef,
  input  logic [15:0]        dist_min,
  input  logic [31:0]        ang_coef,
  input  logic [15:0]        ang_min,
  input  logic signed [40:0] cov_band,
  input  geom_t              g,
  // status / results
  output logic               busy,
  output logic               done,
  output logic               err_cand,
  output logic signed [28:0] r_best,
  output logic signed [28:0] r_mx,
  output logic signed [28:0] r_my,
  output logic [31:0]        r_mth,
  output logic [20:0]        r_ties,
  output logic signed [63:0] r_ang_norm,
  output logic signed [63:0] r_ang_tt,
  // offset generator
  output logic               og_start,
  output logic [31:0]        og_th,
  input  logic               og_busy,
  // scorer
  output logic               g_valid,
  input  logic               g_ready,
  output logic [21:0]        g_base0,
  output logic [10:0]        g_gx0,
  output logic [10:0]        g_gy,
  output logic [4:0]         g_n,
  output logic [1:0]         g_step,
  output logic               g_ang,
  output logic [200:0]       g_meta,
  input  logic               s_valid,
  input  logic [LANES*18-1:0] s_sums,
  input  logic [200:0]       s_meta,
  output logic               s_pop,
  input  logic               s_n1,      // head group has 1 lane (scorer register copy)
  input  logic               s_pipe_empty,
  // position table read port (csm_mom_pos)
  input  logic               mt_en,
  input  logic [12:0]        mt_raddr,
  output logic [25:0]        mt_rdata,
  // counters
  output logic [31:0]        cnt_groups,
  output logic [31:0]        cnt_lanes
);
  localparam int PEN_LAT = 13;

  typedef enum logic [4:0] {
    S_IDLE, S_CLR, S_ANG, S_OGW, S_PA, S_G0, S_G1, S_G2, S_G3, S_SWAIT, S_RWAIT,
    S_DIV, S_DONE, A_INIT, A_BASE, A_ANG, A_OGW, A_GRP, A_RES, A_CMP, A_MUL, A_NEXT
  } st_t;
  st_t st;

  // latched command
  logic [6:0]  nx_r, nang_r, a_i, yi, xi0;
  logic signed [24:0] xs_r;
  logic [1:0]  step_r;
  logic [31:0] ast_r, astep_r, cth_r, rel;
  logic signed [28:0] cx_r, cy_r;
  logic        pen_r, fill_r, ang_r;
  logic [15:0] pa;
  logic [3:0]  wcnt;
  logic [12:0] clr_n, clr_i;
  // loop flags (no counter arithmetic in the FSM transitions, for retiming):
  // computed several cycles before use from values that are stable until then
  logic        xi_more, yi_more, a_more;

  // ---------------------------------------------------------------- position table
  logic        tb_we;
  logic [12:0] tb_wa, tb_ra;
  logic [25:0] tb_wd, tb_q;
  csm_ram_sdp #(.W(26), .D(8192), .LAT(RAM_LAT)) u_table (
    .clk, .we(tb_we), .waddr(tb_wa), .wdata(tb_wd), .raddr(tb_ra), .rdata(tb_q));
  assign mt_rdata = tb_q;

  // ---------------------------------------------------------------- angle penalty
  logic signed [25:0] du_pa;
  logic [15:0]        pa_p;
  assign du_pa = 26'(($signed(rel) + 33'sd128) >>> 8);
  csm_pen u_pa (.clk, .a(du_pa), .b(26'sd0), .coef(ang_coef), .pmin(ang_min), .p(pa_p));

  // ---------------------------------------------------------------- candidate groups
  logic signed [27:0] ey, ex0;           // offsets from the centre, Q16
  logic signed [28:0] y_q, x0_q;         // positions relative to the new scan, Q16
  logic signed [14:0] gy_s, gx0_s, gxl_s;
  // grid cells of the group (PASS: from y_q/x0_q) and of the best cell (ANG:
  // from po_my/po_mx), free-running (no FSM enable: retimable); their sources
  // are stable for several cycles before every use
  logic signed [14:0] gy_p, gx_p, ga_y, ga_x;
  always_ff @(posedge clk) begin
    gy_p <= 15'((y_q   + 29'sd32768) >>> 16) + $signed({4'd0, g.half}) + $signed({4'd0, g.border});
    gx_p <= 15'((x0_q  + 29'sd32768) >>> 16) + $signed({4'd0, g.half}) + $signed({4'd0, g.border});
    ga_y <= 15'((po_my + 29'sd32768) >>> 16) + $signed({4'd0, g.half}) + $signed({4'd0, g.border});
    ga_x <= 15'((po_mx + 29'sd32768) >>> 16) + $signed({4'd0, g.half}) + $signed({4'd0, g.border});
  end
  assign gy_s  = ang_r ? ga_y : gy_p;
  assign gx0_s = ang_r ? ga_x : gx_p;
  // last lane cell and the bounds check, free-running: gxl_s is valid in the
  // first S_G3 cycle, cand_bad from the second (checked before the launch at
  // wcnt >= 3); "candidate outside the grid" is the C model's FATAL
  logic cand_bad;
  always_ff @(posedge clk) begin
    gxl_s    <= gx0_s + 15'(int'(gn - 1'b1) * int'(step_r));
    cand_bad <= gx0_s < 0 || gxl_s >= $signed({4'd0, g.width}) || gy_s < 0 || gy_s >= $signed({4'd0, g.width});
  end
  logic [4:0]  gn;
  logic [12:0] posb;
  logic signed [23:0] p_base;
  csm_mul #(.AW(12), .BW(12), .LAT(3)) u_mb (.clk, .a({1'b0, gy_s[10:0]}), .b({1'b0, g.wstep}), .p(p_base));

  // ---------------------------------------------------------------- reducer state
  logic signed [28:0] best;
  logic signed [55:0] sx, sy, sa;
  logic [20:0]        cnt;
  logic               red_busy;

  // ---------------------------------------------------------------- divider
  logic        dv_start, dv_busy, dv_done;
  logic signed [55:0] dv_a, dv_q;
  logic [1:0]  dv_k;
  csm_div_round #(.NW(56), .DW(21)) u_div (
    .clk, .rst, .start(dv_start), .a(dv_a), .b(cnt), .busy(dv_busy), .done(dv_done), .q(dv_q));

  // ---------------------------------------------------------------- ANG mode
  logic [31:0] th_a;
  logic signed [63:0] an, at;
  logic signed [26:0] av;               // v after rsr, <= 2^18
  logic [17:0]        as_r;             // lane-0 sum captured at the pop (no reset)
  logic signed [41:0] thr_a;            // po_best - cov_band (constant during ANG)
  logic signed [20:0] adu;
  logic signed [41:0] p_du2;
  logic signed [69:0] p_tt;
  logic signed [41:0] du2_r;
  csm_mul #(.AW(21), .BW(21), .LAT(3)) u_du2 (.clk, .a(adu), .b(adu), .p(p_du2));
  csm_mul #(.AW(42), .BW(28), .LAT(5)) u_tt (.clk, .a(du2_r), .b(28'(av)), .p(p_tt));

  // ---------------------------------------------------------------- lane issue
  logic [4:0] lk;                 // lane within the bundle
  logic [6:0] la, lyi, lxi0;
  logic [4:0] ln;
  logic [12:0] lposb;
  logic signed [25:0] lex0, ley;
  logic signed [28:0] lx0, ly;
  logic [31:0] lrel;
  logic [15:0] lpa;
  logic        lpen, lfill;
  logic [1:0]  lstep;
  assign {la, lyi, lxi0, ln, lposb, lex0, ley, lx0, ly, lrel, lpa, lpen, lfill, lstep} = s_meta;

  logic [5:0] lq_cnt;
  logic [4:0] l_inf;
  logic       lane_issue;
  // pop decision from registers only (timing: no read of the u_oq MLAB in the
  // pointer loop): lk0 = (lk == 0), last_r = (lk + 1 == ln) for lk != 0,
  // s_n1 = (ln == 1) of the head, room_r = credit check computed a cycle ahead
  logic          lq_empty, lq_full, lq_pop;
  logic lk0, last_r, room_r, l_last;
  assign l_last     = lk0 ? s_n1 : last_r;
  assign lane_issue = !ang_r && s_valid && room_r;
  assign s_pop = ang_r ? (st == A_RES && s_valid) : (lane_issue && l_last);

  logic signed [25:0] lex;
  logic signed [28:0] lx;
  logic [17:0]        lsum;
  // lane positions accumulated instead of multiplied (timing): lane 0 of a
  // bundle takes ex0 / x0, each next lane adds step*65536, so lane k gets
  // ex0 + k*step*65536 exactly (lanes are issued in order; lk0 == (lk == 0))
  logic signed [25:0] lex_acc;
  logic signed [28:0] lx_acc;
  logic [17:0]        lstep_q16;
  assign lstep_q16 = (lstep == 2'd2) ? 18'd131072 : (lstep == 2'd1) ? 18'd65536 : 18'(int'(lstep) * 65536);
  assign lex  = lk0 ? lex0 : lex_acc;
  assign lx   = lk0 ? lx0  : lx_acc;
  always_ff @(posedge clk) if (lane_issue) begin
    lex_acc <= lex + $signed({8'd0, lstep_q16});
    lx_acc  <= lx  + $signed({11'd0, lstep_q16});
  end
  assign lsum = s_sums[18*lk +: 18];

  // lane issue stage registered (16:1 sum select, position adds)
  localparam int LDW = 18 + 16 + 1 + 13 + 29 + 29 + 32 + 1 + 7 + 7 + 7 + 5 + 5;
  logic [LDW-1:0]     ld0, ldr, ld9;
  logic               lvr, lv9;
  logic signed [25:0] lexr, leyr;
  assign ld0 = {lsum, lpa, lpen, lposb + 13'(lk), lx, ly, lrel, lfill, la, lyi, lxi0, ln, lk};
  always_ff @(posedge clk) begin
    lvr  <= !(rst || clr) && lane_issue;
    ldr  <= ld0;
    lexr <= lex;
    leyr <= ley;
  end
  // distance penalty
  logic [15:0] pd9;
  csm_pen u_pd (.clk, .a(lexr), .b(leyr), .coef(dist_coef), .pmin(dist_min), .p(pd9));
  csm_delay #(.W(LDW), .N(PEN_LAT)) u_ld9 (.clk, .rst(1'b0), .d(ldr), .q(ld9));
  csm_delay #(.W(1), .N(PEN_LAT), .RST(1)) u_lv9 (.clk, .rst(rst || clr), .d(lvr), .q(lv9));
  logic [17:0] s9; logic [15:0] pa9; logic pen9;
  assign {s9, pa9, pen9} = ld9[LDW-1 -: 35];
  // score = (sum<<8) * pd * pa >> 30
  logic signed [43:0] m1;
  logic signed [60:0] m2;
  csm_mul #(.AW(27), .BW(17), .LAT(3)) u_m1 (.clk, .a({1'b0, s9, 8'd0}), .b({1'b0, pd9}), .p(m1));
  logic [15:0] pa11;
  csm_delay #(.W(16), .N(3)) u_pa11 (.clk, .rst(1'b0), .d(pa9), .q(pa11));
  csm_mul #(.AW(44), .BW(17), .LAT(3)) u_m2 (.clk, .a(m1), .b({1'b0, pa11}), .p(m2));
  logic [LDW-1:0] ld13;
  logic           lv13;
  csm_delay #(.W(LDW), .N(6)) u_ld13 (.clk, .rst(1'b0), .d(ld9), .q(ld13));
  csm_delay #(.W(1), .N(6), .RST(1)) u_lv13 (.clk, .rst(rst || clr), .d(lv9), .q(lv13));
  logic [17:0] s13; logic pen13;
  assign s13   = ld13[LDW-1 -: 18];
  assign pen13 = ld13[LDW-35];
  logic [27:0] score13;
  assign score13 = (pen13 && s13 != 0) ? 28'(m2 >>> 30) : {2'b00, s13, 8'd0};
  // lane queue to the reducer: {score, pos, x, y, rel, fill, a, yi, xi0, n, k}
  localparam int QW = 28 + 13 + 29 + 29 + 32 + 1 + 7 + 7 + 7 + 5 + 5;
  logic [QW-1:0] lq_din, lq_dout;
  logic          lq_push;
  always_ff @(posedge clk) begin                 // score registered before the queue
    lq_din  <= {score13, ld13[LDW-36 : 0]};
    lq_push <= lv13 && !(rst || clr);
  end
  csm_fifo #(.W(QW), .DEPTH(32)) u_lq (
    .clk, .rst(rst || clr), .push(lq_push), .din(lq_din), .pop(lq_pop), .dout(lq_dout),
    .empty(lq_empty), .full(lq_full), .count(lq_cnt));

  always_ff @(posedge clk) begin
    if (rst || clr) begin
      lk <= '0; lk0 <= 1'b1; l_inf <= '0; room_r <= 1'b1;
    end else begin
      l_inf  <= l_inf + {4'd0, lane_issue} - {4'd0, lq_push};
      room_r <= (7'(lq_cnt) + 7'(l_inf) + 7'(lane_issue) - 7'(lq_pop) - 7'(lq_push && lq_full)) < 7'd30;
      if (lane_issue) begin
        lk  <= l_last ? 5'd0 : lk + 1'b1;
        lk0 <= l_last;
      end
    end
  end
  always_ff @(posedge clk) last_r <= lane_issue ? (lk + 5'd2 == ln) : (lk + 5'd1 == ln);

  // ---------------------------------------------------------------- reducer
  typedef enum logic [1:0] {R_IDLE, R_W1, R_W2, R_W3} rst_t;
  // table update decision registered in R_W2, written in R_W3: no compare
  // between the RAM output and its write enable (a RAM cannot be retimed)
  logic upd_r;
  // lane score vs best decided in R_W1 (best last changed in the previous
  // lane's R_W2, at least 2 cycles earlier): no compare in the best/ties loop
  logic gt_r, eq_r;
  logic signed [55:0] sx_n, sy_n, sa_n;
  logic [20:0] cnt_n;
  rst_t rs;
  logic [QW-1:0] rq;
  logic [27:0] r_score;
  logic [12:0] r_pos;
  logic signed [28:0] r_x, r_y;
  logic [31:0] r_rel;
  logic r_fill;
  logic [6:0] r_a, r_yi, r_xi0;
  logic [4:0] r_n, r_k;
  assign {r_score, r_pos, r_x, r_y, r_rel, r_fill, r_a, r_yi, r_xi0, r_n, r_k} = rq;
  assign lq_pop   = (rs == R_IDLE) && !lq_empty;
  assign red_busy = (rs != R_IDLE) || !lq_empty || (l_inf != 0) || lq_push || (!ang_r && s_valid);

  always_comb begin
    tb_we = 1'b0;
    tb_wa = r_pos;
    tb_wd = r_score[25:0];
    tb_ra = mt_en ? mt_raddr : lq_dout[QW-29 -: 13];
    if (st == S_CLR) begin
      tb_we = 1'b1; tb_wa = clr_i; tb_wd = '0;
    end else if (rs == R_W3 && upd_r) begin
      tb_we = 1'b1;
    end
  end

  always_ff @(posedge clk) begin
    if (rst || clr) begin
      rs <= R_IDLE;
    end else begin
      case (rs)
        R_IDLE: if (!lq_empty) begin rq <= lq_dout; rs <= R_W1; end
        R_W1: begin
          rs   <= R_W2;
          gt_r <= $signed({1'b0, r_score}) > best;
          eq_r <= $signed({1'b0, r_score}) == best;
          // tie sums precomputed (sx/sy/sa/cnt last changed in the previous
          // lane's R_W2, at least 3 cycles earlier): no adder in the R_W2 mux
          sx_n <= sx + 56'(r_x); sy_n <= sy + 56'(r_y); sa_n <= sa + 56'($signed(r_rel));
          cnt_n <= cnt + 1'b1;
`ifdef CSM_DEBUG
          $display("%0t LANE a=%0d yi=%0d xi0=%0d n=%0d k=%0d score=%0d", $time, r_a, r_yi, r_xi0, r_n, r_k, r_score);
`endif
        end
        R_W2: begin
          rs    <= R_W3;
          upd_r <= r_fill && $signed({1'b0, r_score}) > $signed({3'b000, tb_q});
          if (gt_r) begin
            best <= $signed({1'b0, r_score});
            sx <= 56'(r_x); sy <= 56'(r_y); sa <= 56'($signed(r_rel));
            cnt <= 21'd1;
          end else if (eq_r) begin
            sx <= sx_n; sy <= sy_n; sa <= sa_n;
            cnt <= cnt_n;
          end
`ifdef CSM_TRACE
          csm_dpi_score(int'(r_a), int'(r_yi), int'(r_xi0), int'(r_n), int'(r_k), longint'(r_score));
`endif
        end
        R_W3: rs <= R_IDLE;
        default: rs <= R_IDLE;
      endcase
      if (st == S_IDLE && start && !mode_ang) begin       // reducer_begin
        best <= -29'sd1; sx <= '0; sy <= '0; sa <= '0; cnt <= '0;
      end
    end
  end

  // offset-generator busy registered (timing); busy rises one cycle after
  // og_start, so the waits use wcnt >= 3
  logic og_busy_r;
  always_ff @(posedge clk) og_busy_r <= og_busy;

  // ---------------------------------------------------------------- pass FSM
  assign busy    = (st != S_IDLE);
  assign og_th   = ang_r ? th_a : cth_r + rel;
  assign g_ang   = ang_r;
  assign g_step  = ang_r ? 2'd1 : step_r;
  assign g_meta  = {a_i, yi, xi0, gn, posb, 26'(ex0), 26'(ey), x0_q, y_q, rel, pa, pen_r, fill_r, step_r};

  always_ff @(posedge clk) begin
    og_start <= 1'b0;
    done     <= 1'b0;
    dv_start <= 1'b0;
    if (rst || clr) begin
      st <= S_IDLE;
      g_valid <= 1'b0;
      err_cand <= 1'b0;
      if (clr) begin cnt_groups <= '0; cnt_lanes <= '0; end
    end else begin
      case (st)
        S_IDLE: if (start) begin
          nx_r <= nx; xs_r <= xy_start; step_r <= step; nang_r <= n_ang;
          ast_r <= ang_start; astep_r <= ang_step; cth_r <= cth;
          cx_r <= cx; cy_r <= cy; pen_r <= penalize; fill_r <= fill; ang_r <= mode_ang;
          a_i <= '0; rel <= ang_start; err_cand <= 1'b0;
          clr_i <= '0; clr_n <= 13'(nx) * 13'(nx) - 13'd1;   // last clear index
          if (mode_ang) st <= A_INIT;
          else if (fill) st <= S_CLR;
          else st <= S_ANG;
        end
        // ---------------- PASS
        S_CLR: begin
          clr_i <= clr_i + 1'b1;
          if (clr_i == clr_n) st <= S_ANG;
        end
        S_ANG: begin
          a_more   <= (a_i + 1'b1 < nang_r);      // used in S_SWAIT; a_i stable until then
          og_start <= 1'b1;
          wcnt <= '0;
          st <= S_OGW;
        end
        S_OGW: begin
          wcnt <= (wcnt == 4'hF) ? wcnt : wcnt + 1'b1;
          if (wcnt >= 4'd3 && !og_busy_r) begin
            wcnt <= '0;
            st <= S_PA;
          end
        end
        S_PA: begin                                // penalty of the angle
          wcnt <= wcnt + 1'b1;
          if (wcnt == 4'(PEN_LAT + 1)) begin
            pa  <= pen_r ? pa_p : 16'd32768;
            yi  <= '0; xi0 <= '0;
            ey  <= 28'(xs_r);
            ex0 <= 28'(xs_r);
            st  <= S_G0;
          end
        end
        S_G0: begin                                // positions of the group
          y_q  <= 29'(cy_r) + 29'(ey);
          x0_q <= 29'(cx_r) + 29'(ex0);
          gn   <= ((nx_r - xi0) < 7'(LANES)) ? 5'(nx_r - xi0) : 5'(LANES);
          posb <= 13'(yi) * 13'(nx_r) + 13'(xi0);
          xi_more <= (xi0 + 7'(LANES) < nx_r);     // used at the S_G3 handshake
          yi_more <= (yi + 1'b1 < nx_r);
          st   <= S_G1;
        end
        S_G1: begin                                // cells
          st    <= S_G2;
        end
        S_G2: begin                                // bounds, base0 = gx0 + gy*wstep
          wcnt  <= '0;
          st    <= S_G3;
        end
        S_G3: begin
          if (wcnt != 4'hF) wcnt <= wcnt + 1'b1;
          if (!g_valid) begin
            if (wcnt >= 4'd1 && cand_bad) begin
              err_cand <= 1'b1;                    // C model: FATAL
              st <= S_DONE;
            end else if (wcnt >= 4'd3) begin       // base0 multiplier latency (3)
              g_valid <= 1'b1;
              g_base0 <= 22'(p_base) + 22'(gx0_s);
              g_gx0   <= gx0_s[10:0];
              g_gy    <= gy_s[10:0];
              g_n     <= gn;
            end
          end else if (g_ready) begin              // handshake: scorer takes the group
`ifdef CSM_DEBUG
            $display("%0t ACCEPT a=%0d yi=%0d xi0=%0d n=%0d", $time, a_i, yi, xi0, gn);
`endif
            g_valid <= 1'b0;
            cnt_groups <= cnt_groups + 1'b1;
            cnt_lanes  <= cnt_lanes + 32'(gn);
            if (xi_more) begin
              xi0 <= xi0 + 7'(LANES);
              ex0 <= ex0 + 28'(LANES * int'(step_r) * 65536);
              st  <= S_G0;
            end else if (yi_more) begin
              xi0 <= '0;
              ex0 <= 28'(xs_r);
              yi  <= yi + 1'b1;
              ey  <= ey + 28'(int'(step_r) * 65536);
              st  <= S_G0;
            end else begin
              st <= S_SWAIT;
            end
          end
        end
        S_SWAIT: if (s_pipe_empty && !g_valid) begin
          if (a_more) begin
            a_i <= a_i + 1'b1;
            rel <= rel + astep_r;
            st  <= S_ANG;
          end else begin
            st <= S_RWAIT;
          end
        end
        S_RWAIT: if (!red_busy) begin
          dv_a <= sx; dv_k <= 2'd0; dv_start <= 1'b1; st <= S_DIV;
        end
        S_DIV: if (dv_done) begin
          case (dv_k)
            2'd0: begin r_mx <= 29'(dv_q); dv_a <= sy; dv_k <= 2'd1; dv_start <= 1'b1; end
            2'd1: begin r_my <= 29'(dv_q); dv_a <= sa; dv_k <= 2'd2; dv_start <= 1'b1; end
            default: begin
              r_mth  <= cth_r + 32'(dv_q);
              r_best <= best;
              r_ties <= cnt;
              st <= S_DONE;
`ifdef CSM_TRACE
              csm_dpi_pass(int'(nang_r), longint'(best), longint'(r_mx), longint'(r_my),
                           int'(cth_r + 32'(dv_q)), int'(cnt));
`endif
            end
          endcase
        end
        S_DONE: begin
          done <= 1'b1;
          st   <= S_IDLE;
        end
        // ---------------- ANG (moments_ang)
        A_INIT: begin
          th_a  <= cth + ang_start;
          thr_a <= 42'(po_best) - 42'(cov_band);
          an <= '0; at <= '0;
          wcnt <= '0;
          st <= A_BASE;
        end
        A_BASE: begin
          wcnt <= wcnt + 1'b1;
          if (wcnt == 4'd4) begin
            g_base0 <= 22'(p_base) + 22'(gx0_s);
            g_gx0   <= gx0_s[10:0];
            g_gy    <= gy_s[10:0];
            g_n     <= 5'd1;
            st <= A_ANG;
          end
        end
        A_ANG: begin
          a_more   <= (a_i + 1'b1 < nang_r);      // used in A_NEXT; a_i stable until then
          og_start <= 1'b1;
          wcnt <= '0;
          st <= A_OGW;
        end
        A_OGW: begin
          wcnt <= (wcnt == 4'hF) ? wcnt : wcnt + 1'b1;
          if (wcnt >= 4'd3 && !og_busy_r) begin
            g_valid <= 1'b1;
            st <= A_GRP;
          end
        end
        A_GRP: if (g_ready) begin
          g_valid <= 1'b0;
          st <= A_RES;
        end
        A_RES: if (s_valid) begin                  // pop; register the FIFO (MLAB) output
          as_r <= s_sums[17:0];
          st   <= A_CMP;
        end
        A_CMP: begin
          // v = sum << 8; band; rsr(v, 8) = (v + 128) >> 8; du = rsr(int32(th - mth), 12)
          if ($signed({16'd0, as_r, 8'd0}) < thr_a) begin
            st <= A_NEXT;
          end else begin
            av  <= 27'(({9'd0, as_r, 8'd0} + 35'd128) >> 8);
            adu <= 21'(($signed(th_a - po_mth) + 33'sd2048) >>> 12);
            wcnt <= '0;
            st <= A_MUL;
          end
        end
        A_MUL: begin
          wcnt <= wcnt + 1'b1;
          if (wcnt == 4'd3) du2_r <= p_du2;          // du^2 (3-stage DSP)
          if (wcnt == 4'd9) begin                     // du^2 * v (2 DSPs + adder tree, 5 stages)
            an <= an + 64'(av);
            at <= at + 64'(p_tt);
            st <= A_NEXT;
          end
        end
        A_NEXT: begin
          if (a_more) begin
            a_i  <= a_i + 1'b1;
            th_a <= th_a + astep_r;
            st   <= A_ANG;
          end else begin
            r_ang_norm <= an;
            r_ang_tt   <= at;
            st <= S_DONE;
`ifdef CSM_TRACE
            csm_dpi_mom_ang(an, at);
`endif
          end
        end
        default: st <= S_IDLE;
      endcase
    end
  end
endmodule

// ============================================================================
// csm_mom_pos.sv - moments_pos of the C model (ip/s2dip_search.c).
//   sh = 16 - 4; dx = mx - cx, dy = my - cy
//   for yi, xi: v = table[yi*nx+xi]; skip if v < best - cov_band
//               v = rsr(v, 8); ex = rsr(start + xi*step*65536 - dx, sh) (ey alike)
//               norm += v; xx += ex*ex*v; xy += ex*ey*v; yy += ey*ey*v
// Bounds: |ex|,|ey| < 2^15, v < 2^19, nx^2 <= 6561 -> |sums| < 2^62: 64-bit
// accumulators are exact (C: int128). II = 1 over the table.
// ============================================================================
module csm_mom_pos
  import csm_pkg::*;
(
  input  logic               clk,
  input  logic               rst,
  input  logic               start,
  input  logic [6:0]         nx,
  input  logic signed [24:0] xy_start,
  input  logic [1:0]         step,
  input  logic signed [28:0] dx,
  input  logic signed [28:0] dy,
  input  logic signed [28:0] best,
  input  logic signed [40:0] cov_band,
  output logic               busy,
  output logic               done,
  output logic               mt_en,
  output logic [12:0]        mt_raddr,
  input  logic [25:0]        mt_rdata,
  output logic signed [63:0] norm,
  output logic signed [63:0] xx,
  output logic signed [63:0] xy,
  output logic signed [63:0] yy
);
  logic       xi_last, yi_last;   // == (xi + 1 == nxr), (yi + 1 == nxr)
  logic       run;
  logic [6:0] xi, yi, nxr;
  logic signed [24:0] xs;
  logic [1:0] st_r;
  logic signed [28:0] dxr, dyr;
  logic signed [41:0] thr;
  logic [12:0] idx;
  logic [5:0]  drain;
  logic        issue;
  assign issue = run;
  assign mt_en = busy;
  assign mt_raddr = idx;

  // t0: issue (yi, xi); ex/ey registered at t1, aligned to the table data (t2)
  logic signed [15:0] ex0, ey0, ex2, ey2;
  always_ff @(posedge clk) begin
    ex0 <= 16'(((32'(xs) + 32'(int'(xi) * int'(st_r) * 65536) - 32'(dxr)) + 32'sd2048) >>> 12);
    ey0 <= 16'(((32'(xs) + 32'(int'(yi) * int'(st_r) * 65536) - 32'(dyr)) + 32'sd2048) >>> 12);
  end
  logic v2;
  csm_delay #(.W(32), .N(RAM_LAT - 1)) u_de (.clk, .rst(1'b0), .d({ex0, ey0}), .q({ex2, ey2}));
  csm_delay #(.W(1), .N(RAM_LAT), .RST(1)) u_dv (.clk, .rst, .d(issue), .q(v2));

  // t3: band and rsr
  logic        k3;
  logic [18:0] v3;
  logic signed [15:0] ex3, ey3;
  logic        val3;
  always_ff @(posedge clk) begin
    k3   <= v2 && !($signed({16'd0, mt_rdata}) < thr);
    v3   <= 19'(({1'b0, mt_rdata} + 27'd128) >> 8);
    ex3  <= ex2;
    ey3  <= ey2;
  end
  // t3 -> t6: products of coordinates; t6 -> t10: times v (2 DSPs + soft adder register)
  logic signed [31:0] pxx, pxy, pyy;
  csm_mul #(.AW(16), .BW(16), .LAT(3)) u_xx (.clk, .a(ex3), .b(ex3), .p(pxx));
  csm_mul #(.AW(16), .BW(16), .LAT(3)) u_xy (.clk, .a(ex3), .b(ey3), .p(pxy));
  csm_mul #(.AW(16), .BW(16), .LAT(3)) u_yy (.clk, .a(ey3), .b(ey3), .p(pyy));
  logic [18:0] v5;
  logic        k5, k8;
  logic [18:0] v8;
  csm_delay #(.W(20), .N(3)) u_d5 (.clk, .rst(1'b0), .d({k3, v3}), .q({k5, v5}));
  logic signed [51:0] qxx, qxy, qyy;
  csm_mul #(.AW(32), .BW(20), .LAT(4)) u_qxx (.clk, .a(pxx), .b({1'b0, v5}), .p(qxx));
  csm_mul #(.AW(32), .BW(20), .LAT(4)) u_qxy (.clk, .a(pxy), .b({1'b0, v5}), .p(qxy));
  csm_mul #(.AW(32), .BW(20), .LAT(4)) u_qyy (.clk, .a(pyy), .b({1'b0, v5}), .p(qyy));
  csm_delay #(.W(20), .N(4)) u_d8 (.clk, .rst(1'b0), .d({k5, v5}), .q({k8, v8}));

  always_ff @(posedge clk) begin
    done <= 1'b0;
    if (rst) begin
      run <= 1'b0; busy <= 1'b0;
    end else begin
      if (start) begin
        nxr <= nx; xs <= xy_start; st_r <= step; dxr <= dx; dyr <= dy;
        thr <= 42'(best) - 42'(cov_band);
        xi <= '0; yi <= '0; idx <= '0;
        xi_last <= (nx == 7'd1); yi_last <= (nx == 7'd1);
        run <= 1'b1; busy <= 1'b1;
        norm <= '0; xx <= '0; xy <= '0; yy <= '0;
      end else if (run) begin
        idx <= idx + 1'b1;
        if (xi_last) begin                       // xi_last == (xi + 1 == nxr)
          xi <= '0;
          xi_last <= (nxr == 7'd1);
          yi <= yi + 1'b1;
          yi_last <= (yi + 7'd2 == nxr);         // yi_last == (yi + 1 == nxr)
          if (yi_last) begin run <= 1'b0; drain <= '0; end
        end else begin
          xi <= xi + 1'b1;
          xi_last <= (xi + 7'd2 == nxr);
        end
      end else if (busy) begin
        drain <= drain + 1'b1;
        if (drain == 6'd16) begin
          busy <= 1'b0;
          done <= 1'b1;
`ifdef CSM_TRACE
          csm_dpi_mom_pos(norm, xx, xy, yy);
`endif
        end
      end
      if (k8) begin
        norm <= norm + 64'(v8);
        xx   <= xx + 64'(qxx);
        xy   <= xy + 64'(qxy);
        yy   <= yy + 64'(qyy);
      end
    end
  end
endmodule
