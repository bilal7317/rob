// ============================================================================
// csm_grid_writer.sv - grid_writer of the C model (ip/s2dip_build.c).
//
// For each released point (in scan order, as the C model requires):
//   gx, gy in the region of interest, else skipped
//   row = gy + border, col = gx + border
//   smear skip: if the cell (tag-masked) already equals cell_max -> skip
//   cells_set++; cell = cell_max; then for each kernel row j = -h..h:
//     row r+j: if its tag is old -> clear the row (first write), tag = epoch
//     cells col-h..col+h = max(kernel, old)             (one RMW per row)
// The hit cell is "set to cell_max, then max with the kernel": in the
// centre row its new value is max(kernel[h][h], cell_max) whatever the old
// value was (a forced cell of the beat).
//
// Kernel: the host writes the C layout kernel[k] (k < 41*41) into a 2 x 2048
// x 8-bit RAM. At match start it is copied into 41 column RAMs (row jj, col
// ii = k / ks, k % ks) so that one whole kernel row (41 x 7 bits) is read per
// cycle. A value above 127 does not fit a 7-bit cell: E_KERNEL.
//
// Beats: a kernel row of ks <= 41 cells at any alignment covers at most 9
// words -> 1 or 2 beats of 8 words. A row clear covers wstep cells -> up to
// 43 masked beats (cells of the neighbouring rows in shared words are kept).
// ============================================================================
module csm_grid_writer
  import csm_pkg::*;
(
  input  logic          clk,
  input  logic          rst,
  input  logic          clr,
  // kernel RAM, host side
  input  logic          kw_en,
  input  logic [11:0]   kw_addr,
  input  logic [7:0]    kw_data,
  // kernel copy at match start
  input  logic          kc_start,
  input  logic          kc_set,
  output logic          kc_busy,
  output logic          kc_err,
  // configuration
  input  geom_t         g,
  input  logic [6:0]    cell_max,
  // released points
  input  logic          in_valid,
  input  logic [33:0]   in_data,       // {beam, gx, gy, ok}
  output logic          in_pop,
  // grid_mem writer port
  output logic          wc_valid,
  input  logic          wc_ready,
  output logic [1:0]    wc_op,
  output logic [19:0]   wc_w0,
  output logic [39:0]   wc_mask,
  output logic [279:0]  wc_data,
  output logic [39:0]   wc_force,
  input  logic          wr_rvalid,
  input  logic [279:0]  wr_rdata,
  input  logic          rmw_idle,
  output logic [10:0]   wt_raddr,
  input  logic          wt_ok,
  output logic          wt_we,
  output logic [10:0]   wt_waddr,
  output logic          idle,
  // counters
  output logic [31:0]   cnt_cells_set,
  output logic [31:0]   cnt_rows_rmw,
  output logic [31:0]   cnt_rows_cleared
);
  localparam logic [1:0] OP_MAX = 2'd0, OP_ZERO = 2'd1, OP_READ = 2'd2;

  // ================================================================ kernel
  logic [7:0]  kram_q;
  logic [11:0] kram_ra;
  csm_ram_sdp #(.W(8), .D(4096), .LAT(RAM_LAT)) u_kram (
    .clk, .we(kw_en), .waddr(kw_addr), .wdata(kw_data), .raddr(kram_ra), .rdata(kram_q));

  logic        kc_run;
  logic [10:0] kc_k, kc_nm2;            // kc_nm2 = ks*ks - 2 (mod 2^11)
  logic        kc_last;                 // == (kc_k + 1 == ks*ks) while kc_run
  logic        kc_ii_last;              // == (kc_ii == ks - 1) while kc_run
  logic [5:0]  ks_m2;                   // g.ks - 2 (static during the match)
  logic [5:0]  kc_ii, kc_jj;
  logic        kcv1, kcv2;
  logic [5:0]  kcii1, kcii2, kcjj1, kcjj2;
  assign kram_ra = {kc_set, kc_k};
  assign kc_busy = kc_run || kcv1 || kcv2;

  always_ff @(posedge clk) begin
    if (rst) begin
      kc_run <= 1'b0; kcv1 <= 1'b0; kcv2 <= 1'b0; kc_err <= 1'b0;
    end else begin
      kcv1 <= kc_run; kcv2 <= kcv1;
      kcii1 <= kc_ii; kcii2 <= kcii1; kcjj1 <= kc_jj; kcjj2 <= kcjj1;
      if (kc_start) begin
        kc_run <= 1'b1; kc_k <= '0; kc_ii <= '0; kc_jj <= '0; kc_err <= 1'b0;
        kc_nm2     <= 11'(g.ks) * 11'(g.ks) - 11'd2;
        kc_last    <= (g.ks == 6'd1);           // 1 == ks*ks (mod 2^11), ks < 64: only ks == 1
        kc_ii_last <= (g.ks == 6'd1);           // 0 == ks - 1
      end else if (kc_run) begin
        kc_k    <= kc_k + 1'b1;
        kc_last <= (kc_k == kc_nm2);            // (kc_k + 1) + 1 == ks*ks
        if (kc_ii_last) begin
          kc_ii <= '0; kc_jj <= kc_jj + 1'b1;
          kc_ii_last <= (g.ks == 6'd1);         // 0 == ks - 1
        end else begin
          kc_ii <= kc_ii + 1'b1;
          kc_ii_last <= (kc_ii == ks_m2);       // kc_ii + 1 == ks - 1
        end
        if (kc_last) kc_run <= 1'b0;
      end
      if (kcv2 && kram_q[7]) kc_err <= 1'b1;
    end
  end

  // 41 column RAMs: column ii holds kernel[jj][ii] at address jj
  logic [5:0]   kr_addr;
  logic [286:0] krow_q;                 // 41 x 7 bits, read latency 2 from jj
  logic [5:0]   kr_a;                   // registered copy of jj: kernel-row read address
  generate for (genvar c = 0; c < KS_MAX; c++) begin : g_kcol
    (* ramstyle = "MLAB" *) logic [6:0] col [0:KS_MAX-1];   // 41 x 7 bits: MLAB
    always_ff @(posedge clk) begin
      if (kcv2 && kcii2 == 6'(c)) col[kcjj2] <= kram_q[6:0];
      krow_q[7*c +: 7] <= col[kr_addr];
    end
  end endgenerate

  // ================================================================ point FSM
  typedef enum logic [2:0] {P_IDLE, P_ADDR, P_WAIT, P_CREQ, P_CWAIT, P_ROWS} pst_t;
  pst_t ps;
  logic [10:0] row, col;
  logic [3:0]  pw;
  logic signed [23:0] pac, prs;
  logic [21:0] a_c, rs_acc;
  logic [19:0] wq_c;
  logic [2:0]  wr_c;
  logic [5:0]  jj;
  logic        jj_last;   // registered (jj == g.ks-1)
  logic        em_idle;

  // A_c = row*wstep + col, RS0 = (row-kh)*wstep
  csm_mul #(.AW(12), .BW(12), .LAT(3)) u_mac (.clk, .a({1'b0, row}), .b({1'b0, g.wstep}), .p(pac));
  csm_mul #(.AW(12), .BW(12), .LAT(3)) u_mrs (.clk, .a({1'b0, row - 11'(g.kh)}), .b({1'b0, g.wstep}), .p(prs));
  csm_div5 u_d5c (.clk, .a(a_c), .q(wq_c), .r(wr_c));
  // centre address, free-running (no FSM enable: retimable): row and col are
  // stable from P_ADDR until the next point is popped, so a_c equals the old
  // value loaded at pw == 3 from pw == 4 on, as before
  always_ff @(posedge clk) a_c <= 22'(pac) + 22'(col);

  // row preparation pipeline: tag, kernel row, div5 of row start and span start
  logic        prep_issue;
  logic [10:0] prow;
  logic [21:0] ps_rs, ps_s;
  logic [19:0] q_rs, q_s;
  logic [2:0]  r_rs, r_s;
  csm_div5 u_d5r (.clk, .a(ps_rs), .q(q_rs), .r(r_rs));
  csm_div5 u_d5s (.clk, .a(ps_s), .q(q_s), .r(r_s));
  // alignment: tag check TAGW_LAT, div5 DIV5_LAT, kernel row 2 cycles (kr_a + MLAB)
  localparam int PREP = (TAGW_LAT > DIV5_LAT) ? TAGW_LAT : DIV5_LAT;
  logic        pv3;
  logic [10:0] prow3;
  logic        pcen3, tok3;
  logic [286:0] krow3;
  logic [19:0] q_rs3, q_s3;
  logic [2:0]  r_rs3, r_s3;
  wire k2_3;                                 // span needs a second beat
  csm_delay #(.W(1), .N(PREP), .RST(1)) u_pv (.clk, .rst(rst || clr), .d(prep_issue), .q(pv3));
  csm_delay #(.W(12), .N(PREP)) u_prow (.clk, .rst(1'b0), .d({prow, jj == 6'(g.kh)}), .q({prow3, pcen3}));
  csm_delay #(.W(287), .N(PREP - 2)) u_krow (.clk, .rst(1'b0), .d(krow_q), .q(krow3));
  csm_delay #(.W(46), .N(PREP - DIV5_LAT)) u_dq (.clk, .rst(1'b0), .d({q_rs, r_rs, q_s, r_s}), .q({q_rs3, r_rs3, q_s3, r_s3}));
  csm_delay #(.W(1), .N(PREP - TAGW_LAT)) u_dt (.clk, .rst(1'b0), .d(wt_ok), .q(tok3));

  localparam int EW = 11 + 1 + 20 + 3 + 20 + 3 + 287 + 1 + 1;
  assign k2_3 = (7'(r_s3) + 7'(g.ks)) > 7'd40;
  logic          ef_empty, ef_full, ef_pop;
  logic [3:0]    ef_cnt;
  logic [EW-1:0] ef_din, ef_dout;
  assign ef_din = {prow3, !tok3, q_rs3, r_rs3, q_s3, r_s3, krow3, pcen3, k2_3};
  csm_fifo #(.W(EW), .DEPTH(8)) u_ef (
    .clk, .rst(rst || clr), .push(pv3), .din(ef_din), .pop(ef_pop), .dout(ef_dout),
    .empty(ef_empty), .full(ef_full), .count(ef_cnt));
  logic [3:0] prep_inf;
  always_ff @(posedge clk) begin
    if (rst || clr) prep_inf <= '0;
    else prep_inf <= prep_inf + {3'd0, prep_issue} - {3'd0, pv3};
  end
  assign prep_issue = (ps == P_ROWS) && (({1'b0, ef_cnt} + {1'b0, prep_inf}) < 5'd7);

  always_comb begin
    prow     = row - 11'(g.kh) + 11'(jj);
    wt_raddr = (ps == P_ROWS) ? prow : row;
    kr_addr  = kr_a;
    ps_rs    = rs_acc;
    ps_s     = rs_acc + 22'(col) - 22'(g.kh);
  end
  always_ff @(posedge clk) ks_m2 <= g.ks - 6'd2;
  always_ff @(posedge clk) kr_a <= jj;          // no reset: retimable/duplicable

  wire [6:0] ccell = wr_rdata[7*wr_c +: 7];
  wire [6:0] cval  = wt_ok ? ccell : 7'd0;
  assign in_pop = (ps == P_IDLE) && in_valid;

  always_ff @(posedge clk) begin
    if (rst || clr) begin
      ps <= P_IDLE;
      if (clr) cnt_cells_set <= '0;
    end else begin
      case (ps)
        P_IDLE: if (in_valid) begin
`ifdef CSM_TRACE
          csm_dpi_kept(int'(in_data[33:23]));
`endif
          if (in_data[0]) begin
            row <= in_data[11:1] + g.border;
            col <= in_data[22:12] + g.border;
            pw  <= '0;
            ps  <= P_ADDR;
          end
        end
        P_ADDR: begin                    // multiplier latency, then div5 of A_c
          pw <= pw + 1'b1;
          if (pw == 4'd3) begin              // csm_mul latency 3
            rs_acc <= 22'(prs);
          end
          if (pw == 4'(4 + DIV5_LAT)) ps <= P_WAIT;   // div5 of A_c done
        end
        P_WAIT: if (em_idle && ef_empty && prep_inf == 0 && !pv3 && rmw_idle)
          ps <= (SMEAR_SKIP != 0) ? P_CREQ : P_ROWS;
        P_CREQ: if (wc_ready) ps <= P_CWAIT;
        P_CWAIT: if (wr_rvalid) begin
          if (cval == cell_max) ps <= P_IDLE;   // already at the top level: no blur
          else begin
            ps <= P_ROWS;
            jj <= '0;
            jj_last <= (g.ks == 6'd1);
            cnt_cells_set <= cnt_cells_set + 1'b1;
          end
        end
        P_ROWS: if (prep_issue) begin
          jj      <= jj + 1'b1;
          jj_last <= (jj == ks_m2);            // (jj+1 == ks-1)
          rs_acc  <= rs_acc + 22'(g.wstep);
          if (jj_last) ps <= P_IDLE;
        end
        default: ps <= P_IDLE;
      endcase
      if (ps == P_WAIT && SMEAR_SKIP == 0 && em_idle && ef_empty && prep_inf == 0 && !pv3 && rmw_idle) begin
        jj <= '0;
        jj_last <= (g.ks == 6'd1);
        cnt_cells_set <= cnt_cells_set + 1'b1;
      end
    end
  end

  // ================================================================ emitter
  typedef enum logic [1:0] {E_IDLE, E_CLR, E_K1, E_K2} est_t;
  est_t es;
  logic [10:0] e_row;
  logic        e_stale, e_cen, e_k2;
  logic [19:0] e_ws, e_wk, c_w0;
  logic [2:0]  e_rs, e_sk;
  logic [286:0] e_krow;
  logic signed [12:0] c_lo;

  assign em_idle = (es == E_IDLE);
  assign ef_pop  = (es == E_IDLE) && !ef_empty;

  always_ff @(posedge clk) begin
    wt_we <= 1'b0;
    if (rst || clr) begin
      es <= E_IDLE;
      if (clr) begin cnt_rows_rmw <= '0; cnt_rows_cleared <= '0; end
    end else begin
      case (es)
        E_IDLE: if (!ef_empty) begin
          {e_row, e_stale, e_ws, e_rs, e_wk, e_sk, e_krow, e_cen, e_k2} <= ef_dout;
          c_w0 <= ef_dout[EW-13 -: 20];
          c_lo <= 13'(ef_dout[EW-33 -: 3]);
          es   <= ef_dout[EW-12] ? E_CLR : E_K1;
          if (ef_dout[EW-12]) begin           // stale row: first write clears it
            wt_we    <= 1'b1;
            wt_waddr <= ef_dout[EW-1 -: 11];
            cnt_rows_cleared <= cnt_rows_cleared + 1'b1;
          end
        end
        E_CLR: if (wc_ready) begin
          if (c_lo + $signed({2'b0, g.wstep}) <= 13'sd40) es <= E_K1;
          c_w0 <= c_w0 + 20'd8;
          c_lo <= c_lo - 13'sd40;
        end
        E_K1: if (wc_ready) begin
          if (e_k2) es <= E_K2;
          else begin es <= E_IDLE; cnt_rows_rmw <= cnt_rows_rmw + 1'b1; end
        end
        E_K2: if (wc_ready) begin
          es <= E_IDLE; cnt_rows_rmw <= cnt_rows_rmw + 1'b1;
        end
        default: es <= E_IDLE;
      endcase
    end
  end

  // beat contents
  logic [6:0] kcen;
  assign kcen = e_krow[7*g.kh +: 7];
  always_comb begin
    int t;
    t        = 0;
    wc_valid = 1'b0;
    wc_op    = OP_MAX;
    wc_w0    = e_wk;
    wc_mask  = '0;
    wc_data  = '0;
    wc_force = '0;
    if (ps == P_CREQ) begin
      wc_valid = 1'b1;
      wc_op    = OP_READ;
      wc_w0    = wq_c;
    end else if (es == E_CLR) begin
      wc_valid = 1'b1;
      wc_op    = OP_ZERO;
      wc_w0    = c_w0;
      for (int c = 0; c < WIN_CELLS; c++)
        wc_mask[c] = (13'sd0 + 13'(c) >= c_lo) && (13'(c) < c_lo + $signed({2'b0, g.wstep}));
    end else if (es == E_K1 || es == E_K2) begin
      wc_valid = 1'b1;
      wc_op    = OP_MAX;
      wc_w0    = (es == E_K2) ? e_wk + 20'd8 : e_wk;
      for (int c = 0; c < WIN_CELLS; c++) begin
        for (int s = 0; s < 5; s++) begin
          if (e_sk == 3'(s)) begin
            // kernel index of window cell c: t = c - s (+40 in the second beat)
            t = (es == E_K2) ? c - s + 40 : c - s;  // always assigned before use
            if (t >= 0 && t < KS_MAX && t < int'(g.ks)) begin
              wc_mask[c] = 1'b1;
              if (e_cen && t == int'(g.kh)) begin
                wc_force[c] = 1'b1;
                wc_data[7*c +: 7] = (kcen > cell_max) ? kcen : cell_max;
              end else begin
                wc_data[7*c +: 7] = e_krow[7*t +: 7];
              end
            end
          end
        end
      end
    end
  end

  assign idle = (ps == P_IDLE) && !in_valid && em_idle && ef_empty && prep_inf == 0 && !pv3 && rmw_idle;
endmodule
