// ============================================================================
// csm_match_ctrl.sv - match_ctrl of the C model (ip/s2dip_top.c:
// s2dip_cmd_match) plus the profile validator required by the envelope.
//
//   CHECK   validate the register set (the C model FATALs, here an error code)
//   GEOM    grid geometry: border, width, wstep, half, size, 1/wstep
//   BEGIN   new epoch (all rows empty), copy the blur kernel
//   BUILD   for each reference slot: point_gen -> side_filter -> grid_writer
//   LOCAL   offset_gen: new scan in its own frame
//   COARSE  coarse pass, then positional moments
//   EXPAND  while best <= zero_score: wider angle range (n_expand times)
//   FINE    fine pass around the coarse result, then angular moments
//   RESULT  pose = new pose + rsr(m * cell_to_pose_q16, 32); scores; moments
//
// Validated register ranges (values outside -> STATUS.error, code):
//   E_SLOT   new_slot, refs < 31, n_refs <= 32
//   E_NBEAMS 1 <= n_beams <= 2048
//   E_GEOM   0 <= kernel_half <= 20, 1 <= roi_side, width <= 1693, wstep >= 32
//   E_KERNEL cell_max <= 127, kernel values <= 127 (7-bit cells)
//   E_PASS   1 <= n_xy <= 81, xy_step in {1,2}, |xy_start| < 2^24,
//            1 <= n_ang <= 81 (coarse, fine if refine, expansions used),
//            0 <= n_expand <= 4
//   E_COEF   r2c, p2c, c2p < 2^32; 0 <= dist/ang coef < 2^32;
//            0 <= dist/ang min <= 32768; 0 <= cov_band < 2^40
//   E_CAND   a candidate outside the grid (found during the pass)
// Within these ranges every datapath width is exact (see each module).
// ============================================================================
module csm_match_ctrl
  import csm_pkg::*;
(
  input  logic               clk,
  input  logic               rst,
  // command
  input  logic               start,
  input  logic [31:0]        cmd,
  input  logic [7:0]         refs [MAX_REFS],
  input  mregs_t             mregs [2],
  input  logic               sys_busy,     // reset sweeps running
  input  logic               scan_busy,    // a scan is being streamed into the store
  // status
  output logic               busy,         // match running or START pending
  output logic               running,      // match running (blocks the scan stream)
  output logic               start_pend,   // START waiting (blocks new scans only)
  output logic               done,
  output logic               error,
  output logic [7:0]         err_code,
  output logic               clr,          // unit clear: match start / abort
  // selected set and geometry
  output mregs_t             m,
  output geom_t              g,
  output logic               ph_build,
  output logic               ph_search,
  // scan store poses
  output logic [4:0]         pa_slot,
  input  pose_t              pa_pose,
  output logic [4:0]         pb_slot,
  input  pose_t              pb_pose,
  // grid / kernel
  output logic               gm_new_epoch,
  input  logic               gm_busy,
  output logic               kc_start,
  output logic               kc_set,
  input  logic               kc_busy,
  input  logic               kc_err,
  output logic               trace_grid,
  // build
  output logic               pg_start,
  output logic [4:0]         pg_slot,
  output pose_t              pg_ref,
  output pose_t              pg_new,
  input  logic               pg_busy,
  input  logic               build_idle,
  // local
  output logic               og_local,
  output logic [4:0]         new_slot,
  input  logic               og_busy,
  // search
  output logic               sr_start,
  output logic               sr_mode_ang,
  output logic [6:0]         sr_nx,
  output logic signed [24:0] sr_xy_start,
  output logic [1:0]         sr_step,
  output logic [6:0]         sr_n_ang,
  output logic [31:0]        sr_ang_start,
  output logic [31:0]        sr_ang_step,
  output logic signed [28:0] sr_cx,
  output logic signed [28:0] sr_cy,
  output logic [31:0]        sr_cth,
  output logic               sr_pen,
  output logic               sr_fill,
  output logic signed [28:0] po_best,
  output logic signed [28:0] po_mx,
  output logic signed [28:0] po_my,
  output logic [31:0]        po_mth,
  input  logic               sr_done,
  input  logic               sr_err,
  input  logic signed [28:0] sr_best,
  input  logic signed [28:0] sr_mx,
  input  logic signed [28:0] sr_my,
  input  logic [31:0]        sr_mth,
  input  logic [20:0]        sr_ties,
  input  logic signed [63:0] sr_ang_norm,
  input  logic signed [63:0] sr_ang_tt,
  // positional moments
  output logic               mp_start,
  output logic signed [28:0] mp_dx,
  output logic signed [28:0] mp_dy,
  input  logic               mp_done,
  input  logic signed [63:0] mp_norm,
  input  logic signed [63:0] mp_xx,
  input  logic signed [63:0] mp_xy,
  input  logic signed [63:0] mp_yy,
  // results and cycle counters
  output logic [31:0]        res_word [32],
  output logic [63:0]        cyc_total,
  output logic [31:0]        cyc_build,
  output logic [31:0]        cyc_search
);
  typedef enum logic [4:0] {
    M_IDLE, M_CHECK, M_GEOM, M_INV, M_BEGIN, M_KCOPY, M_BREF, M_BPOSE, M_BPG, M_BWAIT,
    M_LOCAL, M_LWAIT, M_COARSE, M_CWAIT, M_MPOS, M_EXP, M_FINE, M_FWAIT, M_ANG, M_AWAIT,
    M_RES, M_DONE, M_ERR
  } mst_t;
  mst_t st;

  // ---------------------------------------------------------------- command
  logic       c_set, c_pen, c_ref;
  logic [4:0] c_new;
  logic [5:0] c_nrefs;
  logic [5:0] j;
  logic [3:0] w;
  logic [2:0] k;
  // register-set snapshot taken when the match is accepted: the units see
  // registers, not the live 2:1 mux of 2 x 1288 bits (timing), and the match
  // is independent of later register writes (C model semantics)
  mregs_t m_r;
  // START pending for 2 cycles before acceptance: the scan stream sees the
  // pending state one cycle late (registered block), and a beat accepted in
  // that cycle is visible as scan_busy one cycle later
  // scan_busy is registered once more here (it closes a loop through the
  // stream block), so START waits 3 cycles: a beat accepted while the stream
  // did not yet see the pending START is visible in scan_busy_r by then
  logic pend_d1, pend_d2, pend_d3, scan_busy_r;
  always_ff @(posedge clk) begin
    pend_d1 <= start_pend && !rst;
    pend_d2 <= pend_d1 && start_pend && !rst;
    pend_d3 <= pend_d2 && start_pend && !rst;
    scan_busy_r <= scan_busy;
  end
  assign m        = m_r;
  assign new_slot = c_new;
  assign pa_slot  = c_new;
  assign kc_set   = c_set;

  // ---------------------------------------------------------------- validator
  function automatic logic pass_bad(input pass_t p);
    logic bad;
    bad = ($signed(p.n_xy) < 1) || ($signed(p.n_xy) > MAX_AXIS) ||
          (p.xy_step != 32'd1 && p.xy_step != 32'd2) ||
          ($signed(p.xy_start) <= -64'sd16777216) || ($signed(p.xy_start) >= 64'sd16777216) ||
          ($signed(p.n_ang) < 1) || ($signed(p.n_ang) > MAX_ANG);
    return bad;
  endfunction

  // validator: partial checks registered (stage 1), checks (stage 2), priority (comb)
  logic [6:0] bad;     // [0] slot [1] n_beams [2] geometry [3] kernel [4] pass [5] coef
  logic [7:0] chk;
  logic signed [33:0] width_a;
  logic slot_a, nb_a, khroi_a, cm_a, pc_a, pf_a, exp_a, conv_a, pen_a, band_a;
  always_ff @(posedge clk) begin
    logic slot_bad, exp_bad;
    slot_bad = (c_new >= 5'(N_SLOTS)) || (c_nrefs > 6'(MAX_REFS));
    for (int q = 0; q < MAX_REFS; q++)
      if (6'(q) < c_nrefs && refs[q] >= 8'(N_SLOTS)) slot_bad = 1'b1;
    exp_bad = ($signed(m.n_expand) < 0) || ($signed(m.n_expand) > MAX_EXPAND);
    for (int q = 0; q < MAX_EXPAND; q++)
      if (q < $signed(m.n_expand) &&
          (($signed(m.exp_n_ang[q]) < 1) || ($signed(m.exp_n_ang[q]) > MAX_ANG))) exp_bad = 1'b1;
    // stage 1
    slot_a  <= slot_bad;
    nb_a    <= $signed(m.n_beams) < 1 || $signed(m.n_beams) > MAX_BEAMS;
    khroi_a <= $signed(m.kernel_half) < 0 || $signed(m.kernel_half) > MAX_KH ||
               $signed(m.roi_side) < 1 || $signed(m.roi_side) > MAX_SIDE;
    width_a <= 34'($signed(m.roi_side)) + 34'sd2 * (34'($signed(m.kernel_half)) + 34'sd1);
    cm_a    <= m.cell_max > 8'd127;
    pc_a    <= pass_bad(m.coarse);
    pf_a    <= c_ref && pass_bad(m.fine);
    exp_a   <= exp_bad;
    conv_a  <= m.r2c[63:32] != 0 || m.p2c[63:32] != 0 || m.c2p[63:32] != 0 ||
               m.dist_coef[63:32] != 0 || m.ang_coef[63:32] != 0;
    pen_a   <= $signed(m.dist_min) < 0 || $signed(m.dist_min) > 32768 ||
               $signed(m.ang_min) < 0 || $signed(m.ang_min) > 32768;
    band_a  <= $signed(m.cov_band) < 0 || $signed(m.cov_band) >= 64'sd1099511627776;
    // stage 2
    bad[0] <= slot_a;
    bad[1] <= nb_a;
    bad[2] <= khroi_a || width_a > MAX_SIDE || ((width_a + 34'sd7) & ~34'sd7) < 32;
    bad[3] <= cm_a;
    bad[4] <= pc_a || pf_a || exp_a;
    bad[5] <= conv_a || pen_a || band_a;
    bad[6] <= 1'b0;
  end
  always_comb begin
    if (bad[0])      chk = E_SLOT;
    else if (bad[1]) chk = E_NBEAMS;
    else if (bad[2]) chk = E_GEOM;
    else if (bad[3]) chk = E_KERNEL;
    else if (bad[4]) chk = E_PASS;
    else if (bad[5]) chk = E_COEF;
    else             chk = E_NONE;
  end

  // M_EXP decision and the reference-slot lookup registered one cycle early
  // (k / po_best are written at least one cycle before M_EXP; j at least
  // three cycles before M_BREF; m_r is static after the snapshot)
  logic       exp_go_q;
  logic [4:0] ref_q;
  logic       ref_end_q;
  always_ff @(posedge clk) begin
    exp_go_q  <= (32'(k) < m.n_expand) && (64'(po_best) <= $signed(m.zero_score));
    ref_q     <= refs[j[4:0]][4:0];
    ref_end_q <= (j == c_nrefs);
  end

  // command fields: loaded from CMD on every cycle while no match runs (run_q,
  // reset-free, one cycle behind st). CMD cannot be written from the START
  // write until the match ends (csm_regs busy_eff), so the values seen by the
  // match are the ones at START; no accept decode on their enable (timing).
  logic run_q;
  always_ff @(posedge clk) begin
    run_q <= (st != M_IDLE);
    if (!run_q) begin
      c_set <= cmd[0]; c_new <= cmd[5:1]; c_pen <= cmd[6]; c_ref <= cmd[7]; c_nrefs <= cmd[13:8];
    end
  end

  // unit handshakes registered (timing: no unit FSM state feeds this FSM's
  // next-state logic directly; both have resets, which blocks retiming).
  // Busy rises one cycle after its start pulse, so the waits use w >= 3;
  // done pulses arrive one cycle later, the results they qualify are stable.
  logic pg_busy_r, build_idle_r, og_busy_r, kc_busy_r, gm_busy_r, sr_done_r, mp_done_r;
  always_ff @(posedge clk) begin
    pg_busy_r    <= pg_busy;
    build_idle_r <= build_idle;
    og_busy_r    <= og_busy;
    kc_busy_r    <= kc_busy;
    gm_busy_r    <= gm_busy;
    sr_done_r    <= sr_done && !rst;
    mp_done_r    <= mp_done && !rst;
  end

  // grid geometry (grid_begin): pure functions of the snapshot m_r, which is
  // static during a match, so free-running registers (no enable, no reset:
  // retimable) hold the same values as a load in M_GEOM; size and 1/wstep
  // come from the DSP / divider in M_INV
  logic [10:0] g_roi, g_border, g_width, g_wstep, g_half;
  logic [4:0]  g_kh;
  logic [5:0]  g_ks;
  logic [21:0] g_size;
  logic [27:0] g_inv;
  always_ff @(posedge clk) begin
    g_roi    <= m.roi_side[10:0];
    g_kh     <= m.kernel_half[4:0];
    g_ks     <= 6'(2 * m.kernel_half[4:0] + 1);
    g_border <= 11'(m.kernel_half[4:0]) + 11'd1;
    g_width  <= m.roi_side[10:0] + 11'(2 * (m.kernel_half[4:0] + 1));
    g_wstep  <= (m.roi_side[10:0] + 11'(2 * (m.kernel_half[4:0] + 1)) + 11'd7) & ~11'd7;
    g_half   <= (m.roi_side[10:0] - 11'd1) >> 1;
  end
  assign g = '{roi: g_roi, kh: g_kh, ks: g_ks, border: g_border, width: g_width, wstep: g_wstep,
               half: g_half, size: g_size, inv: g_inv};

  // snapshot load: first cycle of M_CHECK (enable from a registered state bit)
  logic snap;
  always_ff @(posedge clk) begin
    snap <= (st == M_IDLE) && start_pend && pend_d3 && !sys_busy && !scan_busy_r && !rst;
    if (snap) m_r <= mregs[c_set];
  end

  // ---------------------------------------------------------------- 1/wstep
  logic        iv_start, iv_busy, iv_done;
  logic [32:0] iv_q;
  logic [10:0] iv_r;
  csm_udiv #(.NW(33), .DW(11)) u_inv (
    .clk, .rst, .start(iv_start), .n(33'h1_0000_0000), .d(g.wstep), .busy(iv_busy), .done(iv_done),
    .q(iv_q), .r(iv_r));

  // ---------------------------------------------------------------- grid size
  logic signed [23:0] p_size;
  logic signed [20:0] p_full;
  csm_mul #(.AW(13), .BW(8), .LAT(3)) u_full (.clk, .a({1'b0, m.n_beams[11:0]}), .b({1'b0, m.cell_max[6:0]}), .p(p_full));
  csm_mul #(.AW(12), .BW(12), .LAT(3)) u_size (.clk, .a({1'b0, g.wstep}), .b({1'b0, g.width}), .p(p_size));

  // ---------------------------------------------------------------- result pose
  logic signed [61:0] px, py;
  csm_mul #(.AW(29), .BW(33), .LAT(3)) u_px (.clk, .a(po_mx), .b({1'b0, m.c2p[31:0]}), .p(px));
  csm_mul #(.AW(29), .BW(33), .LAT(3)) u_py (.clk, .a(po_my), .b({1'b0, m.c2p[31:0]}), .p(py));
  // rounded products registered (timing): px_rnd = rsr(px, 32), 4 cycles after
  // po_mx. po_mx/po_my last change at the end of a pass, far more than 4 cycles
  // before M_RES samples r_x/r_y (mom_pos / angular moments run in between).
  logic [31:0] px_rnd, py_rnd;
  always_ff @(posedge clk) begin
    px_rnd <= 32'((px + 62'sd2147483648) >>> 32);
    py_rnd <= 32'((py + 62'sd2147483648) >>> 32);
  end

  // ---------------------------------------------------------------- results
  logic [31:0] r_x, r_y, r_th;
  logic signed [63:0] r_best, r_bc, r_full, r_pn, r_pxx, r_pxy, r_pyy, r_an, r_at;
  logic        r_has_fine;
  logic [3:0]  r_nexp;
  logic [20:0] r_ties;
  always_comb begin
    for (int q = 0; q < 32; q++) res_word[q] = '0;
    res_word[0]  = r_x;            res_word[1]  = r_y;            res_word[2]  = r_th;
    res_word[3]  = r_best[31:0];   res_word[4]  = r_best[63:32];
    res_word[5]  = r_bc[31:0];     res_word[6]  = r_bc[63:32];
    res_word[7]  = r_full[31:0];   res_word[8]  = r_full[63:32];
    res_word[9]  = r_pn[31:0];     res_word[10] = r_pn[63:32];
    res_word[11] = r_pxx[31:0];    res_word[12] = r_pxx[63:32];
    res_word[13] = r_pxy[31:0];    res_word[14] = r_pxy[63:32];
    res_word[15] = r_pyy[31:0];    res_word[16] = r_pyy[63:32];
    res_word[17] = r_an[31:0];     res_word[18] = r_an[63:32];
    res_word[19] = r_at[31:0];     res_word[20] = r_at[63:32];
    res_word[21] = {24'd0, r_nexp, 3'd0, r_has_fine};
    res_word[22] = {11'd0, r_ties};
  end

  // ---------------------------------------------------------------- FSM
  assign running = (st != M_IDLE);
`ifdef CSM_TRACE
  // simulation only: report state changes (cycles per phase, tb CSM_PROF)
  mst_t st_q;
  always_ff @(posedge clk) begin
    st_q <= st;
    if (st != st_q) csm_dpi_state(int'(st));
  end
`endif
  assign busy    = running || start_pend;
  wire in_build  = (st == M_BEGIN || st == M_KCOPY || st == M_BREF || st == M_BPOSE ||
                    st == M_BPG || st == M_BWAIT);
  // cycle-counter enables registered (timing: no state decode in front of the
  // 64-bit counter). Build/search counts start and stop one clock later (same
  // counts). The total must be final when DONE rises (a host may read it in the
  // clock after irq): it stops one state early and starts from 1 instead.
  logic en_tot_r, en_bld_r, en_srch_r;
  always_ff @(posedge clk) begin
    en_tot_r  <= (st != M_IDLE) && (st != M_DONE) && (st != M_ERR);
    en_bld_r  <= in_build;
    en_srch_r <= (st >= M_LOCAL && st <= M_RES);
  end
  // phase selects registered (one cycle after the state): no unit uses its
  // shared port in the first cycle of a phase
  always_ff @(posedge clk) begin
    ph_build  <= in_build;
    ph_search <= !(in_build || st == M_LOCAL || st == M_LWAIT);
  end
  assign pg_slot   = pb_slot;
  assign pg_ref    = pb_pose;
  assign pg_new    = pa_pose;

  always_ff @(posedge clk) begin
    clr          <= 1'b0;
    gm_new_epoch <= 1'b0;
    kc_start     <= 1'b0;
    trace_grid   <= 1'b0;
    pg_start     <= 1'b0;
    og_local     <= 1'b0;
    sr_start     <= 1'b0;
    mp_start     <= 1'b0;
    iv_start     <= 1'b0;
    if (rst) begin
      st <= M_IDLE;
      done <= 1'b0; error <= 1'b0; err_code <= E_NONE;
      pb_slot <= '0;
      start_pend <= 1'b0;
    end else begin
      // START is held until the reset sweeps and any scan being streamed have
      // finished (s2dip_cmd_store_scan and s2dip_cmd_match are atomic in the C model)
      if (start) begin
        start_pend <= 1'b1;
        done <= 1'b0; error <= 1'b0; err_code <= E_NONE;
      end
      if (en_tot_r) cyc_total <= cyc_total + 1'b1;
      if (en_bld_r) cyc_build <= cyc_build + 1'b1;
      if (en_srch_r) cyc_search <= cyc_search + 1'b1;
      case (st)
        M_IDLE: if (start_pend && pend_d3 && !sys_busy && !scan_busy_r) begin
          start_pend <= 1'b0;
          w <= '0;
          clr <= 1'b1;
          cyc_total <= 64'd1; cyc_build <= '0; cyc_search <= '0;   // total: see en_tot_r
          r_has_fine <= 1'b0; r_nexp <= '0; r_an <= '0; r_at <= '0;
          st <= M_CHECK;
        end
        M_CHECK: begin                       // w0 snapshot, w1-w2 checks, w3 priority
          w <= w + 1'b1;
          if (w == 4'd3) begin
            if (chk != E_NONE) begin err_code <= chk; st <= M_ERR; end
            else st <= M_GEOM;
          end
        end
        M_GEOM: begin
          // roi, kh, ks, border, width, wstep, half: free-running from m_r (below)
          // r_full from the pipelined product below (M_INV waits long enough)
          w <= '0;
          st <= M_INV;
        end
        M_INV: begin
          w <= (w == 4'hF) ? w : w + 1'b1;
          if (w == 4'd4) g_size <= 22'(p_size);       // wstep*width, 3-stage DSP
          if (w == 4'd4) r_full <= 64'(p_full) << SCORE_FRAC;
          if (w == 4'd1) iv_start <= 1'b1;
          if (iv_done) begin
            g_inv <= 28'(iv_q + 1'b1);
            st <= M_BEGIN;
          end
        end
        M_BEGIN: begin
          j <= '0;
          gm_new_epoch <= 1'b1;
          kc_start <= 1'b1;
          w <= '0;
          st <= M_KCOPY;
        end
        M_KCOPY: begin
          w <= (w == 4'hF) ? w : w + 1'b1;
          if (w >= 4'd3 && !kc_busy_r && !gm_busy_r) begin
            if (kc_err) begin err_code <= E_KERNEL; st <= M_ERR; end
            else st <= M_BREF;
          end
        end
        M_BREF: begin
          if (ref_end_q) begin w <= '0; st <= M_BWAIT; end
          else begin
            pb_slot <= ref_q;
            w <= '0;
            st <= M_BPOSE;
          end
        end
        M_BPOSE: begin                     // pose read latency
          w <= w + 1'b1;
          if (w == 4'd2) begin pg_start <= 1'b1; j <= j + 1'b1; w <= '0; st <= M_BPG; end
        end
        M_BPG: begin
          w <= (w == 4'hF) ? w : w + 1'b1;
          if (w >= 4'd3 && !pg_busy_r) st <= M_BREF;
        end
        M_BWAIT: begin
          w <= (w == 4'hF) ? w : w + 1'b1;
          if (w >= 4'd4 && build_idle_r) begin
            trace_grid <= 1'b1;
            st <= M_LOCAL;
          end
        end
        M_LOCAL: begin
          og_local <= 1'b1;
          w <= '0;
          st <= M_LWAIT;
        end
        M_LWAIT: begin
          w <= (w == 4'hF) ? w : w + 1'b1;
          if (w >= 4'd3 && !og_busy_r) begin
            k <= '0;
            st <= M_COARSE;
          end
        end
        // ---- coarse pass and expansions
        M_COARSE: begin
          sr_start     <= 1'b1;
          sr_mode_ang  <= 1'b0;
          sr_nx        <= m.coarse.n_xy[6:0];
          sr_xy_start  <= m.coarse.xy_start[24:0];
          sr_step      <= m.coarse.xy_step[1:0];
          sr_n_ang     <= (k == 0) ? m.coarse.n_ang[6:0] : m.exp_n_ang[2'(k - 3'd1)][6:0];
          sr_ang_start <= (k == 0) ? m.coarse.ang_start : m.exp_start[2'(k - 3'd1)];
          sr_ang_step  <= m.coarse.ang_step;
          sr_cx        <= '0;
          sr_cy        <= '0;
          sr_cth       <= pa_pose.th;
          sr_pen       <= c_pen;
          sr_fill      <= 1'b1;
          st <= M_CWAIT;
        end
        M_CWAIT: if (sr_done_r) begin
          if (sr_err) begin err_code <= E_CAND; st <= M_ERR; end
          else begin
            po_best <= sr_best; po_mx <= sr_mx; po_my <= sr_my; po_mth <= sr_mth;
            r_ties  <= sr_ties;
            mp_start <= 1'b1;
            mp_dx <= sr_mx;          // centre (0, 0)
            mp_dy <= sr_my;
            if (k != 0) r_nexp <= 4'(k);
            st <= M_MPOS;
          end
        end
        M_MPOS: if (mp_done_r) begin
          r_pn <= mp_norm; r_pxx <= mp_xx; r_pxy <= mp_xy; r_pyy <= mp_yy;
          st <= M_EXP;
        end
        M_EXP: begin
          if (exp_go_q) begin
            k  <= k + 1'b1;
            st <= M_COARSE;
          end else begin
            r_bc <= 64'(po_best);
            st <= c_ref ? M_FINE : M_RES;
          end
        end
        // ---- fine pass and angular moments
        M_FINE: begin
          sr_start     <= 1'b1;
          sr_mode_ang  <= 1'b0;
          sr_nx        <= m.fine.n_xy[6:0];
          sr_xy_start  <= m.fine.xy_start[24:0];
          sr_step      <= m.fine.xy_step[1:0];
          sr_n_ang     <= m.fine.n_ang[6:0];
          sr_ang_start <= m.fine.ang_start;
          sr_ang_step  <= m.fine.ang_step;
          sr_cx        <= po_mx;
          sr_cy        <= po_my;
          sr_cth       <= po_mth;
          sr_fill      <= 1'b0;
          st <= M_FWAIT;
        end
        M_FWAIT: if (sr_done_r) begin
          if (sr_err) begin err_code <= E_CAND; st <= M_ERR; end
          else begin
            po_best <= sr_best; po_mx <= sr_mx; po_my <= sr_my; po_mth <= sr_mth;
            r_ties  <= sr_ties;
            st <= M_ANG;
          end
        end
        M_ANG: begin
          sr_start    <= 1'b1;
          sr_mode_ang <= 1'b1;               // cth stays the coarse result (cf.cth)
          st <= M_AWAIT;
        end
        M_AWAIT: if (sr_done_r) begin
          r_an <= sr_ang_norm;
          r_at <= sr_ang_tt;
          r_has_fine <= 1'b1;
          w <= '0;
          st <= M_RES;
        end
        // ---- result
        M_RES: begin
          w <= w + 1'b1;
          if (w == 4'd4) begin
            r_x  <= pa_pose.x + px_rnd;
            r_y  <= pa_pose.y + py_rnd;
            r_th <= po_mth;
            r_best <= 64'(po_best);
            st <= M_DONE;
          end
        end
        M_DONE: begin
          done <= 1'b1;
          st   <= M_IDLE;
`ifdef CSM_TRACE
          csm_dpi_result(int'(r_x), int'(r_y), int'(r_th), longint'(r_best), longint'(r_bc));
`endif
        end
        M_ERR: begin
          error <= 1'b1;
          done  <= 1'b1;
          clr   <= 1'b1;
          st    <= M_IDLE;
        end
        default: st <= M_IDLE;
      endcase
    end
  end
endmodule
