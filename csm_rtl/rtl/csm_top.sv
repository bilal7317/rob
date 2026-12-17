// ============================================================================
// csm_top.sv - CSM IP top level (CSM_Hardware_Block_Diagram.svg).
//
//   Host control (Avalon-MM) -> csm_regs (2 match contexts, status, results)
//   Scan input stream        -> csm_scan_in (scan filter + scan store)
//   csm_match_ctrl           sequences the match
//   BUILD : csm_point_gen -> FIFO -> csm_side_filter -> csm_grid_writer -> csm_grid_mem
//   LOCAL : csm_offset_gen (local XY)
//   SEARCH: csm_search (candidates, penalty, reducer, angular moments)
//           -> csm_offset_gen (table per angle) -> csm_scorer (16 lanes) <- csm_grid_mem
//           csm_mom_pos (positional moments)
//   csm_trig (quarter-wave ROM) and the scan store read port are shared by
//   phase: BUILD -> point_gen, otherwise -> offset_gen.
// Clock: one domain (300 MHz target). Reset: synchronous, active high; after
// reset the scan store and the row tags are swept (STATUS.init_busy).
// ============================================================================
module csm_top
  import csm_pkg::*;
#(
  parameter int LANES    = 16,          // scoring lanes (1..16)
  parameter int TAG_W    = 32,          // row tag / epoch bits
  parameter     TRIG_ROM = "trig_q.hex"
) (
  input  logic        clk,
  input  logic        rst,
  // host control: Avalon-MM slave, word addresses, read latency 3
  input  logic [13:0] avs_address,
  input  logic        avs_write,
  input  logic [31:0] avs_writedata,
  input  logic        avs_read,
  output logic [31:0] avs_readdata,
  output logic        avs_readdatavalid,
  // scan input stream
  input  logic        s_valid,
  output logic        s_ready,
  input  logic        s_sop,
  input  logic [4:0]  s_slot,
  input  logic [31:0] s_pose_x,
  input  logic [31:0] s_pose_y,
  input  logic [31:0] s_pose_th,
  input  logic [15:0] s_range,
  // match done (level, cleared by the next START)
  output logic        irq
);
  generate if (LANES < 1 || LANES > 16) begin : g_bad_lanes
    $error("csm_top: LANES must be 1..16");
  end endgenerate

  // ---------------------------------------------------------------- reset
  // The external synchronous reset is registered twice inside the IP: a short
  // pipeline that Quartus may duplicate or retime (no false path is needed).
  logic [1:0] rst_q;
  logic       rst_i;
  always_ff @(posedge clk) rst_q <= {rst_q[0], rst};
  assign rst_i = rst_q[1];

  // ---------------------------------------------------------------- registers
  mregs_t      mregs [2];
  logic [31:0] fmin, fmax, cmd;
  logic [7:0]  refs [MAX_REFS];
  logic        start, set_pose;
  logic [4:0]  sp_slot;
  pose_t       sp_pose;
  logic        kw_en;
  logic [11:0] kw_addr;
  logic [7:0]  kw_data;
  logic        busy, done, error, init_busy, store_err;
  logic [7:0]  err_code;
  logic [31:0] res_word [32];
  logic [31:0] pc_word [16];

  csm_regs #(.LANES(LANES), .TAG_W(TAG_W)) u_regs (
    .clk, .rst(rst_i), .avs_address, .avs_write, .avs_writedata, .avs_read, .avs_readdata, .avs_readdatavalid,
    .mregs, .fmin, .fmax, .cmd, .refs, .start, .set_pose, .sp_slot, .sp_pose,
    .kw_en, .kw_addr, .kw_data, .busy, .done, .error, .init_busy, .err_code, .store_err,
    .res_word, .pc_word);
  assign irq = done;

  // ---------------------------------------------------------------- match controller
  mregs_t m;
  geom_t  g;
  logic   clr, ph_build, ph_search;
  logic [4:0] pa_slot, pb_slot, pg_slot, new_slot;
  pose_t  pa_pose, pb_pose, pg_ref, pg_new;
  logic   gm_new_epoch, gm_busy, kc_start, kc_set, kc_busy, kc_err, trace_grid;
  logic   pg_start, pg_busy, build_idle, og_local, og_busy;
  logic   sr_start, sr_mode_ang, sr_pen, sr_fill, sr_done, sr_err, sr_busy;
  logic [6:0]  sr_nx, sr_n_ang;
  logic signed [24:0] sr_xy_start;
  logic [1:0]  sr_step;
  logic [31:0] sr_ang_start, sr_ang_step, sr_cth, sr_mth, po_mth;
  logic signed [28:0] sr_cx, sr_cy, po_best, po_mx, po_my, sr_best, sr_mx, sr_my;
  logic [20:0] sr_ties;
  logic signed [63:0] sr_ang_norm, sr_ang_tt, mp_norm, mp_xx, mp_xy, mp_yy;
  logic   mp_start, mp_done, mp_busy;
  logic signed [28:0] mp_dx, mp_dy;
  logic [63:0] cyc_total;
  logic [31:0] cyc_build, cyc_search;
  logic   sys_busy, scan_busy, running, start_pend;
  // registered stream blocks (large fan-out into the scan input). Safe one
  // cycle late: at the accept edge start_pend falls as running rises, and
  // start_pend_r still blocks SOP beats during that cycle.
  logic   running_r, start_pend_r;
  always_ff @(posedge clk) begin
    running_r    <= running;
    start_pend_r <= start_pend;
  end
  always_ff @(posedge clk) sys_busy <= init_busy || gm_busy;   // registered (START waits 2 cycles anyway)

  csm_match_ctrl u_mc (
    .clk, .rst(rst_i), .start, .cmd, .refs, .mregs, .sys_busy, .scan_busy,
    .busy, .running, .start_pend, .done, .error, .err_code, .clr, .m, .g, .ph_build, .ph_search,
    .pa_slot, .pa_pose, .pb_slot, .pb_pose,
    .gm_new_epoch, .gm_busy, .kc_start, .kc_set, .kc_busy, .kc_err, .trace_grid,
    .pg_start, .pg_slot, .pg_ref, .pg_new, .pg_busy, .build_idle,
    .og_local, .new_slot, .og_busy,
    .sr_start, .sr_mode_ang, .sr_nx, .sr_xy_start, .sr_step, .sr_n_ang, .sr_ang_start, .sr_ang_step,
    .sr_cx, .sr_cy, .sr_cth, .sr_pen, .sr_fill, .po_best, .po_mx, .po_my, .po_mth,
    .sr_done, .sr_err, .sr_best, .sr_mx, .sr_my, .sr_mth, .sr_ties, .sr_ang_norm, .sr_ang_tt,
    .mp_start, .mp_dx, .mp_dy, .mp_done, .mp_norm, .mp_xx, .mp_xy, .mp_yy,
    .res_word, .cyc_total, .cyc_build, .cyc_search);

  // ---------------------------------------------------------------- scan input / store
  logic [15:0] st_addr, st_data, pg_st_addr, og_st_addr;
  csm_scan_in u_scan (
    .clk, .rst(rst_i), .s_valid, .s_ready, .s_sop, .s_slot,
    .s_pose('{x: s_pose_x, y: s_pose_y, th: s_pose_th}), .s_range,
    .fmin, .fmax, .n_beams0(mregs[0].n_beams), .block(running_r), .block_sop(start_pend_r),
    .sp_we(set_pose), .sp_slot, .sp_pose,
    .rd_addr(st_addr), .rd_data(st_data),
    .pa_slot, .pa_pose, .pb_slot, .pb_pose, .init_busy, .scan_busy, .store_err);
  assign st_addr = ph_build ? pg_st_addr : og_st_addr;

  // ---------------------------------------------------------------- trig
  logic [31:0] trig_angle, pg_angle, og_angle;
  logic signed [31:0] trig_cs, trig_sn;
  csm_trig #(.ROM_FILE(TRIG_ROM)) u_trig (.clk, .angle(trig_angle), .cs(trig_cs), .sn(trig_sn));
  assign trig_angle = ph_build ? pg_angle : og_angle;

  // ---------------------------------------------------------------- BUILD
  localparam int PFD = 16;
  logic        pt_push, pt_eos, pt_pop, pt_empty, pt_full;
  logic [10:0] pt_beam;
  logic signed [51:0] pt_x, pt_y;
  logic [$clog2(PFD+1)-1:0] pt_count;
  logic [115:0] pt_dout;
  logic [31:0] c_points;
  logic        cnt_point;

  csm_point_gen #(.FIFO_DEPTH(PFD)) u_pg (
    .clk, .rst(rst_i || clr), .start(pg_start), .slot(pg_slot), .ref_pose(pg_ref), .new_pose(pg_new),
    .n_beams(m.n_beams[11:0]), .beam0(m.beam0), .beam_inc(m.beam_inc), .r2c(m.r2c[31:0]),
    .p2c(m.p2c[31:0]), .busy(pg_busy), .st_addr(pg_st_addr), .st_data,
    .trig_angle(pg_angle), .trig_cs, .trig_sn,
    .o_push(pt_push), .o_eos(pt_eos), .o_beam(pt_beam), .o_x(pt_x), .o_y(pt_y), .o_count(pt_count),
    .cnt_point);
  always_ff @(posedge clk) if (rst_i || clr) c_points <= '0; else if (cnt_point) c_points <= c_points + 1'b1;

  csm_fifo #(.W(116), .DEPTH(PFD)) u_ptf (
    .clk, .rst(rst_i || clr), .push(pt_push), .din({pt_eos, pt_beam, pt_x, pt_y}), .pop(pt_pop),
    .dout(pt_dout), .empty(pt_empty), .full(pt_full), .count(pt_count));

  logic        sf_valid, sf_pop, sf_idle;
  logic [33:0] sf_data;
  logic [31:0] c_kept, c_pend;
  csm_side_filter u_sf (
    .clk, .rst(rst_i), .clr, .in_valid(!pt_empty), .in_eos(pt_dout[115]), .in_beam(pt_dout[114:104]),
    .in_x(pt_dout[103:52]), .in_y(pt_dout[51:0]), .in_pop(pt_pop),
    .same_side(m.same_side != 32'd0), .min_d2(m.ss_min_d2), .half(g.half), .roi(g.roi),
    .out_valid(sf_valid), .out_data(sf_data), .out_pop(sf_pop), .idle(sf_idle),
    .cnt_kept(c_kept), .cnt_pend_max(c_pend));

  logic         wc_valid, wc_ready, wr_rvalid, rmw_idle, wt_ok, wt_we, gw_idle;
  logic [1:0]   wc_op;
  logic [19:0]  wc_w0;
  logic [39:0]  wc_mask, wc_force;
  logic [279:0] wc_data, wr_rdata;
  logic [10:0]  wt_raddr, wt_waddr;
  logic [31:0]  c_cells, c_rows, c_cleared;
  csm_grid_writer u_gw (
    .clk, .rst(rst_i), .clr, .kw_en, .kw_addr, .kw_data, .kc_start, .kc_set, .kc_busy, .kc_err,
    .g, .cell_max(m.cell_max[6:0]), .in_valid(sf_valid), .in_data(sf_data), .in_pop(sf_pop),
    .wc_valid, .wc_ready, .wc_op, .wc_w0, .wc_mask, .wc_data, .wc_force, .wr_rvalid, .wr_rdata,
    .rmw_idle, .wt_raddr, .wt_ok, .wt_we, .wt_waddr, .idle(gw_idle),
    .cnt_cells_set(c_cells), .cnt_rows_rmw(c_rows), .cnt_rows_cleared(c_cleared));

  assign build_idle = !pg_busy && pt_empty && sf_idle && gw_idle;

  // ---------------------------------------------------------------- grid memory
  logic [19:0]  sc_w0;
  logic [10:0]  sc_row;
  logic [279:0] sc_win;
  logic         sc_tag_a, sc_tag_b;
  csm_grid_mem #(.TAG_W(TAG_W)) u_gm (
    .clk, .rst(rst_i), .search(ph_search), .new_epoch(gm_new_epoch), .busy(gm_busy),
    .wc_valid, .wc_ready, .wc_op, .wc_w0, .wc_mask, .wc_data, .wc_force, .wr_rvalid, .wr_rdata,
    .rmw_idle, .wt_raddr, .wt_ok, .wt_we, .wt_waddr,
    .sr_w0(sc_w0), .sr_row(sc_row), .sr_win(sc_win), .sr_tag_a(sc_tag_a), .sr_tag_b(sc_tag_b),
    .trace_grid, .tr_width(g.width), .tr_wstep(g.wstep));

  // ---------------------------------------------------------------- offsets
  logic        og_start;
  logic [31:0] og_th;
  logic [10:0] tb_raddr;
  logic [49:0] tb_rdata;
  logic [31:0] c_offsets;
  csm_offset_gen u_og (
    .clk, .rst(rst_i), .clr, .start_local(og_local), .start_table(og_start), .new_slot, .th(og_th),
    .n_beams(m.n_beams[11:0]), .beam0(m.beam0), .beam_inc(m.beam_inc), .r2c(m.r2c[31:0]), .g,
    .busy(og_busy), .st_addr(og_st_addr), .st_data, .trig_angle(og_angle), .trig_cs, .trig_sn,
    .tb_raddr, .tb_rdata, .cnt_offsets(c_offsets));

  // ---------------------------------------------------------------- scorer
  logic         g_valid, g_ready, g_ang, s_vld, s_pop, s_n1, s_pipe_empty;
  logic [21:0]  g_base0;
  logic [10:0]  g_gx0, g_gy;
  logic [4:0]   g_n;
  logic [1:0]   g_step;
  logic [200:0] g_meta, s_meta;
  logic [LANES*18-1:0] s_sums;
  logic [63:0]  c_wide;
  logic [31:0]  c_ang;
  csm_scorer #(.LANES(LANES), .MW(201)) u_sc (
    .clk, .rst(rst_i), .clr, .g_valid, .g_ready, .g_base0, .g_gx0, .g_gy, .g_n, .g_step, .g_ang, .g_meta,
    .n_beams(m.n_beams[11:0]), .g, .tb_raddr, .tb_rdata,
    .sr_w0(sc_w0), .sr_row(sc_row), .sr_win(sc_win), .sr_tag_a(sc_tag_a), .sr_tag_b(sc_tag_b),
    .o_valid(s_vld), .o_sums(s_sums), .o_meta(s_meta), .o_pop(s_pop), .o_n1(s_n1), .pipe_empty(s_pipe_empty),
    .cnt_wide(c_wide), .cnt_ang(c_ang));

  // ---------------------------------------------------------------- search
  logic         mt_en;
  logic [12:0]  mt_raddr;
  logic [25:0]  mt_rdata;
  logic [31:0]  c_groups, c_lanes;
  csm_search #(.LANES(LANES)) u_sr (
    .clk, .rst(rst_i), .clr, .start(sr_start), .mode_ang(sr_mode_ang), .nx(sr_nx), .xy_start(sr_xy_start),
    .step(sr_step), .n_ang(sr_n_ang), .ang_start(sr_ang_start), .ang_step(sr_ang_step),
    .cx(sr_cx), .cy(sr_cy), .cth(sr_cth), .penalize(sr_pen), .fill(sr_fill),
    .po_best, .po_mx, .po_my, .po_mth,
    .dist_coef(m.dist_coef[31:0]), .dist_min(m.dist_min[15:0]), .ang_coef(m.ang_coef[31:0]),
    .ang_min(m.ang_min[15:0]), .cov_band(m.cov_band[40:0]), .g,
    .busy(sr_busy), .done(sr_done), .err_cand(sr_err), .r_best(sr_best), .r_mx(sr_mx), .r_my(sr_my),
    .r_mth(sr_mth), .r_ties(sr_ties), .r_ang_norm(sr_ang_norm), .r_ang_tt(sr_ang_tt),
    .og_start, .og_th, .og_busy,
    .g_valid, .g_ready, .g_base0, .g_gx0, .g_gy, .g_n, .g_step, .g_ang, .g_meta,
    .s_valid(s_vld), .s_sums, .s_meta, .s_pop, .s_n1, .s_pipe_empty,
    .mt_en, .mt_raddr, .mt_rdata, .cnt_groups(c_groups), .cnt_lanes(c_lanes));

  csm_mom_pos u_mp (
    .clk, .rst(rst_i || clr), .start(mp_start), .nx(m.coarse.n_xy[6:0]), .xy_start(m.coarse.xy_start[24:0]),
    .step(m.coarse.xy_step[1:0]), .dx(mp_dx), .dy(mp_dy), .best(po_best), .cov_band(m.cov_band[40:0]),
    .busy(mp_busy), .done(mp_done), .mt_en, .mt_raddr, .mt_rdata,
    .norm(mp_norm), .xx(mp_xx), .xy(mp_xy), .yy(mp_yy));

  // ---------------------------------------------------------------- counters
  always_comb begin
    pc_word[0]  = cyc_total[31:0];
    pc_word[1]  = cyc_total[63:32];
    pc_word[2]  = cyc_build;
    pc_word[3]  = cyc_search;
    pc_word[4]  = c_points;
    pc_word[5]  = c_kept;
    pc_word[6]  = c_pend;
    pc_word[7]  = c_cells;
    pc_word[8]  = c_rows;
    pc_word[9]  = c_cleared;
    pc_word[10] = c_offsets;
    pc_word[11] = c_groups;
    pc_word[12] = c_lanes;
    pc_word[13] = c_wide[31:0];
    pc_word[14] = c_wide[63:32];
    pc_word[15] = c_ang;
  end
endmodule
