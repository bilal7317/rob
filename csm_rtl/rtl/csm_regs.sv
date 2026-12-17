// ============================================================================
// csm_regs.sv - register bank (s2dip_regs of the C model) on an Avalon-MM
// slave: 32-bit data, 14-bit word address, read latency 3 (readdatavalid),
// no wait states.
//
//   - two match register sets (s2dip_match_regs, set 0 normal / set 1 loop)
//   - scan filter (s2dip_filter_regs), match command and reference list
//   - set_pose command (s2dip_cmd_set_pose)
//   - blur kernel bytes (written to the kernel RAM in csm_grid_writer)
//   - read-only status, results and performance counters
//
// While a match is running, writes to configuration registers are ignored
// and STATUS.WR_BUSY is set (one active match; the host schedules commands).
// ============================================================================
module csm_regs
  import csm_pkg::*;
#(
  parameter int LANES = 16,
  parameter int TAG_W = 32
) (
  input  logic        clk,
  input  logic        rst,
  // Avalon-MM slave
  input  logic [13:0] avs_address,
  input  logic        avs_write,
  input  logic [31:0] avs_writedata,
  input  logic        avs_read,
  output logic [31:0] avs_readdata,
  output logic        avs_readdatavalid,
  // configuration
  output mregs_t      mregs [2],
  output logic [31:0] fmin,
  output logic [31:0] fmax,
  output logic [31:0] cmd,
  output logic [7:0]  refs [MAX_REFS],
  // commands
  output logic        start,          // pulse
  output logic        set_pose,       // pulse
  output logic [4:0]  sp_slot,
  output pose_t       sp_pose,
  // kernel RAM write port
  output logic        kw_en,
  output logic [11:0] kw_addr,        // {set, k[10:0]}
  output logic [7:0]  kw_data,
  // status / results / counters
  input  logic        busy,
  input  logic        done,
  input  logic        error,
  input  logic        init_busy,
  input  logic [7:0]  err_code,
  input  logic        store_err,      // pulse
  input  logic [31:0] res_word [32],  // RA_RES + i
  input  logic [31:0] pc_word  [16]   // RA_PC + i
);
  // local reset register: the register bank's large synchronous clear starts
  // from a register next to it (timing); reset lands one cycle later
  logic rst_l;
  always_ff @(posedge clk) rst_l <= rst;

  // ---- storage of the two match sets as 64 words each ----
  logic [31:0] mw [2][64];
  logic [31:0] fmin_r, fmax_r, cmd_r, sp_slot_r, sp_x_r, sp_y_r, sp_th_r;
  logic [7:0]  ref_r [MAX_REFS];
  logic        st_wr_busy, st_store_err;

  // which set offsets are registers
  function automatic bit mo_defined(input int o);
    case (o)
      MO_N_BEAMS, MO_BEAM0, MO_BEAM_INC, MO_BEAM_INC+1, MO_R2C, MO_R2C+1, MO_P2C, MO_P2C+1,
      MO_C2P, MO_C2P+1, MO_ROI, MO_KH, MO_CELL_MAX, MO_SAME_SIDE, MO_SSMIN, MO_SSMIN+1,
      MO_N_EXPAND, MO_ZERO, MO_ZERO+1, MO_DCOEF, MO_DCOEF+1, MO_DMIN, MO_ACOEF, MO_ACOEF+1,
      MO_AMIN, MO_COVB, MO_COVB+1: return 1'b1;
      default: begin
        if (o >= MO_COARSE && o < MO_COARSE + 7) return 1'b1;
        if (o >= MO_FINE && o < MO_FINE + 7) return 1'b1;
        if (o >= MO_EXP_N_ANG && o < MO_EXP_N_ANG + MAX_EXPAND) return 1'b1;
        if (o >= MO_EXP_START && o < MO_EXP_START + MAX_EXPAND) return 1'b1;
        return 1'b0;
      end
    endcase
  endfunction

  wire wr = avs_write;
  wire [13:0] a = avs_address;
  wire is_set  = (a >= 14'(RA_SET0)) && (a < 14'(RA_SET0 + 'h80));
  wire is_kern = (a >= 14'(RA_KERN)) && (a < 14'(RA_KERN + 'h1000));
  wire is_cfg  = is_set || is_kern || a == 14'(RA_CMD) || a == 14'(RA_FMIN) || a == 14'(RA_FMAX) ||
                 (a >= 14'(RA_SP_SLOT) && a <= 14'(RA_SP_TH)) ||
                 (a >= 14'(RA_REF0) && a < 14'(RA_REF0 + MAX_REFS));
  // busy_eff: a START written in the previous cycle is already "busy" (the
  // match controller sees it one cycle later); config writes must not leak
  // into the match that is starting.
  logic busy_r, start_d;
  always_ff @(posedge clk) begin
    busy_r  <= busy;
    start_d <= start;
  end
  wire busy_eff = busy_r || start || start_d;   // busy is 2 cycles behind a START write
  wire cfg_ok  = wr && is_cfg && !busy_eff;

  always_ff @(posedge clk) begin
    start    <= 1'b0;
    set_pose <= 1'b0;
    kw_en    <= 1'b0;
    if (rst_l) begin
      for (int s = 0; s < 2; s++) for (int o = 0; o < 64; o++) mw[s][o] <= '0;
      fmin_r <= '0; fmax_r <= '0; cmd_r <= '0;
      sp_slot_r <= '0; sp_x_r <= '0; sp_y_r <= '0; sp_th_r <= '0;
      for (int j = 0; j < MAX_REFS; j++) ref_r[j] <= '0;
      st_wr_busy <= 1'b0; st_store_err <= 1'b0;
    end else begin
      if (store_err) st_store_err <= 1'b1;
      if (wr && is_cfg && busy_eff) st_wr_busy <= 1'b1;
      if (cfg_ok) begin
        if (is_set) begin
          for (int o = 0; o < 64; o++)
            if (mo_defined(o) && a[5:0] == 6'(o))
              mw[a[6]][o] <= (o == MO_CELL_MAX) ? {24'd0, avs_writedata[7:0]} : avs_writedata;
        end
        if (a == 14'(RA_CMD))     cmd_r     <= {18'd0, avs_writedata[13:0]};
        if (a == 14'(RA_FMIN))    fmin_r    <= avs_writedata;
        if (a == 14'(RA_FMAX))    fmax_r    <= avs_writedata;
        if (a == 14'(RA_SP_SLOT)) sp_slot_r <= {24'd0, avs_writedata[7:0]};
        if (a == 14'(RA_SP_X))    sp_x_r    <= avs_writedata;
        if (a == 14'(RA_SP_Y))    sp_y_r    <= avs_writedata;
        if (a == 14'(RA_SP_TH))   sp_th_r   <= avs_writedata;
        for (int j = 0; j < MAX_REFS; j++)
          if (a == 14'(RA_REF0 + j)) ref_r[j] <= avs_writedata[7:0];
        if (is_kern && a[10:0] < 11'(KS_MAX*KS_MAX)) begin
          kw_en   <= 1'b1;
          kw_addr <= {a[11], a[10:0]};
          kw_data <= avs_writedata[7:0];
        end
      end
      if (wr && a == 14'(RA_CTRL)) begin
        if (avs_writedata[0]) begin
          if (!busy_eff) start <= 1'b1;            // held by csm_match_ctrl until sweeps / scan end
          else           st_wr_busy <= 1'b1;
        end
        if (avs_writedata[1]) begin
          if (busy_eff)                    st_wr_busy   <= 1'b1;
          else if (sp_slot_r >= N_SLOTS)   st_store_err <= 1'b1;   // C model: FATAL "bad slot"
          else                             set_pose     <= 1'b1;
        end
        if (avs_writedata[2]) begin
          st_wr_busy <= 1'b0; st_store_err <= 1'b0;
        end
      end
    end
  end

  // ---- outputs ----
  assign fmin    = fmin_r;
  assign fmax    = fmax_r;
  assign cmd     = cmd_r;
  assign refs    = ref_r;
  assign sp_slot = sp_slot_r[4:0];
  assign sp_pose = '{x: sp_x_r, y: sp_y_r, th: sp_th_r};

  function automatic pass_t pass_of(input logic [31:0] w [64], input int b);
    pass_t p;
    p.n_xy      = w[b + 0];
    p.xy_start  = {w[b + 2], w[b + 1]};
    p.xy_step   = w[b + 3];
    p.n_ang     = w[b + 4];
    p.ang_start = w[b + 5];
    p.ang_step  = w[b + 6];
    return p;
  endfunction

  generate for (genvar s = 0; s < 2; s++) begin : g_set
    always_comb begin
      mregs[s].n_beams     = mw[s][MO_N_BEAMS];
      mregs[s].beam0       = mw[s][MO_BEAM0];
      mregs[s].beam_inc    = {mw[s][MO_BEAM_INC+1], mw[s][MO_BEAM_INC]};
      mregs[s].r2c         = {mw[s][MO_R2C+1], mw[s][MO_R2C]};
      mregs[s].p2c         = {mw[s][MO_P2C+1], mw[s][MO_P2C]};
      mregs[s].c2p         = {mw[s][MO_C2P+1], mw[s][MO_C2P]};
      mregs[s].roi_side    = mw[s][MO_ROI];
      mregs[s].kernel_half = mw[s][MO_KH];
      mregs[s].cell_max    = mw[s][MO_CELL_MAX][7:0];
      mregs[s].same_side   = mw[s][MO_SAME_SIDE];
      mregs[s].ss_min_d2   = {mw[s][MO_SSMIN+1], mw[s][MO_SSMIN]};
      mregs[s].coarse      = pass_of(mw[s], MO_COARSE);
      mregs[s].fine        = pass_of(mw[s], MO_FINE);
      mregs[s].n_expand    = mw[s][MO_N_EXPAND];
      for (int k = 0; k < MAX_EXPAND; k++) begin
        mregs[s].exp_n_ang[k] = mw[s][MO_EXP_N_ANG + k];
        mregs[s].exp_start[k] = mw[s][MO_EXP_START + k];
      end
      mregs[s].zero_score  = {mw[s][MO_ZERO+1], mw[s][MO_ZERO]};
      mregs[s].dist_coef   = {mw[s][MO_DCOEF+1], mw[s][MO_DCOEF]};
      mregs[s].dist_min    = mw[s][MO_DMIN];
      mregs[s].ang_coef    = {mw[s][MO_ACOEF+1], mw[s][MO_ACOEF]};
      mregs[s].ang_min     = mw[s][MO_AMIN];
      mregs[s].cov_band    = {mw[s][MO_COVB+1], mw[s][MO_COVB]};
    end
  end endgenerate

  // ---- read path (latency 3): address register, group select, final select ----
  logic        rd1, rd2;
  logic [13:0] ra1;
  // free-running copy of the result words (timing): the readback mux sees
  // plain registers, not the match controller's state-decoded enables.
  // One cycle later than the result registers; status is also registered
  // and a host read takes >= 3 cycles, so a read after DONE sees new values.
  logic [31:0] res_q [32];
  always_ff @(posedge clk) res_q <= res_word;
  logic [31:0] pc_q [16];                     // same for the counters
  always_ff @(posedge clk) pc_q <= pc_word;
  logic [31:0] status;
  logic [31:0] rb_misc, rb_set, rb_res, rb_pc;
  logic [2:0]  rb_sel;
  // status registered before the read mux (timing: no FSM state in the read
  // path); a read sees the status of the previous cycle
  always_ff @(posedge clk)
    status <= {16'd0, err_code, 2'b00, st_store_err, st_wr_busy, init_busy, error, done, busy};

  // stage 1: per set and 16-word group, a 16:1 select; one-hot decode of the
  // misc registers and the reference-byte pre-select, next to the address register
  logic [31:0] rb_set_a [2][4];
  logic        d_id, d_ver, d_st, d_cmd, d_fmin, d_fmax, d_caps, d_spsl, d_spx, d_spy, d_spth, d_ref;
  logic [7:0]  ref_a;
  always_ff @(posedge clk) begin
    for (int s = 0; s < 2; s++)
      for (int gq = 0; gq < 4; gq++)
        rb_set_a[s][gq] <= mw[s][6'(16*gq) | 6'(avs_address[3:0])];
    d_id   <= (avs_address == 14'(RA_ID));
    d_ver  <= (avs_address == 14'(RA_VERSION));
    d_st   <= (avs_address == 14'(RA_STATUS));
    d_cmd  <= (avs_address == 14'(RA_CMD));
    d_fmin <= (avs_address == 14'(RA_FMIN));
    d_fmax <= (avs_address == 14'(RA_FMAX));
    d_caps <= (avs_address == 14'(RA_CAPS));
    d_spsl <= (avs_address == 14'(RA_SP_SLOT));
    d_spx  <= (avs_address == 14'(RA_SP_X));
    d_spy  <= (avs_address == 14'(RA_SP_Y));
    d_spth <= (avs_address == 14'(RA_SP_TH));
    d_ref  <= (avs_address >= 14'(RA_REF0)) && (avs_address < 14'(RA_REF0 + MAX_REFS));
    ref_a  <= ref_r[5'(avs_address - 14'(RA_REF0))];
  end
  always_ff @(posedge clk) begin
    if (rst_l) begin
      rd1 <= 1'b0; rd2 <= 1'b0;
      avs_readdatavalid <= 1'b0;
    end else begin
      rd1 <= avs_read;
      rd2 <= rd1;
      avs_readdatavalid <= rd2;
    end
    ra1 <= avs_address;
    // stage 2: one candidate per address group
    rb_misc <= ({32{d_id}}   & ID_VALUE)
             | ({32{d_ver}}  & VERSION_VALUE)
             | ({32{d_st}}   & status)
             | ({32{d_cmd}}  & cmd_r)
             | ({32{d_fmin}} & fmin_r)
             | ({32{d_fmax}} & fmax_r)
             | ({32{d_caps}} & {8'd0, 8'(MAX_AXIS), 8'(TAG_W), 8'(LANES)})
             | ({32{d_spsl}} & sp_slot_r)
             | ({32{d_spx}}  & sp_x_r)
             | ({32{d_spy}}  & sp_y_r)
             | ({32{d_spth}} & sp_th_r)
             | ({32{d_ref}}  & {24'd0, ref_a});
    rb_res <= res_q[ra1[4:0]];
    rb_pc  <= pc_q[ra1[3:0]];
    rb_set <= rb_set_a[ra1[6]][ra1[5:4]];
    if (ra1 >= 14'(RA_RES) && ra1 < 14'(RA_RES + 32))          rb_sel <= 3'd1;
    else if (ra1 >= 14'(RA_PC) && ra1 < 14'(RA_PC + 16))       rb_sel <= 3'd2;
    else if (ra1 >= 14'(RA_SET0) && ra1 < 14'(RA_SET0 + 'h80)) rb_sel <= 3'd3;
    else                                                        rb_sel <= 3'd0;
    // stage 3
    case (rb_sel)
      3'd1:    avs_readdata <= rb_res;
      3'd2:    avs_readdata <= rb_pc;
      3'd3:    avs_readdata <= rb_set;
      default: avs_readdata <= rb_misc;
    endcase
  end
endmodule
