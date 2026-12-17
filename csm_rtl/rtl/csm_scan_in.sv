// ============================================================================
// csm_scan_in.sv - scan input, scan_filter and scan_store of the C model
// (s2dip_cmd_store_scan, scan_filter_run, scan_store).
//
// Scan input stream (valid/ready), one range code per beat:
//   s_sop  first beat of a scan; s_slot and s_pose are sampled on it
//   exactly N = set-0 n_beams beats per scan (as s2dip_cmd_store_scan)
// Scan filter:  c == 0xFFFF || c < range_min || c > range_max  ->  0xFFFF
// Scan store:   31 x 2048 x 16-bit codes (M20K) + 31 x 96-bit poses (regs).
// After reset the store is swept to 0xFFFF ("no return"), as s2dip_create.
// The stream is stalled while a match runs or during the reset sweep.
// ============================================================================
module csm_scan_in
  import csm_pkg::*;
(
  input  logic        clk,
  input  logic        rst,
  // stream
  input  logic        s_valid,
  output logic        s_ready,
  input  logic        s_sop,
  input  logic [4:0]  s_slot,
  input  pose_t       s_pose,
  input  logic [15:0] s_range,
  // configuration
  input  logic [31:0] fmin,
  input  logic [31:0] fmax,
  input  logic [31:0] n_beams0,       // set-0 n_beams (raw register)
  input  logic        block,          // match running
  input  logic        block_sop,      // START pending: no new scan may begin
  // set_pose command
  input  logic        sp_we,
  input  logic [4:0]  sp_slot,
  input  pose_t       sp_pose,
  // store read port (point_gen / offset_gen), latency STORE_LAT
  input  logic [15:0] rd_addr,        // {slot, beam}
  output logic [15:0] rd_data,
  // pose read ports (select registered + data registered, latency 2)
  input  logic [4:0]  pa_slot,
  output pose_t       pa_pose,
  input  logic [4:0]  pb_slot,
  output pose_t       pb_pose,
  // status
  output logic        init_busy,
  output logic        scan_busy,      // a scan is being stored
  output logic        store_err       // one-cycle pulse
);
  pose_t       pose [N_SLOTS];
  logic        init;
  logic [15:0] init_addr;
  logic        active;
  logic [4:0]  cur_slot;
  logic [11:0] cur_n, cur_i;
  logic        cur_last;   // == (cur_i + 1 == cur_n) while active

  // ---- store RAM ----
  logic        we;
  logic [15:0] waddr;
  logic [15:0] wdata;
  logic [15:0] rd_addr_r;          // address register: the store is 62 M20K deep
  always_ff @(posedge clk) rd_addr_r <= rd_addr;
  logic        we_r;                 // write register (62-M20K fan-out)
  logic [15:0] waddr_r, wdata_r;
  always_ff @(posedge clk) begin
    we_r <= we && !rst; waddr_r <= waddr; wdata_r <= wdata;
  end
  csm_ram_sdp #(.W(16), .D(STORE_DEPTH), .LAT(STORE_LAT - 1)) u_store (
    .clk, .we(we_r), .waddr(waddr_r), .wdata(wdata_r), .raddr(rd_addr_r), .rdata(rd_data));

  assign s_ready   = !init && !block && !(block_sop && s_sop);
  assign init_busy = init;

  // input register: every accepted beat is registered before the filter and
  // the store write (timing); a registered beat counts as "scan busy"
  logic        b_v, b_sop;
  logic [4:0]  b_slot;
  pose_t       b_pose;
  logic [15:0] b_range;
  logic [N_SLOTS-1:0] b_sop_hit;     // == b_v && b_sop && (b_slot == s), pre-decoded
  always_ff @(posedge clk) begin
    b_v <= !rst && !init && s_valid && s_ready;
    for (int s = 0; s < N_SLOTS; s++)
      b_sop_hit[s] <= !rst && !init && s_valid && s_ready && s_sop && (s_slot == 5'(s));
    if (s_valid && s_ready) begin
      b_sop <= s_sop; b_slot <= s_slot; b_pose <= s_pose; b_range <= s_range;
    end
  end
  assign scan_busy = active || b_v;

  // scan filter (scan_filter_run)
  logic [15:0] filt;
  assign filt = (b_range == RANGE_NONE || {16'd0, b_range} < fmin || {16'd0, b_range} > fmax)
                ? RANGE_NONE : b_range;

  wire beat     = b_v;
  wire nb_ok    = ($signed(n_beams0) >= 1) && ($signed(n_beams0) <= MAX_BEAMS);
  wire sop_ok   = nb_ok && (b_slot < 5'(N_SLOTS));

  always_ff @(posedge clk) begin
    we        <= 1'b0;
    store_err <= 1'b0;
    if (rst) begin
      init      <= 1'b1;
      init_addr <= '0;
      active    <= 1'b0;
    end else if (init) begin
      we        <= 1'b1;
      waddr     <= init_addr;
      wdata     <= RANGE_NONE;
      init_addr <= init_addr + 1'b1;
      if (init_addr == 16'(STORE_DEPTH - 1)) init <= 1'b0;
    end else begin
      if (beat) begin
        if (b_sop) begin
          if (active) store_err <= 1'b1;        // previous scan incomplete
          if (sop_ok) begin
            we     <= 1'b1;
            waddr  <= {b_slot, 11'd0};
            wdata  <= filt;
            cur_slot <= b_slot;
            cur_n  <= n_beams0[11:0];
            cur_i  <= 12'd1;
            cur_last <= (n_beams0[11:0] == 12'd2);
            active <= (n_beams0[11:0] != 12'd1);
          end else begin
            active <= 1'b0;
            store_err <= 1'b1;
          end
        end else if (active) begin
          we    <= 1'b1;
          waddr <= {cur_slot, cur_i[10:0]};
          wdata <= filt;
          cur_i <= cur_i + 1'b1;
          cur_last <= (cur_i + 12'd2 == cur_n);
          if (cur_last) active <= 1'b0;
        end else begin
          store_err <= 1'b1;                    // beat outside a scan
        end
      end
    end
  end

  // pose registers (31 x 96): per-slot write enables pre-decoded, and a local
  // reset copy per slot (no reset itself: retimable). A scan's SOP pose has
  // priority over set_pose, as before. Clear one cycle after rst (rst lasts
  // >= 2 cycles; nothing reads the poses during reset).
  (* dont_merge *) logic [N_SLOTS-1:0] pose_clr;
  always_ff @(posedge clk) pose_clr <= {N_SLOTS{rst}};
  always_ff @(posedge clk) begin
    for (int s = 0; s < N_SLOTS; s++) begin
      if (pose_clr[s])                        pose[s] <= '0;
      else if (b_sop_hit[s] && nb_ok)         pose[s] <= b_pose;
      else if (sp_we && sp_slot == 5'(s))     pose[s] <= sp_pose;
    end
  end

  // read-select registers (timing, no reset: retimable/duplicable); the pose
  // data is still read every cycle. Pose read latency is 2 from the select.
  logic [4:0] pa_slot_q, pb_slot_q;
  logic       pa_ok_q, pb_ok_q;
  always_ff @(posedge clk) begin
    pa_slot_q <= pa_slot; pa_ok_q <= (pa_slot < 5'(N_SLOTS));
    pb_slot_q <= pb_slot; pb_ok_q <= (pb_slot < 5'(N_SLOTS));
  end
  always_ff @(posedge clk) begin
    pa_pose <= pa_ok_q ? pose[pa_slot_q] : '0;
    pb_pose <= pb_ok_q ? pose[pb_slot_q] : '0;
  end
endmodule
