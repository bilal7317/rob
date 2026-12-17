// ============================================================================
// csm_polar.sv - range code + (cos, sin) -> Q16 cell coordinates.
//   rc = rsr(code * range_to_cell_q32, 32-16)          (range_cells)
//   x  = rsr(rc * cos, 30),  y = rsr(rc * sin, 30)
// Widths: code < 2^16, r2c < 2^32 (validated) -> rc < 2^32; |x|,|y| <= 2^32
// -> 34-bit signed. Operands at cycle 0, result at cycle POLAR_LAT = 9.
// Shared by point_gen (reference scans) and offset_gen (new scan, LOCAL).
// ============================================================================
module csm_polar
  import csm_pkg::*;
(
  input  logic               clk,
  input  logic [15:0]        code,
  input  logic signed [31:0] cs,
  input  logic signed [31:0] sn,
  input  logic [31:0]        r2c,
  output logic signed [33:0] xr,
  output logic signed [33:0] yr
);
  localparam int L1 = 3, L2 = 4;
  logic signed [49:0] prc;
  logic signed [32:0] rc;
  logic signed [31:0] csd, snd;
  logic signed [64:0] px, py;

  csm_mul #(.AW(17), .BW(33), .LAT(L1)) u_rc (.clk, .a({1'b0, code}), .b({1'b0, r2c}), .p(prc));
  always_ff @(posedge clk) rc <= 33'((prc + 50'sd32768) >>> 16);           // cycle L1+1

  csm_delay #(.W(64), .N(L1+1)) u_dcs (.clk, .rst(1'b0), .d({cs, sn}), .q({csd, snd}));
  csm_mul #(.AW(33), .BW(32), .LAT(L2)) u_x (.clk, .a(rc), .b(csd), .p(px));
  csm_mul #(.AW(33), .BW(32), .LAT(L2)) u_y (.clk, .a(rc), .b(snd), .p(py));
  always_ff @(posedge clk) begin                                            // cycle L1+1+L2+1
    xr <= 34'((px + 65'sd536870912) >>> 30);
    yr <= 34'((py + 65'sd536870912) >>> 30);
  end
endmodule

// ============================================================================
// csm_point_gen.sv - point_gen of the C model (ip/s2dip_build.c).
//
// One stored reference scan -> stream of points relative to the new scan:
//   ox = pose_cells(ref.x - new.x), oy = pose_cells(ref.y - new.y)
//   for each beam with a range:  a = ref.th + beam0 + (i*beam_inc_q32 >> 32)
//                                x = ox + rsr(rc*cos(a),30), y = oy + rsr(rc*sin(a),30)
// The beam angle is accumulated: acc += beam_inc (mod 2^64), a uses acc[63:32],
// which equals the C expression bit for bit. Points are pushed in beam order,
// followed by one end-of-scan token. Coordinates are 52-bit signed Q16: exact
// for any int32 pose and any p2c < 2^32.
// ============================================================================
module csm_point_gen
  import csm_pkg::*;
#(
  parameter int FIFO_DEPTH = 16
) (
  input  logic               clk,
  input  logic               rst,
  input  logic               start,
  input  logic [4:0]         slot,
  input  pose_t              ref_pose,
  input  pose_t              new_pose,
  input  logic [11:0]        n_beams,
  input  logic [31:0]        beam0,
  input  logic [63:0]        beam_inc,
  input  logic [31:0]        r2c,
  input  logic [31:0]        p2c,
  output logic               busy,
  // scan store and trig ports
  output logic [15:0]        st_addr,
  input  logic [15:0]        st_data,
  output logic [31:0]        trig_angle,
  input  logic signed [31:0] trig_cs,
  input  logic signed [31:0] trig_sn,
  // point stream into the side-filter FIFO
  output logic               o_push,
  output logic               o_eos,
  output logic [10:0]        o_beam,
  output logic signed [51:0] o_x,
  output logic signed [51:0] o_y,
  input  logic [$clog2(FIFO_DEPTH+1)-1:0] o_count,
  output logic               cnt_point        // counter pulse (points_in)
);
  localparam int OXY_LAT = 3;
  localparam int POLAR_LAT = 9;
  localparam int PG_LAT = TRIG_LAT + POLAR_LAT + 1;   // issue -> push

  typedef enum logic [2:0] {S_IDLE, S_OXY, S_RUN, S_DRAIN, S_EOS} st_t;
  st_t st;
  logic [4:0]  sl;
  logic [31:0] th0;
  logic [11:0] nb, i;
  logic        last;                // == (i + 1 == nb), valid in S_RUN
  logic        nbz;                 // == (nb == 0), valid after start
  logic [63:0] acc;
  logic [2:0]  wcnt;
  logic [4:0]  inflight;
  logic [11:0] npts;
  logic signed [49:0] ox, oy;

  // ---- ox, oy = pose_cells(ref - new) ----
  logic signed [32:0] dx, dy;
  logic signed [65:0] pox, poy;
  always_ff @(posedge clk) begin
    dx <= 33'($signed(ref_pose.x)) - 33'($signed(new_pose.x));
    dy <= 33'($signed(ref_pose.y)) - 33'($signed(new_pose.y));
  end
  csm_mul #(.AW(33), .BW(33), .LAT(OXY_LAT)) u_ox (.clk, .a(dx), .b({1'b0, p2c}), .p(pox));
  csm_mul #(.AW(33), .BW(33), .LAT(OXY_LAT)) u_oy (.clk, .a(dy), .b({1'b0, p2c}), .p(poy));
  // ox/oy free-running (no FSM enable: retimable). The poses are held from
  // start until the scan's last point leaves, so ox/oy are valid from the
  // S_OXY exit (pox at start+4, ox at start+5) to the end of the scan.
  always_ff @(posedge clk) begin
    ox <= 50'((pox + 66'sd32768) >>> 16);
    oy <= 50'((poy + 66'sd32768) >>> 16);
  end

  // ---- issue ----
  // one slot for the token between the output stage and the FIFO, one for EOS
  // issue credit, registered one cycle ahead (timing: no FIFO count in the
  // issue loop). The original bound is o_count + inflight < FIFO_DEPTH - 2 (one
  // slot for the token between output stage and FIFO, one for EOS); the count
  // grows by at most 1 per cycle, so a value from the previous cycle with one
  // more slot of margin still satisfies it. Values and order are unchanged.
  logic can_issue;
  always_ff @(posedge clk)
    can_issue <= !rst && ((6'(o_count) + 6'(inflight)) < 6'(FIFO_DEPTH - 3));
  wire issue = (st == S_RUN) && can_issue;
  assign st_addr    = {sl, i[10:0]};
  assign trig_angle = th0 + acc[63:32];
  assign busy       = (st != S_IDLE);

  // ---- data path ----
  logic [15:0] code_d;
  logic        v_out;
  logic [10:0] beam_out;
  logic signed [33:0] xr, yr;
  logic issue_d2_v;
  logic [10:0] beam_d;

  csm_delay #(.W(16), .N(TRIG_LAT - STORE_LAT)) u_dcode (.clk, .rst(1'b0), .d(st_data), .q(code_d));
  csm_polar u_polar (.clk, .code(code_d), .cs(trig_cs), .sn(trig_sn), .r2c, .xr, .yr);
  csm_delay #(.W(1), .N(PG_LAT - 1), .RST(1)) u_dv (.clk, .rst, .d(issue), .q(v_out));
  csm_delay #(.W(11), .N(PG_LAT - 1)) u_db (.clk, .rst(1'b0), .d(i[10:0]), .q(beam_out));
  logic [15:0] code_out;
  csm_delay #(.W(16), .N(POLAR_LAT)) u_dc2 (.clk, .rst(1'b0), .d(code_d), .q(code_out));

  // output stage (cycle PG_LAT)
  always_ff @(posedge clk) begin
    o_push    <= 1'b0;
    o_eos     <= 1'b0;
    cnt_point <= 1'b0;
    if (rst) begin
      st <= S_IDLE;
      inflight <= '0;
    end else begin
      inflight <= inflight + {4'd0, issue} - {4'd0, v_out};
      if (v_out && code_out != RANGE_NONE) begin
        o_push    <= 1'b1;
        o_beam    <= beam_out;
        o_x       <= 52'(ox) + 52'(xr);
        o_y       <= 52'(oy) + 52'(yr);
        cnt_point <= 1'b1;
        npts      <= npts + 1'b1;
`ifdef CSM_TRACE
        csm_dpi_pt(int'(sl), int'(beam_out), longint'(52'(ox) + 52'(xr)), longint'(52'(oy) + 52'(yr)));
`endif
      end
      case (st)
        S_IDLE: if (start) begin
          sl   <= slot;
          th0  <= ref_pose.th + beam0;
          nb   <= n_beams;
          nbz  <= (n_beams == 12'd0);
          last <= (n_beams == 12'd1);      // i = 0
          i    <= '0;
          acc  <= '0;
          npts <= '0;
          wcnt <= '0;
          st   <= S_OXY;
        end
        S_OXY: begin                       // dx/dy register + multiplier latency
          wcnt <= wcnt + 1'b1;
          if (wcnt == 3'(OXY_LAT + 1)) begin
            st <= nbz ? S_DRAIN : S_RUN;
          end
        end
        S_RUN: if (issue) begin
          acc <= acc + beam_inc;
          i   <= i + 1'b1;
          last <= (i + 12'd2 == nb);       // nb stable since start
          if (last) st <= S_DRAIN;
        end
        S_DRAIN: if (inflight == 0 && !v_out && !o_push) st <= S_EOS;
        S_EOS: if (o_count < FIFO_DEPTH[$clog2(FIFO_DEPTH+1)-1:0]) begin
          o_push <= 1'b1;
          o_eos  <= 1'b1;
          st     <= S_IDLE;
`ifdef CSM_TRACE
          csm_dpi_points_end(int'(sl), int'(npts));
`endif
        end
        default: st <= S_IDLE;
      endcase
    end
  end
endmodule
