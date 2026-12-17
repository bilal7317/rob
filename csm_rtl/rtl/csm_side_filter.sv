// ============================================================================
// csm_side_filter.sv - side_filter of the C model (ip/s2dip_build.c).
//
// Keeps points seen from the same side as the new scan (at the origin).
//   f = first point; for each point p:
//     if (fx-px)^2 + (fy-py)^2 > same_side_min_d2:          ("turn")
//        ss = fx*py - fy*px;  f = p
//        ss >= 0 : release every pending point except p
//        ss <  0 : drop them
//        pending = {p}
//   end of scan: pending points are dropped.
// Exact arithmetic: if |dx| or |dy| does not fit 33 bits signed, d2 >= 2^64 >
// any int64 threshold (turn); else the squares are exact in 66 bits. The
// cross product is exact on the full 52-bit coordinates (105 bits).
//
// Pending buffer: the envelope requires 2048 points or a provably lossless
// equivalent. Points are written into a 2048-entry ring in arrival order:
// [rd, commit) released (read by grid_writer), [pstart, wr) pending. A turn
// either moves commit up to p, or rewrites p at pstart (drop). A scan holds
// at most 2048 points, so the ring never loses a point (it stalls when full).
// Entry = {beam, gx, gy, ok}: the grid writer needs only the cell, computed
// here as gx = rsr(x,16) + half, ok = 0 <= gx,gy < roi_side.
// ============================================================================
module csm_side_filter
  import csm_pkg::*;
(
  input  logic               clk,
  input  logic               rst,
  input  logic               clr,           // match start: pointers and counters
  // input stream (FWFT FIFO from point_gen)
  input  logic               in_valid,
  input  logic               in_eos,
  input  logic [10:0]        in_beam,
  input  logic signed [51:0] in_x,
  input  logic signed [51:0] in_y,
  output logic               in_pop,
  // configuration
  input  logic               same_side,
  input  logic signed [63:0] min_d2,
  input  logic [10:0]        half,
  input  logic [10:0]        roi,
  // released points (FWFT) to grid_writer
  output logic               out_valid,
  output logic [33:0]        out_data,      // {beam, gx, gy, ok}
  input  logic               out_pop,
  output logic               idle,
  // counters
  output logic [31:0]        cnt_kept,
  output logic [31:0]        cnt_pend_max
);
  localparam int CALC_LAT = 8;
  typedef enum logic [1:0] {S_IDLE, S_CALC, S_DECIDE} st_t;
  st_t st;

  logic signed [51:0] fx, fy, px, py;
  logic [10:0] pbeam;
  logic        have_first;
  logic [11:0] wr, pstart, commit, rd;
  logic [2:0]  wcnt;
  logic [11:0] scan_kept;

  // ---- turn arithmetic ----
  logic signed [52:0] dx, dy;
  logic               far_r;
  logic signed [65:0] sqx, sqy;
  logic signed [103:0] c1, c2;
  logic               turn, keep;

  always_ff @(posedge clk) begin
    dx <= 53'(fx) - 53'(px);
    dy <= 53'(fy) - 53'(py);
    far_r <= (dx[52:32] != {21{dx[32]}}) || (dy[52:32] != {21{dy[32]}});
  end
  csm_mul #(.AW(33), .BW(33), .LAT(4)) u_sx (.clk, .a(dx[32:0]), .b(dx[32:0]), .p(sqx));
  csm_mul #(.AW(33), .BW(33), .LAT(4)) u_sy (.clk, .a(dy[32:0]), .b(dy[32:0]), .p(sqy));
  csm_mul #(.AW(52), .BW(52), .LAT(5)) u_c1 (.clk, .a(fx), .b(py), .p(c1));
  csm_mul #(.AW(52), .BW(52), .LAT(5)) u_c2 (.clk, .a(fy), .b(px), .p(c2));

  // one more stage each for the 66-bit sum and the 105-bit difference (timing)
  logic far_d;
  logic signed [67:0]  d2_r;
  logic signed [104:0] cr_r;
  csm_delay #(.W(1), .N(4)) u_dfar (.clk, .rst(1'b0), .d(far_r), .q(far_d));
  always_ff @(posedge clk) begin
    d2_r <= $signed({2'b00, sqx} + {2'b00, sqy});
    cr_r <= 105'(c1) - 105'(c2);
    turn <= far_d || (d2_r > 68'(min_d2));
    keep <= !cr_r[104];
  end

  // ---- cell of the point ----
  // C: gx = (int32_t)rsr(p.x, 16) + half  (the cast wraps to 32 bits)
  logic signed [36:0] gx, gy;
  logic signed [35:0] rx, ry;
  assign rx = 36'((px + 52'sd32768) >>> 16);
  assign ry = 36'((py + 52'sd32768) >>> 16);
  always_ff @(posedge clk) begin
    gx <= 37'($signed(rx[31:0])) + $signed({26'd0, half});
    gy <= 37'($signed(ry[31:0])) + $signed({26'd0, half});
  end
  wire ok_now = (gx >= 0) && (gx < $signed({26'd0, roi})) && (gy >= 0) && (gy < $signed({26'd0, roi}));
  wire [33:0] entry = {pbeam, gx[10:0], gy[10:0], ok_now};

  // ---- ring buffer ----
  logic        bwe;
  logic [10:0] bwa;
  logic [33:0] bwd;
  logic [10:0] bra;
  logic [33:0] brd;
  csm_ram_sdp #(.W(34), .D(MAX_BEAMS), .LAT(RAM_LAT)) u_buf (
    .clk, .we(bwe), .waddr(bwa), .wdata(bwd), .raddr(bra), .rdata(brd));

  // ring space, registered with one entry of margin (timing: no 12-bit
  // subtract in the pop loop; at most one entry is written per point)
  logic space;
  always_ff @(posedge clk) space <= (wr - rd) < 12'd2047;
  assign in_pop = (st == S_IDLE) && in_valid && (in_eos || space);

  wire [11:0] n_pend = wr + 12'd1 - pstart;

  // buffer write (combinational, in S_DECIDE): written at the edge that also
  // updates commit, so a released entry is in the RAM before it is read
  always_comb begin
    bwe = (st == S_DECIDE) && !rst && !clr;
    bwd = entry;
    bwa = (same_side && turn && !keep) ? pstart[10:0] : wr[10:0];
  end

  always_ff @(posedge clk) begin
    if (rst || clr) begin
      st <= S_IDLE;
      wr <= '0; pstart <= '0; commit <= '0;
      have_first <= 1'b0;
      if (clr) begin
        cnt_kept <= '0; cnt_pend_max <= '0;
      end
      scan_kept <= '0;
    end else begin
      case (st)
        S_IDLE: if (in_pop) begin
          if (in_eos) begin
            if (same_side) wr <= pstart;
            else           pstart <= wr;
            have_first <= 1'b0;
`ifdef CSM_TRACE
            csm_dpi_kept_end(int'(scan_kept));
`endif
            scan_kept <= '0;
          end else begin
            px <= in_x; py <= in_y; pbeam <= in_beam;
            if (!have_first) begin
              fx <= in_x; fy <= in_y; have_first <= 1'b1;
            end
            wcnt <= '0;
            st   <= S_CALC;
          end
        end
        S_CALC: begin
          wcnt <= wcnt + 1'b1;
          if (!same_side) st <= S_DECIDE;
          else if (wcnt == 3'(CALC_LAT - 1)) st <= S_DECIDE;
        end
        S_DECIDE: begin
          st  <= S_IDLE;
          if (!same_side) begin
            wr <= wr + 1'b1;
            commit <= wr + 1'b1;
            cnt_kept <= cnt_kept + 1'b1;
            scan_kept <= scan_kept + 1'b1;
          end else begin
            if ({20'd0, n_pend} > cnt_pend_max) cnt_pend_max <= {20'd0, n_pend};
            if (!turn) begin
              wr  <= wr + 1'b1;
            end else if (keep) begin
              cnt_kept  <= cnt_kept + {20'd0, wr - pstart};
              scan_kept <= scan_kept + (wr - pstart);
              commit <= wr;
              pstart <= wr;
              wr <= wr + 1'b1;
              fx <= px; fy <= py;
            end else begin
              wr  <= pstart + 1'b1;
              fx <= px; fy <= py;
            end
          end
        end
        default: st <= S_IDLE;
      endcase
    end
  end

  // ---- reader: released entries -> output queue ----
  logic [2:0] rinf;          // reads in flight
  logic       rv1, rv2;
  logic       q_empty, q_full;
  logic [2:0] q_cnt;
  wire  rissue = (rd != commit) && ({1'b0, q_cnt} + {1'b0, rinf}) < 4'd4;
  assign bra = rd[10:0];
  always_ff @(posedge clk) begin
    if (rst || clr) begin
      rd <= '0; rv1 <= 1'b0; rv2 <= 1'b0; rinf <= '0;
    end else begin
      if (rissue) rd <= rd + 1'b1;
      rv1 <= rissue;
      rv2 <= rv1;
      rinf <= rinf + {2'd0, rissue} - {2'd0, rv2};
    end
  end
  csm_fifo #(.W(34), .DEPTH(4)) u_q (
    .clk, .rst(rst || clr), .push(rv2), .din(brd), .pop(out_pop), .dout(out_data),
    .empty(q_empty), .full(q_full), .count(q_cnt));
  assign out_valid = !q_empty;

  assign idle = (st == S_IDLE) && !in_valid && (rd == commit) && q_empty && (rinf == 0);
endmodule
