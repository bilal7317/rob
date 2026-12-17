// ============================================================================
// csm_lib.sv - generic building blocks: RAMs, ROM, delay lines, multipliers,
// FIFO, sequential divider. All synthesizable by Quartus Prime Pro and
// simulated by Verilator.
// ============================================================================

// ----------------------------------------------------------------------------
// Simple dual-port RAM: one write port, one read port, fixed read latency LAT
// (1 = registered address; 2 = + output register, the 300 MHz default).
// Read-during-write to the same address returns old data (callers never rely
// on it). Out-of-range addresses (D not a power of 2) are ignored / read 0.
// ----------------------------------------------------------------------------
module csm_ram_sdp #(
  parameter int    W    = 8,
  parameter int    D    = 256,
  parameter int    LAT  = 2,
  parameter        INIT = ""
) (
  input  logic                 clk,
  input  logic                 we,
  input  logic [$clog2(D)-1:0] waddr,
  input  logic [W-1:0]         wdata,
  input  logic [$clog2(D)-1:0] raddr,
  output logic [W-1:0]         rdata
);
  // Quartus inference template: one write port, one registered read port,
  // optional output pipeline. Out-of-range guards exist only in simulation
  // (synthesis treats such addresses as don't-care).
  // Block RAM forced: with automatic choice Quartus' resource-aware inference
  // moved several of these RAMs into registers once the 1128-M20K grid was
  // placed (see caveats.md). All csm_ram_sdp instances are M20K-sized.
  (* ramstyle = "M20K" *) logic [W-1:0] mem [0:D-1];
  logic [W-1:0] q0;

  generate if (INIT != "") begin : g_init
    initial $readmemh(INIT, mem);
  end endgenerate

`ifdef VERILATOR
  always_ff @(posedge clk) begin
    if (we && int'(waddr) < D) mem[waddr] <= wdata;
    q0 <= (int'(raddr) < D) ? mem[raddr] : '0;
  end
`else
  always_ff @(posedge clk) begin
    if (we) mem[waddr] <= wdata;
  end
  always_ff @(posedge clk) begin
    q0 <= mem[raddr];
  end
`endif

  generate if (LAT <= 1) begin : g_l1
    assign rdata = q0;
  end else begin : g_ln
    logic [W-1:0] q [1:LAT-1];
    always_ff @(posedge clk) begin
      q[1] <= q0;
      for (int i = 2; i < LAT; i++) q[i] <= q[i-1];
    end
    assign rdata = q[LAT-1];
  end endgenerate
endmodule

// ----------------------------------------------------------------------------
// Delay line: q = d delayed by N cycles (N = 0: wire). Optional reset to 0
// (use for valid bits).
// ----------------------------------------------------------------------------
module csm_delay #(
  parameter int W   = 1,
  parameter int N   = 1,
  parameter bit RST = 0
) (
  input  logic         clk,
  input  logic         rst,
  input  logic [W-1:0] d,
  output logic [W-1:0] q
);
  generate if (N == 0) begin : g_wire
    assign q = d;
  end else begin : g_reg
    logic [W-1:0] r [0:N-1];
    always_ff @(posedge clk) begin
      if (RST && rst) begin
        for (int i = 0; i < N; i++) r[i] <= '0;
      end else begin
        r[0] <= d;
        for (int i = 1; i < N; i++) r[i] <= r[i-1];
      end
    end
    assign q = r[N-1];
  end endgenerate
endmodule

// ----------------------------------------------------------------------------
// Signed multiplier, LAT >= 2: inputs registered, LAT-1 output registers.
// Operands presented in cycle t give the product in cycle t+LAT. Quartus maps
// it to DSP blocks (Agilex 5: 27x27 or 2 x 18x19) and retimes the registers.
// Unsigned operands: zero-extend by one bit at the caller.
// ----------------------------------------------------------------------------
module csm_mul #(
  parameter int AW  = 18,
  parameter int BW  = 18,
  parameter int LAT = 3
) (
  input  logic                    clk,
  input  logic signed [AW-1:0]    a,
  input  logic signed [BW-1:0]    b,
  output logic signed [AW+BW-1:0] p
);
  logic signed [AW-1:0]    ar;
  logic signed [BW-1:0]    br;
  logic signed [AW+BW-1:0] pr [0:LAT-2];
  always_ff @(posedge clk) begin
    ar <= a;
    br <= b;
    pr[0] <= ar * br;
    for (int i = 1; i < LAT-1; i++) pr[i] <= pr[i-1];
  end
  assign p = pr[LAT-2];
endmodule

// ----------------------------------------------------------------------------
// Synchronous FIFO, first-word fall-through, storage in registers (small
// depths only). count is the number of stored words.
// ----------------------------------------------------------------------------
module csm_fifo #(
  parameter int W     = 8,
  parameter int DEPTH = 4,
  parameter bit REGS  = 0          // 1: storage in registers (retimable), 0: MLAB
) (
  input  logic                     clk,
  input  logic                     rst,
  input  logic                     push,
  input  logic [W-1:0]             din,
  input  logic                     pop,
  output logic [W-1:0]             dout,
  output logic                     empty,
  output logic                     full,
  output logic [$clog2(DEPTH+1)-1:0] count
);
  localparam int AW = (DEPTH > 1) ? $clog2(DEPTH) : 1;
  logic [AW-1:0] wp, rp;
  logic [$clog2(DEPTH+1)-1:0] n;

  assign empty = (n == 0);
  assign full  = (n == DEPTH[$clog2(DEPTH+1)-1:0]);
  assign count = n;
  generate if (REGS) begin : g_regs
    (* ramstyle = "logic" *) logic [W-1:0] mem [0:DEPTH-1];
    always_ff @(posedge clk) if (push && !full) mem[wp] <= din;
    assign dout = mem[rp];
  end else begin : g_mlab
    (* ramstyle = "MLAB" *) logic [W-1:0] mem [0:DEPTH-1];   // small FIFOs: MLAB, not M20K
    always_ff @(posedge clk) if (push && !full) mem[wp] <= din;
    assign dout = mem[rp];
  end endgenerate

  always_ff @(posedge clk) begin
    if (rst) begin
      wp <= '0; rp <= '0; n <= '0;
    end else begin
      if (push && !full) begin
        wp <= (wp == AW'(DEPTH-1)) ? '0 : wp + 1'b1;
      end
      if (pop && !empty) rp <= (rp == AW'(DEPTH-1)) ? '0 : rp + 1'b1;
      n <= n + {{($clog2(DEPTH+1)-1){1'b0}}, (push && !full)} - {{($clog2(DEPTH+1)-1){1'b0}}, (pop && !empty)};
    end
  end
endmodule

// ----------------------------------------------------------------------------
// Sequential unsigned divider: q = n / d, r = n % d (restoring, 1 bit/cycle).
// d = 0 gives q = all ones (never used: callers guarantee d > 0).
// ----------------------------------------------------------------------------
module csm_udiv #(
  parameter int NW = 64,
  parameter int DW = 32
) (
  input  logic          clk,
  input  logic          rst,
  input  logic          start,
  input  logic [NW-1:0] n,
  input  logic [DW-1:0] d,
  output logic          busy,
  output logic          done,     // one-cycle pulse, q/r valid from then on
  output logic [NW-1:0] q,
  output logic [DW-1:0] r
);
  logic [NW-1:0] qn;
  logic [DW:0]   rem;
  logic [DW-1:0] dd;
  logic [$clog2(NW+1)-1:0] cnt;
  logic [DW:0]   trial;

  assign trial = {rem[DW-1:0], qn[NW-1]};

  always_ff @(posedge clk) begin
    done <= 1'b0;
    if (rst) begin
      busy <= 1'b0;
    end else if (start) begin
      busy <= 1'b1;
      qn   <= n;
      dd   <= d;
      rem  <= '0;
      cnt  <= NW[$clog2(NW+1)-1:0];
    end else if (busy) begin
      if (trial >= {1'b0, dd}) begin
        rem <= trial - {1'b0, dd};
        qn  <= {qn[NW-2:0], 1'b1};
      end else begin
        rem <= trial;
        qn  <= {qn[NW-2:0], 1'b0};
      end
      cnt <= cnt - 1'b1;
      if (cnt == 1) begin
        busy <= 1'b0;
        done <= 1'b1;
      end
    end
  end
  assign q = qn;
  assign r = rem[DW-1:0];
endmodule

// ----------------------------------------------------------------------------
// div_round of the C model for a signed numerator and positive denominator:
//   a >= 0 ? (a + b/2) / b : -((-a + b/2) / b)
// ----------------------------------------------------------------------------
module csm_div_round #(
  parameter int NW = 64,
  parameter int DW = 32
) (
  input  logic                 clk,
  input  logic                 rst,
  input  logic                 start,
  input  logic signed [NW-1:0] a,
  input  logic        [DW-1:0] b,
  output logic                 busy,
  output logic                 done,
  output logic signed [NW-1:0] q
);
  logic          neg;
  logic [NW-1:0] mag, uq;
  logic [DW-1:0] ur;
  logic          dbusy, ddone;

  assign mag = (a[NW-1] ? -a : a) + NW'(b >> 1);
  always_ff @(posedge clk) if (start) neg <= a[NW-1];

  csm_udiv #(.NW(NW), .DW(DW)) u_div (
    .clk, .rst, .start, .n(mag), .d(b), .busy(dbusy), .done(ddone), .q(uq), .r(ur));

  assign busy = dbusy;
  assign done = ddone;
  assign q    = neg ? -$signed(uq) : $signed(uq);
endmodule

// ----------------------------------------------------------------------------
// Division by 5 of a 22-bit address: q = floor(A/5) = (A*838861) >> 22, exact
// for every A < 2^22 (checked exhaustively), r = A - 5q in 0..4.
// Operand in cycle t, q and r in cycle t+DIV5_LAT (4): 3-stage DSP (an
// Agilex 5 DSP needs input, pipeline and output registers for 300 MHz).
// ----------------------------------------------------------------------------
module csm_div5 (
  input  logic        clk,
  input  logic [21:0] a,
  output logic [19:0] q,
  output logic [2:0]  r
);
  logic signed [44:0] p;
  logic [21:0]        a1, a2, a3;
  csm_mul #(.AW(23), .BW(22), .LAT(3)) u_m (.clk, .a({1'b0, a}), .b(22'sd838861), .p(p));
  always_ff @(posedge clk) begin
    a1 <= a;
    a2 <= a1;
    a3 <= a2;
    q  <= p[41:22];
    r  <= 3'(a3 - 22'(p[41:22]) * 22'd5);
  end
endmodule
