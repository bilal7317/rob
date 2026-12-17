// ============================================================================
// csm_trig.sv - trig_unit of the C model (ip/s2dip_units.c: trig_lookup).
//
//   idx = (a + 2^(31-16)) >> 16          nearest of 2^16 entries per turn
//   cos = cos_tab[idx], sin = sin_tab[idx], Q30, range [-2^30, 2^30]
//
// Storage is a quarter-wave sine ROM of unsigned magnitudes: 16384 words x 31
// bits in M20K plus the single entry q[16384] = 2^30 as a constant, i.e. the
// "16385 x 31" ROM of the envelope. Sign and mirror are reconstructed:
//   quadrant 0: q[k]  1: q[16384-k]  2: -q[k]  3: -q[16384-k]
//   cos(idx) = sin(idx + 16384)
// tools/csm_vecgen --trig-rom checks this reconstruction against the C tables
// for all 65536 entries. Two lookups (sin, cos) per cycle, latency TRIG_LAT=7.
// Two single-read copies of the ROM (sin, cos): an M20K read twice per cycle
// (true dual port) is limited to ~280 MHz on the -6 speed grade.
// ============================================================================
module csm_trig #(
  parameter ROM_FILE = "trig_q.hex"
) (
  input  logic               clk,
  input  logic [31:0]        angle,
  output logic signed [31:0] cs,
  output logic signed [31:0] sn
);
  // stage 0: input register; stage 1: index, quadrant, mirrored address
  logic [31:0] ar;
  logic [15:0] idx_s, idx_c;
  logic [15:0] ari;                         // route/retiming register: no logic, no reset
  always_ff @(posedge clk) ar  <= angle + 32'h0000_8000;
  always_ff @(posedge clk) ari <= ar[31:16];
  assign idx_s = ari;
  assign idx_c = ari + 16'h4000;

  function automatic logic [14:0] qaddr(input logic [15:0] i);
    return i[14] ? (15'd16384 - {1'b0, i[13:0]}) : {1'b0, i[13:0]};
  endfunction

  logic [14:0] as1, ac1;
  logic        ns1, nc1;
  always_ff @(posedge clk) begin
    as1 <= qaddr(idx_s);
    ac1 <= qaddr(idx_c);
    ns1 <= idx_s[15];
    nc1 <= idx_c[15];
  end

  // stages 2-3: dual-port ROM read (address register + output register)
  (* ramstyle = "M20K" *) logic [31:0] rom_s [0:16383];   // 31 bits used; hex words are 32-bit
  (* ramstyle = "M20K" *) logic [31:0] rom_c [0:16383];
  initial $readmemh(ROM_FILE, rom_s);
  initial $readmemh(ROM_FILE, rom_c);
  // address register in front of each 32-M20K ROM cascade (fan-out)
  logic [14:0] as1r, ac1r;
  logic        ns1r, nc1r;
  always_ff @(posedge clk) begin
    as1r <= as1; ac1r <= ac1; ns1r <= ns1; nc1r <= nc1;
  end
  logic [30:0] rs2, rc2, rs3, rc3;
  logic        ts2, tc2, ts3, tc3, ns2, nc2, ns3, nc3;
  always_ff @(posedge clk) begin
    rs2 <= rom_s[as1r[13:0]][30:0];
    rc2 <= rom_c[ac1r[13:0]][30:0];
    ts2 <= as1r[14];
    tc2 <= ac1r[14];
    ns2 <= ns1r;
    nc2 <= nc1r;
    rs3 <= rs2; rc3 <= rc2; ts3 <= ts2; tc3 <= tc2; ns3 <= ns2; nc3 <= nc2;
  end

  // stage 4: quarter point and sign
  logic signed [31:0] ms, mc;
  assign ms = ts3 ? 32'sd1073741824 : $signed({1'b0, rs3});
  assign mc = tc3 ? 32'sd1073741824 : $signed({1'b0, rc3});
  always_ff @(posedge clk) begin
    sn <= ns3 ? -ms : ms;
    cs <= nc3 ? -mc : mc;
  end
endmodule
