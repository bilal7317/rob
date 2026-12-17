// ============================================================================
// csm_pkg.sv - CSM IP: generics, register map, register types, trace hooks.
//
// Reference: slam2d_cmodel/ip/s2dip.h (s2dip_params, s2dip_match_regs) and
// CSM_Agilex5E_Operating_Envelope.md. Every value below is the C model's
// generic for the "proposed formats" profile on Agilex 5E 065B.
// ============================================================================
package csm_pkg;

  // --------------------------------------------------------------------------
  // Generics (s2dip_params). Fixed at synthesis.
  // --------------------------------------------------------------------------
  localparam int MAX_BEAMS   = 2048;   // beams per scan (beam index 11 b, count 12 b)
  localparam int N_SLOTS     = 31;     // scan store slots (slot id 5 b)
  localparam int MAX_SIDE    = 1693;   // matching grid cells per side, with border
  localparam int MAX_WSTEP   = 1696;   // row stride = 8*ceil(MAX_SIDE/8)
  localparam int MAX_AXIS    = 81;     // positions per axis in one pass
  localparam int MAX_ANG     = 81;     // angles per pass (envelope maximum)
  localparam int MAX_EXPAND  = 4;      // expansion register slots (model generic)
  localparam int MAX_REFS    = 32;     // reference list length
  localparam int MAX_KH      = 20;     // kernel half size -> 41 x 41 kernel
  localparam int KS_MAX      = 2*MAX_KH+1;
  localparam int RANGE_BITS  = 16;     // range code, 0xFFFF = no return
  localparam int CELL_BITS   = 7;      // grid cell, values 0..127 (0..100 used)
  localparam int TRIG_BITS   = 16;     // 2^16 sin/cos entries per turn
  localparam int SCORE_FRAC  = 8;      // score fraction bits
  localparam int SMEAR_SKIP  = 1;      // no blur when the hit cell is already at the top
  localparam int MOM_SCORE_SHIFT = 8;
  localparam int MOM_POS_FRAC    = 4;
  localparam int MOM_ANG_SHIFT   = 12;
  localparam int CF = 16;              // S2DIP_CF  : cell fraction bits
  localparam int TQ = 30;              // S2DIP_TQ  : sin/cos fraction bits
  localparam int PQ = 15;              // S2DIP_PQ  : penalty fraction bits

  localparam logic [15:0] RANGE_NONE = 16'hFFFF;
  localparam int CELLS_PER_WORD = 5;   // 5 x 7-bit cells in a 40-bit word
  localparam int N_BANKS        = 8;   // 8 interleaved banks, 40 bits each
  localparam int WIN_CELLS      = 40;  // one physical access = 8 words = 40 cells
  localparam int GRID_CELLS_MAX = MAX_SIDE*MAX_WSTEP;              // 2,871,328
  localparam int GRID_WORDS     = (GRID_CELLS_MAX + 4) / 5;        // 574,266
  localparam int BANK_DEPTH     = (GRID_WORDS + 7) / 8 + 2;        // 71,786 (141 M20K)
  localparam int STORE_DEPTH    = N_SLOTS * MAX_BEAMS;             // 63,488

  // Fixed latencies of shared resources (cycles from request to data)
  localparam int RAM_LAT   = 2;  // small RAMs: registered address + output register
  localparam int STORE_LAT = 3;  // scan store read port (+ address register: 62-M20K fan-out)
  localparam int TRIG_LAT  = 7;  // csm_trig (input reg, route reg, address, address reg, 2 x ROM, sign)
  localparam int DIV5_LAT  = 4;  // csm_div5 (3-stage DSP + remainder)
  localparam int GRID_LAT  = 7;  // csm_grid_mem window: 2 address regs + 4 RAM + rotate
  localparam int TAGW_LAT  = 7;  // csm_grid_mem tag check (aligned with the window)

  // --------------------------------------------------------------------------
  // Register map (word addresses). Copy of tools/csm_regmap.h.
  // --------------------------------------------------------------------------
  localparam logic [31:0] ID_VALUE      = 32'h43534D31;
  localparam logic [31:0] VERSION_VALUE = 32'h00010000;
  localparam int RA_ID = 'h0000, RA_VERSION = 'h0001, RA_CTRL = 'h0002, RA_STATUS = 'h0003,
                 RA_CMD = 'h0004, RA_FMIN = 'h0005, RA_FMAX = 'h0006, RA_CAPS = 'h0007,
                 RA_SP_SLOT = 'h0008, RA_SP_X = 'h0009, RA_SP_Y = 'h000A, RA_SP_TH = 'h000B,
                 RA_REF0 = 'h0010, RA_RES = 'h0040, RA_PC = 'h0060,
                 RA_SET0 = 'h0100, RA_KERN = 'h1000;
  // match set offsets
  localparam int MO_N_BEAMS = 'h00, MO_BEAM0 = 'h01, MO_BEAM_INC = 'h02, MO_R2C = 'h04,
                 MO_P2C = 'h06, MO_C2P = 'h08, MO_ROI = 'h0A, MO_KH = 'h0B, MO_CELL_MAX = 'h0C,
                 MO_SAME_SIDE = 'h0D, MO_SSMIN = 'h0E, MO_COARSE = 'h10, MO_FINE = 'h18,
                 MO_N_EXPAND = 'h20, MO_EXP_N_ANG = 'h21, MO_EXP_START = 'h25,
                 MO_ZERO = 'h2A, MO_DCOEF = 'h2C, MO_DMIN = 'h2E, MO_ACOEF = 'h30,
                 MO_AMIN = 'h32, MO_COVB = 'h34;

  // error codes (STATUS[15:8])
  localparam logic [7:0] E_NONE = 8'd0, E_SLOT = 8'd1, E_NBEAMS = 8'd2, E_GEOM = 8'd3,
                         E_KERNEL = 8'd4, E_PASS = 8'd5, E_COEF = 8'd6, E_CAND = 8'd7;

  // --------------------------------------------------------------------------
  // Register types: raw values, C widths (s2dip_pass, s2dip_match_regs)
  // --------------------------------------------------------------------------
  typedef struct packed {
    logic [31:0] n_xy;        // int32
    logic [63:0] xy_start;    // int64, Q16 cells
    logic [31:0] xy_step;     // int32, whole cells
    logic [31:0] n_ang;       // int32
    logic [31:0] ang_start;   // binary angle
    logic [31:0] ang_step;    // binary angle
  } pass_t;

  typedef struct packed {
    logic [31:0] n_beams;     // int32
    logic [31:0] beam0;       // binary angle
    logic [63:0] beam_inc;    // uint64 Q32 binary angle
    logic [63:0] r2c;         // uint64 range_to_cell_q32
    logic [63:0] p2c;         // uint64 pose_to_cell_q32
    logic [63:0] c2p;         // uint64 cell_to_pose_q16
    logic [31:0] roi_side;    // int32
    logic [31:0] kernel_half; // int32
    logic [7:0]  cell_max;    // uint8
    logic [31:0] same_side;   // int (non-zero = on)
    logic [63:0] ss_min_d2;   // int64, Q32 cells^2
    pass_t       coarse;
    pass_t       fine;
    logic [31:0] n_expand;    // int32
    logic [MAX_EXPAND-1:0][31:0] exp_n_ang;
    logic [MAX_EXPAND-1:0][31:0] exp_start;
    logic [63:0] zero_score;  // int64
    logic [63:0] dist_coef;   // int64 Q48
    logic [31:0] dist_min;    // int32 Q15
    logic [63:0] ang_coef;    // int64 Q48
    logic [31:0] ang_min;     // int32 Q15
    logic [63:0] cov_band;    // int64
  } mregs_t;

  // Grid geometry of the current match (grid_geom in the C model)
  typedef struct packed {
    logic [10:0] roi;     // roi_side
    logic [4:0]  kh;      // kernel_half
    logic [5:0]  ks;      // 2*kh+1
    logic [10:0] border;  // kh+1
    logic [10:0] width;   // roi + 2*border       <= 1693
    logic [10:0] wstep;   // (width+7)&~7         <= 1696
    logic [10:0] half;    // (roi-1)/2
    logic [21:0] size;    // wstep*width          <= 2,871,328
    logic [27:0] inv;     // floor(2^32/wstep)+1  (exact row division, see csm_offset_gen)
  } geom_t;

  // Pose as stored (s2dip_pose)
  typedef struct packed {
    logic [31:0] x;
    logic [31:0] y;
    logic [31:0] th;
  } pose_t;

  // FNV-1a 64 used by the C model's test vectors (trace_hash). NB: the C model
  // seeds with 1469598103934665603 (not the standard 14695981039346656037).
  localparam logic [63:0] FNV_OFF   = 64'd1469598103934665603;
  localparam logic [63:0] FNV_PRIME = 64'h00000100000001b3;

`ifdef CSM_TRACE
  // --------------------------------------------------------------------------
  // Simulation-only trace hooks (Verilator DPI). Never synthesized.
  // The testbench compares each event against the C model's test vectors.
  // --------------------------------------------------------------------------
  import "DPI-C" function void csm_dpi_state(input int st);   // match-controller state change (profiling)
  import "DPI-C" function void csm_dpi_pt(input int slot, input int beam, input longint x, input longint y);
  import "DPI-C" function void csm_dpi_points_end(input int slot, input int n);
  import "DPI-C" function void csm_dpi_kept_end(input int n);
  import "DPI-C" function void csm_dpi_kept(input int beam);
  import "DPI-C" function void csm_dpi_grid(input longint hash);
  import "DPI-C" function void csm_dpi_offsets(input int th, input longint hash);
  import "DPI-C" function void csm_dpi_score(input int a, input int yi, input int xi0, input int n,
                                             input int k, input longint score);
  import "DPI-C" function void csm_dpi_pass(input int n_ang, input longint best, input longint mx,
                                            input longint my, input int mth, input int ties);
  import "DPI-C" function void csm_dpi_mom_pos(input longint norm, input longint xx, input longint xy,
                                               input longint yy);
  import "DPI-C" function void csm_dpi_mom_ang(input longint norm, input longint tt);
  import "DPI-C" function void csm_dpi_result(input int x, input int y, input int th, input longint best,
                                              input longint best_coarse);

  function automatic logic [63:0] fnv_bytes(input logic [63:0] h, input logic [63:0] v, input int n);
    logic [63:0] r;
    r = h;
    for (int i = 0; i < n; i++) begin
      r = r ^ {56'd0, v[8*i +: 8]};
      r = r * FNV_PRIME;
    end
    return r;
  endfunction
`endif

endpackage
