# Proven architecture (first implementation, run 29)

Start here and improve it. Every item was verified bit-exact against the C model.
Change an item only with a reason, written in `caveats.md` section D.

## Contents
1. Top level and interfaces
2. Register map
3. Match controller and validator
4. Module list with C counterparts
5. Fixed latencies
6. Block details and the tricks that make them exact and fast
7. Memory budget
8. Row-crossing semantics (an architect decision)

## 1. Top level and interfaces

`csm_top`: one clock `clk`, synchronous `rst`, registered twice inside the IP
(`rst_q` → `rst_i`), and copied locally in large blocks. Parameters: `LANES`
(default 16; 1–16 tested), `TAG_W` (default 32; 2 for wrap tests), `TRIG_ROM`
(hex file).

| Interface | Signals | Contract |
|---|---|---|
| Registers (Avalon-MM slave) | `avs_address[13:0]` (word), `avs_write`, `avs_writedata[31:0]`, `avs_read`, `avs_readdata[31:0]`, `avs_readdatavalid` | read latency 3 clocks; no wait states |
| Scan stream | `s_valid`, `s_ready`, `s_sop`, `s_slot[4:0]`, `s_pose_x/y/th[31:0]`, `s_range[15:0]` | first beat has `s_sop` and carries slot and pose; exactly `n_beams` (register set 0) beats; stalled during a match and the reset sweep |
| Interrupt | `irq` | = STATUS.done |

**Atomic commands, as in the C model.**
- A START written while a scan is streaming, or during the reset sweep, is held
  (STATUS.busy = 1) until it can run. Meanwhile no new scan may begin.
- Configuration writes from the clock after START until the end of the match are
  ignored and set the sticky STATUS.WR_BUSY.
- Counters reset at every START.

## 2. Register map (word addresses)

| Address | Register |
|---|---|
| 0x000 / 0x001 | ID ("CSM1" = 0x43534D31) / VERSION |
| 0x002 | CTRL (write): bit 0 START, bit 1 SET_POSE, bit 2 clear sticky flags |
| 0x003 | STATUS: busy, done, error, init_busy, WR_BUSY, STORE_ERR, [15:8] error code |
| 0x004 | CMD: [0] register set, [5:1] new slot, [6] penalize, [7] refine, [13:8] n_refs |
| 0x005 / 0x006 | scan filter range_min / range_max |
| 0x007 | CAPS: lanes, tag bits, max axis |
| 0x008–0x00B | SET_POSE slot, x, y, th |
| 0x010–0x02F | reference slot list (8-bit entries; ≥ 31 gives E_SLOT) |
| 0x040–0x056 | results: pose x, y, th; best, best_coarse, full (64 b each); pos norm, xx, xy, yy; ang norm, tt; flags (has_fine, n_expand_used); ties |
| 0x060–0x06F | performance counters: cycles (64 b), build cycles, search cycles, points in, kept, pending max, cells set, rows RMW, rows cleared, offsets, groups, lanes used, wide reads (64 b), angular reads |
| 0x100 + 0x40·set | match register set (`s2dip_match_regs`): n_beams 0x00, beam0 0x01, beam_inc 0x02 (64 b), r2c 0x04 (64), p2c 0x06 (64), c2p 0x08 (64), roi 0x0A, kernel_half 0x0B, cell_max 0x0C, same_side 0x0D, ss_min_d2 0x0E (64), coarse pass 0x10 (n_xy, xy_start 64 b, xy_step, n_ang, ang_start, ang_step), fine pass 0x18, n_expand 0x20, exp_n_ang 0x21+k, exp_start 0x25+k, zero_score 0x2A (64), dist_coef 0x2C (64), dist_min 0x2E, ang_coef 0x30 (64), ang_min 0x32, cov_band 0x34 (64) |
| 0x1000 + 0x800·set + k | blur kernel byte k, C layout `kernel[(i+h) + (2h+1)(j+h)]` |

Keep one C header (`tools/csm_regmap.h`) and the RTL package (`RA_*`, `MO_*`) in
step. The vector generator uses the header.

## 3. Match controller and validator

States: M_IDLE, M_CHECK, M_GEOM, M_INV, M_BEGIN, M_KCOPY, M_BREF, M_BPOSE, M_BPG,
M_BWAIT (once per reference), M_LOCAL, M_LWAIT, M_COARSE, M_CWAIT, M_MPOS, M_EXP,
M_FINE, M_FWAIT, M_ANG, M_AWAIT, M_RES, M_DONE, M_ERR.

**Geometry (GEOM, INV), as C `grid_begin`:**
- border = h + 1;
- width = roi + 2·border (≤ 1693);
- wstep = 8·⌈width/8⌉ (≤ 1696);
- half = (roi − 1)/2;
- size = wstep·width;
- inv = ⌊2³²/wstep⌋ + 1, from a sequential divider.

**Validator (two pipeline stages).** Accepted ranges; anything else ends the
match with STATUS.error and the code:

| Register | Accepted | Error code |
|---|---|---|
| n_beams | 1 … 2048 | E_NBEAMS |
| kernel_half | 0 … 20 | E_GEOM |
| roi_side | ≥ 1, width ≤ 1693, wstep ≥ 32 | E_GEOM |
| cell_max, kernel bytes | ≤ 127 | E_KERNEL |
| n_xy (coarse; fine if refine) | 1 … 81 | E_PASS |
| xy_step | 1 or 2 | E_PASS |
| abs(xy_start_q16) | < 2²⁴ | E_PASS |
| n_ang, exp_n_ang[k < n_expand] | 1 … 81 | E_PASS |
| n_expand | 0 … 4 | E_PASS |
| r2c, p2c, c2p | < 2³² | E_COEF |
| dist_coef, ang_coef | 0 … 2³² − 1 | E_COEF |
| dist_min, ang_min | 0 … 32768 | E_COEF |
| cov_band | 0 … 2⁴⁰ − 1 | E_COEF |
| new slot, references | < 31; at most 32 references | E_SLOT |
| a candidate outside the grid during a pass | — | E_CAND |

Inside these ranges, every datapath width can be proven exact. Write each proof
in the module header.

## 4. Module list

| RTL file | Module(s) | C counterpart |
|---|---|---|
| csm_pkg.sv | package: generics, register map, types (`mregs_t`, `pass_t`, `geom_t`, `pose_t`), latencies, DPI imports under `ifdef CSM_TRACE` | s2dip.h |
| csm_lib.sv | csm_ram_sdp (forced ramstyle), csm_delay, csm_mul (≥ 3 stages), csm_fifo (FWFT), csm_udiv, csm_div_round, csm_div5 | rsr, div_round |
| csm_top.sv | wiring, shared-port multiplexing, counters | struct s2dip |
| csm_regs.sv | Avalon bank, 2 register sets, kernel port, readback | s2dip_regs |
| csm_match_ctrl.sv | FSM, validator, geometry, result registers | s2dip_cmd_match |
| csm_scan_in.sv | stream, range filter, store 31 × 2048 × 16 + 31 poses, reset sweep | scan_filter_run, store |
| csm_trig.sv | quarter-wave ROM, mirror and sign | trig_lookup |
| csm_point_gen.sv | csm_polar, csm_point_gen | range_cells, point_gen_run |
| csm_side_filter.sv | turn test, ring buffer | side_filter_run |
| csm_grid_writer.sv | kernel copy, smear skip, row clear, RMW beats | grid_writer_run |
| csm_grid_mem.sv | banks, RMW pipeline, hazards, tags, scorer port | grid_mem, grid_read |
| csm_offset_gen.sv | LOCAL RAM, table pipeline, exact row division | offset_gen_local, offset_gen_table |
| csm_scorer.sv | 17-stage scorer, lanes, accumulators | scorer_run |
| csm_search.sv | csm_pen, csm_search (pass FSM, groups, reducer, ANG), csm_mom_pos | penalty, pass_run, reducer_*, moments_* |

## 5. Fixed latencies (in `csm_pkg`)

| Unit or path | Latency |
|---|---|
| small RAM read (`RAM_LAT`) | 2 |
| scan store read (`STORE_LAT`) | 3 (address register for the 62-M20K fan-out) |
| `csm_trig` (`TRIG_LAT`) | 7 (input register, route register, index/quadrant, address register, 2 × ROM, sign) |
| `csm_div5` (`DIV5_LAT`) | 4 (3-stage DSP + remainder) |
| grid window and tag check (`GRID_LAT`, `TAGW_LAT`) | 7 (2 address registers + 4 RAM + rotate) |
| `csm_polar` | 9 |
| `csm_pen` | 13 (squares 4, 33 × 54 product 6, subtract, clamp) |
| scorer | 17 stages (offset read 2, address 2, ÷5 4, grid read 7, two-stage lane mux 2) |
| grid_mem RMW | input register, 2-entry queue, AREG 2, read 4, window, merge, WREG 3; hazard window 7 beats |

Carry side information along pipelines with `csm_delay` lines sized from these
constants. When a latency changes, check every delay line in that module.

## 6. Block details

- **csm_scan_in.** Filter: `c == 0xFFFF || c < min || c > max` → 0xFFFF. After
  reset, the store is swept to 0xFFFF (63,488 clocks) while STATUS.init_busy is 1.
  Register the input beat, pre-decode `s_sop`, give each slot its own pose
  register, and register the store address and data.
- **csm_trig.** idx = (a + 2¹⁵) ≫ 16.
  - Two single-read ROM copies (sin path, cos path), each 16,384 × 31 bits.
  - The 16,385th entry (2³⁰) is a constant in logic.
  - Quadrant mirror: odd quadrant → 16384 − idx[13:0]; sign from idx[15];
    cos(idx) = sin(idx + 0x4000).
- **csm_point_gen.**
  - Beam angle accumulated: acc += beam_inc (mod 2⁶⁴), angle = beam0 + acc ≫ 32,
    which is bit-identical to i·beam_inc ≫ 32.
  - rc = rsr(code·r2c, 16); x = ox + rsr(rc·cos, 30); ox = rsr((ref.x − new.x)·p2c, 16).
  - One beam per clock; beams with no return are skipped.
  - Issues only when the 16-entry FIFO has room for everything in flight
    (registered credit, margin 3).
- **csm_side_filter.**
  - d² = (fx − px)² + (fy − py)², exact: if abs(dx) or abs(dy) does not fit 33 bits
    signed, it is a turn.
  - Cross product on the full 52-bit coordinates (105 bits).
  - 2048-entry ring with pointers rd, commit, pstart, wr. A turn moves commit up
    to p (release) or rewrites p at pstart (drop); pending points are dropped at
    the end of the scan.
  - Entries are {beam, gx, gy, ok}, 34 bits. gx = (int32)rsr(x, 16) + half,
    including the C cast.
  - About 8 clocks per point.
- **csm_grid_writer.**
  - Kernel copy at match start: the host layout is copied into 41 column RAMs
    (up to 1,681 clocks), so a whole kernel row is read per clock.
  - Per point: wait for the previous point's beats, read the hit cell (smear
    skip if it equals cell_max), then 2h+1 rows.
  - Per row: if its tag is old, clear the row with masked ZERO beats (up to 43
    for a 1696-cell row, keeping the neighbour rows' cells), then RMW MAX beats.
    A 41-cell row at any alignment covers at most 9 words, so 1–2 beats.
  - The hit cell is forced to max(kernel[h][h], cell_max).
- **csm_grid_mem.**
  - Bank b holds window word j = (b − w0) mod 8 at address (w0 ≫ 3) + (b < w0 mod 8).
  - Beat ops: MAX (with mask and force), ZERO (mask), READ.
  - A beat waits only if it overlaps one of the 7 in-flight beats. The overlap
    check is computed one clock ahead, without subtraction.
  - A simulation-only shadow of every write supports the GRID hash.
- **csm_offset_gen.**
  - LOCAL RAM 2048 × 69 bits {lok, lx 34, ly 34}.
  - TABLE: ox = rsr(cs·lx − sn·ly, 46), off = ox + oy·wstep.
  - reach = −(size + 30) < off < size, which keeps off within 24 bits exactly.
  - q' = (off·inv) ≫ 32 is q or q ± 1; one correction step gives oq and orr.
  - One beam per clock.
- **csm_scorer.**
  - idx0 = base0 + off; row0 = gy + oq; col0 = gx0 + orr (≥ wstep → −wstep, row0 + 1).
  - w0 = ⌊max(idx0, 0)/5⌋; s0 = idx0 − 5·w0.
  - Lane k: cell = window[s0 + k·step] if lok, the cell is in [0, size), and the
    tag of its row (row0 or row0 + 1) is current.
  - Lane cells span ≤ 31 cells; with s0 ≤ 4 they always fit the 40-cell window.
  - 18-bit sums; a group is issued only if its result fits the output FIFO.
- **csm_search.**
  - For each heading: an offset table, then rows × groups of ≤ LANES positions.
  - Bounds check: gx0 ≥ 0, gx0 + (n−1)·step < width, 0 ≤ gy < width.
  - Lane score: sum ≪ 8; if penalizing and sum ≠ 0, score·pd·pa ≫ 30, with
    p = max(min, 32768 − (coef·d²) ≫ 48).
  - Reducer: best, exact-tie sums of x, y and rel; table of best score per
    position (6,561 × 26 bits), 3–4 clocks per lane.
  - End of pass: div_round by the tie count (sequential divider).
  - ANG mode: one lane at the best cell for each fine heading.
- **csm_mom_pos.** Over the position table, positions with score ≥ best −
  cov_band add v ≫ 8, ex²v, ex·ey·v and ey²v, with ex in 1/16 cell, to 64-bit
  sums. One position per clock.
- **Result.** pose.x = new.x + rsr(mx·c2p, 32); full = n_beams·cell_max ≪ 8.

## 7. Memory budget (run 29: 1,277 RAM blocks)

| Memory | Size | Blocks |
|---|---|---|
| grid banks | 8 × 71,786 × 40 b | 1,128 M20K |
| scan store | 63,488 × 16 b | 62 M20K |
| trig ROM | 2 × 16,384 × 31 b | 2 × 32 M20K |
| tag RAM | 2 × 2048 × TAG_W | small |
| offset table | 2048 × 50 b | 3 M20K |
| local scan RAM | 2048 × 69 b | small |
| position table | 6,561 × 26 b | small |
| side-filter ring | 2048 × 34 b | small |
| kernel | 2 × 2048 × 8 b + 41 MLAB columns | small |

The grid sets the memory budget. 25 m at 1 cm would need about 10,144 M20K and a
different memory architecture (envelope).

## 8. Row-crossing semantics (an architect decision; keep it)

In the C model's flattened addressing, a lane group of up to 31 cells may run past
the end of a grid row into the next row. Each lane then uses the tag of its own
row, and only cells outside [0, size) are dropped. The RTL reproduces this with two
tag reads per clock (two tag RAM copies) and the validator rule wstep ≥ 32.
Keep it unless the architect changes the C model first.
