# CSM IP RTL: progress

Target: Agilex 5E 065B (`A5ED065BB32AE6S`), 300 MHz. Reference: C IP model `slam2d_cmodel/slam2d_cmodel/ip` (bit-exact) and `CSM_Agilex5E_Operating_Envelope.md` rev 0.2.

## Status summary (2026-12-09)

| Area | Status |
|---|---|
| RTL, all blocks of the envelope scope | done: 14 files, `rtl/` |
| Bit-exact simulation against the C model | **passing**: every vector suite, every RTL variant (see below) |
| Verilator lint | no errors (unused-signal / width-style warnings only) |
| Quartus synthesis + fit | **passes, within the resource budget** (see table) |
| Timing at 300 MHz | **not closed yet**: best 295.2 MHz (run 27, seed 1); 290 MHz closure point frozen in `../csm_rtl_290mhz/`; limited by control-path loops of the FSMs, being removed (runs below) |
| Documentation | `guide.md`, `run.md`, `caveats.md`, this file, `csm_architecture.html` (interactive) |

## Performance (2026-12-10, run-29 RTL at 299.04 MHz)

See `performance.md` / `performance.html` (`scripts/perf.sh`). Normal match (8 m drive, mean of 105): 8.21 ms on the FPGA vs 20.3 ms C IP model / 17.2 ms golden C on one laptop core (-O3): 2.5× / 2.1×. Loop match (mean of 5): 50.5 ms vs 156 / 131 ms: 3.1× / 2.6×. All envelope latency targets met (20 ms / 150 ms). 122 matches, all bit-exact.

## Documentation

- `csm_architecture.html` (2026-12-10): interactive architecture page, built by `tools/arch_page/build.py`. Block map, follow-the-data walk, phase player, per-unit worked math and a clock-level scorer/grid-memory view, all on drive match 1. Its JavaScript model is bit-identical to the C model on that match (1,223 PT, 1,205 KEPT, 1,125 GROUP, PASS, MOMENTS, RESULT; checked in node and in the browser). RTL counters of that match: 1,912,191 clocks (build 206,659, search 1,705,489).

## Blocks

| Block (envelope diagram) | RTL | C model | Status |
|---|---|---|---|
| Host control / register bank (2 contexts, status, results, counters) | `csm_regs.sv` | `s2dip_regs` | done, tested |
| Match controller BUILD → LOCAL → SEARCH → EXPAND/FINE → RESULT | `csm_match_ctrl.sv` | `s2dip_cmd_match` | done, tested |
| Profile validator (error codes) | `csm_match_ctrl.sv` | FATALs | done, `errors.vec` |
| Scan input, filter, store 31 × 2048 × 16 + poses | `csm_scan_in.sv` | `scan_filter_run`, store | done, tested |
| Trig ROM (quarter wave, 16385 × 31) | `csm_trig.sv` | `trig_lookup` | done, all 65,536 angles checked |
| Point generator (polar → Q16) | `csm_point_gen.sv` | `point_gen_run` | done, tested |
| Side filter (2048-point lossless buffer) | `csm_side_filter.sv` | `side_filter_run` | done, tested |
| Grid writer (kernel 1–41, smear skip, RMW) | `csm_grid_writer.sv` | `grid_writer_run` | done, tested |
| Grid SRAM 8 banks × 40 b, epoch / row tags | `csm_grid_mem.sv` | `grid_mem` | done, tested (incl. epoch wrap) |
| Offset generator (local XY, one table per angle) | `csm_offset_gen.sv` | `offset_gen_*` | done, tested |
| Candidate generator, penalty, reducer, angular moments | `csm_search.sv` | `pass_run`, `penalty`, `reducer_*`, `moments_ang` | done, tested |
| Scorer AGU + 16-lane scorer | `csm_scorer.sv` | `scorer_run` | done, tested; LANES 1..16 |
| Position moments | `csm_search.sv` (`csm_mom_pos`) | `moments_pos` | done, tested |
| Keyframe test, pose guess | (host) | `kf_unit`, `pose_guess` | out of scope (envelope) |

## Verification results

All tests compare every block result (points, kept points, grid hash, offset tables, every candidate score, passes, moments, result registers and counters) with the C model.

| Suite | Tests | Result |
|---|---|---|
| random, 5 seeds × 50 (all register paths, tiny/odd grids, far poses, expansions) | 250 | pass |
| random 2048-beam | 8 | pass |
| smoke (random 30, validator 17 + recovery, drive 2 normal + 1 loop) | 51 | pass |
| drive 8 m / 1 cm (1693 × 1696 grid, 41 × 41 kernel, 1440 beams): 5 normal + 2 loop | 7 | pass |
| envelope profiles 10, 12, 16, 20, 25 m (one normal + one loop each; loop 25 m / 5 cm) | 10 | pass |
| `LANES=7` (lane-dependent counters regenerated) and 16-lane vectors on `LANES=7` | 63 | pass |
| `LANES=1` | 48 | pass |
| `TAG_W=2` (epoch wraps every 3 matches) | 80 | pass |
| random initial state (`--rand-reset`) | 48 | pass |

### Measured cycles (RTL simulation, 300 MHz)

| Match | Cycles | Time | Envelope target |
|---|---:|---:|---:|
| Normal (seq) match, 8 m / 1 cm, 1440 beams, 26 × 26 × 21 + fine | 1.88–1.97 M | 6.3–6.6 ms | 20 ms |
| Loop coarse match, 81 × 81 × 21, 10 references | 14.9 M | 49.8 ms | 150 ms |

These figures exclude host transfer. They agree with the estimate in IP_RTL.md §4 (6 ms / 50 ms).

## Bugs found and fixed during bring-up

1. Trace hash seeded with the standard FNV basis; the C model uses `1469598103934665603` (caveats A.1).
2. Side filter: a released entry could be read in the same cycle it was written (old data). The buffer write was moved to the decision cycle.
3. Search: a 4-bit wait counter wrapped while a group waited for the scorer, so the handshake was missed and the group was sent twice.
4. Grid writer: the smear-skip test read `row·wstep` instead of `row·wstep + col`.
5. Testbench: groups compared by group index, which depends on the lane count. Lane variants now compare by candidate.
6. Synthesis: power-of-2-deep RAMs were not inferred and became registers (100% ALMs). The RAM template was rewritten (verified in a small project); the full flow is re-running.

## Synthesis, fit and timing (Quartus Prime Pro 26.1.1, A5ED065BB32AE6S, speed grade 6)

| Run | Change | ALMs | Registers | RAM blocks | DSP | Fmax (slow 0 °C) | Notes |
|---|---|---|---|---|---|---|---|
| 1 | first RTL | 221,580 (100 %) | 552,143 | – | 67 | – | 5 RAMs in registers (bug 6) |
| 2 | RAM template | 221,580 | 552,143 | – | 67 | – | still in registers: resource-aware inference |
| 3 | `ramstyle` forced | 22,657 | 23,251 | 1,252 | 67 | 141 MHz | fit OK; min-pulse-width fails on 2-stage DSPs and dual-read ROM |
| 4 | pipelining pass 1 | 23,663 | 29,167 | 1,277 | 67 | 199 MHz | all DSPs ≥ 3 stages, 2 trig ROM copies, grid address/write registers, command queue, register snapshot, 2-stage validator/readback/lane mux |
| 5 | reset + retiming settings | 23,426 | 39,865 | 1,277 | 67 | 217 MHz | internal reset pipeline, no SDC exception, synchronizer chain 1 (Hyper-Retiming unblocked) |
| 6 | pipelining pass 2 | 23,096 | 44,991 | 1,277 | 67 | 215 MHz | grid memory 2 address + 4 read + 2 write stages, deeper penalty / offset / side-filter DSPs, registered scan beats, snapshot strobe. TNS −5,905 → −1,142 ns; the worst path left was the writer hazard loop |
| 7 | pass 3 | 23,343 | 49,472 | 1,277 | 67 | 252 MHz | hazard check computed one cycle ahead (h0/h1), registered busy/sys_busy, readback stage, lane score register, store write register, pipelined `full`. Min pulse width passes |
| 8 | pass 4 (18 fixes from a multi-agent path analysis, each checked by a skeptic) | 24,328 | 59,859 | 1,277 | 67 | **282 MHz** | epoch-wrap flag, rounding registers, trig route register, earlier ÷5, deeper soft-adder multipliers, per-slot pose enables, register pop decision for the scorer queue, angular capture stage, kernel-row read register… TNS −232 ns; every path group now at the same slack (retimer-balanced) |
| 9 | pass 5 | 26,929 | 67,655 | 1,277 | 67 | 268 MHz | command fields latched while idle; small FIFOs in registers (no gain, reverted) |
| 10 | safe FSMs off | 22,263 | 55,919 | 1,277 | 67 | 283 MHz | `SAFE_STATE_MACHINE OFF` (safe-FSM logic blocked retiming); TNS −103 ns |
| 11 | handshakes registered | 22,518 | 59,842 | 1,277 | 67 | 278 MHz | unit busy/done inputs of the FSMs registered |
| 12 | scan-busy loop register | 24,325 | 64,318 | 1,277 | 67 | 279 MHz | START waits 3 cycles. Fast Forward: limited by *retiming dependency loops* (FSM counters with arithmetic compares) |
| 13 | loop flags | 23,005 | 59,581 | 1,277 | 67 | 280 MHz | loop-carried counter compares replaced by exact registered flags (scorer, point generator, kernel copy, search group/angle/clear, mom_pos, scan input); cycle counts identical. TNS −68 ns |
| 14 | reducer table RMW | 22,854 | 61,820 | 1,277 | 67 | 279 MHz | table update decision registered (RAM output → write enable) |
| 15 | credits | 22,935 | 63,800 | 1,277 | 67 | 283 MHz | point-FIFO issue credit and side-filter ring space registered (one slot of margin; values and order unchanged); reducer best/ties compare one state earlier. TNS −51 ns |
| 16 | overlap test | 22,635 | 54,357 | 1,277 | 67 | **285 MHz** | grid-memory overlap test without subtraction (window index + 1 precomputed); exhaustively checked |
| 17 | offset correction | 22,635 | 53,880 | 1,277 | 67 | 284 MHz | row-division correction split over two stages |
| 18 | geometry | 22,808 | 58,521 | 1,277 | 67 | **290.19 MHz** | grid geometry free-running from the snapshot. TNS −33 ns. **Frozen as `../csm_rtl_290mhz/`**; re-run there gives identical results and closes timing at a 290 MHz constraint (setup +0.002 ns, hold +0.001 ns) |
| 19 | grid-memory input register | 22,592 | 56,533 | 1,277 | 67 | 274.6 MHz | register stage in front of the command queue (placement swing; kept) |
| 20 | + free-running search group cells | 22,669 | 51,398 | 1,277 | 67 | 277.5 MHz | first run after the 290 MHz backup (seed 1) |
| 21 | + free-running bounds check | 22,649 | 57,567 | 1,277 | 67 | 283.6 MHz | `gxl_s` / `cand_bad` registers |
| 22 | + free-running centre address | 22,697 | 56,689 | 1,277 | 67 | 286.5 MHz | grid writer `a_c` |
| 23 | + deeper off·inv multiplier | 22,729 | 58,641 | 1,277 | 67 | 289.2 MHz | offset generator QL 4 → 5. TNS −26 ns |
| 24 | + accumulated lane positions | 22,604 | 60,191 | 1,277 | 67 | 284.2 MHz | reducer lane `ex`/`x` by addition instead of multiplication (cycle-exact) |
| 25 | + free-running ox/oy | 22,668 / 22,631 | | 1,277 | 67 | 274.7 / 287.0 MHz | seeds 1 / 2: placement alone moves Fmax by ~12 MHz |
| 26 | + 3 write-register stages, 2-stage validator | 22,744 / 22,837 | | 1,277 | 67 | **293.9** / 282.0 MHz | seeds 1 / 2; seed 1: slack −0.069 ns, TNS −4.5 ns |
| 27 | + registered STATUS, local reset in the register bank | 22,767 / 22,790 | | 1,277 | 67 | **295.2** / 280.8 MHz | seeds 1 / 2; seed 1: slack −0.055 ns, TNS −2.3 ns, chain = search reducer tie sums (56-bit add + load mux); seed 2: chain = match-ctrl state → result-register enable → readback mux. Regression PASS except `sim_lanes7`, whose build ran out of memory next to Quartus (rerun in run 28) |
| 28 | + tie sums precomputed in R_W1, free-running copy of the result words for readback | 23,022 | | 1,277 | 67 | 278.6 MHz | full regression PASS (all suites incl. lanes7; smoke 19,817,966 cycles); seed 1: slack −0.257 ns, TNS −49.2 ns, chain = match-ctrl state → cycle-counter enable → counter readback. The "seed 2" run was in fact seed 1 again (`--reuse` did not apply the seed; fixed in `csm_flow.tcl`) |
| 29 | + registered cycle-counter enables (total stops at DONE, starts at 1: same counts), free-running copy of the counter words for readback | 22,878 / 23,018 | | 1,277 | 67 | 285.9 / **299.0** MHz | full regression PASS. Seed 2: slack −0.011 ns, TNS −0.043 ns (11 ps short of 300 MHz). **Timing loop paused here (2026-12-10)**; run-29 RTL is the IP of the performance study |

Budget (envelope): ≤ 111,200 ALM, ≤ 1,369 M20K, ≤ 169 DSP blocks, 300 MHz post-fit. Resources are within budget from run 3 onward. 300 MHz is not reached yet.

## Next steps

1. Finish synthesis, fit and timing; fill in the table above; pipeline the paths that fail (candidates listed in caveats F.22).
2. Run `scripts/regress.sh full` after every RTL change; add a nightly `drive_all` (110 matches).
3. Architect decisions in `caveats.md` (row-crossing semantics, FNV basis, interfaces).
4. Recorded datasets (indoor/industrial) as vectors; Reset Release IP and the HSB link at system level.
