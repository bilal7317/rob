# Caveats, deviations and decisions

Problems met while turning the C model and the envelope into RTL, what was decided, and what still needs a decision. Items marked **[architect]** need confirmation from the IP architect.

## A. Specification issues found

1. **C model test-vector hash is not standard FNV-1a.** `trace_hash` in `ip/s2dip_top.c` seeds with `1469598103934665603`, which is missing one digit of the standard `14695981039346656037`. The hashes still work as checksums. The RTL trace code uses the model's value (`csm_pkg::FNV_OFF`) so that GRID and OFFSETS hashes compare. A testbench written from the IP_RTL.md text ("64-bit FNV-1a") would fail. **[architect]** Fix the C model or the document; the RTL hardware is not affected.
2. **Rows crossed by flattened accesses** (envelope: "freeze exact boundary semantics with architect before RTL; do not silently change results"). The RTL reproduces the C semantics exactly. A lane group (up to 31 cells) may run past the end of a grid row into the next row. Each lane uses the tag of its own row (`row0` or `row0+1`), and only cells outside `[0, size)` are dropped. This needs two tag reads per cycle (two tag RAM copies) and a validator rule `wstep >= 32`. **[architect]** Confirm that these semantics are wanted, or define new ones (for example "lanes past the row end score 0"). A change must be made in the C model first.
3. **Offset table width.** The envelope says "22-bit signed flattened offset + valid is sufficient for listed profiles subject to exact rounding/bounds proof; 24-bit signed is a conservative proposed implementation". The RTL uses 24-bit signed plus two flags (`lok`, `reach`) with an exact proof. If `off <= -(size+30)` or `off >= size`, no lane of any group can reach the grid, so the entry is marked unreachable and the sums are unchanged. Inside that range `|off| < 2^22 + 30`, so 24 bits are exact for **any** register values, not only the listed profiles. Each entry also stores `oq = floor(off/wstep)` (13 b) and `orr` (11 b), so the scorer finds lane rows without a divider. The table is therefore 2048 × 50 bits (3 M20K) instead of 2048 × 25.
4. **C model FATAL conditions** (bad slot, more beams than `max_beams`, grid larger than `max_grid_side`, `n_xy > max_axis`, candidate outside the grid, no best pose) abort the C program. The RTL reports them as `STATUS.error` with a code (`E_SLOT` … `E_CAND`) and stays usable. A later START works normally (tested: `errors.vec`, test `after_errors`).

## B. Profile validator (envelope: "a fixed maximum and profile validator are required")

The C registers are int32/int64. The RTL accepts the ranges below. A value outside them sets `STATUS.error`; the match does not run. Inside these ranges every datapath width is proven exact (see the module headers). The ranges cover every envelope profile with a wide margin.

| Register | Accepted | Error |
|---|---|---|
| `n_beams` | 1 … 2048 | `E_NBEAMS` |
| `kernel_half` | 0 … 20 | `E_GEOM` |
| `roi_side` | ≥ 1, with `width = roi + 2(h+1) ≤ 1693` and `wstep ≥ 32` | `E_GEOM` |
| `cell_max`, kernel values | ≤ 127 (7-bit cells; the C model stores uint8) | `E_KERNEL` |
| `n_xy` (coarse; fine if refine) | 1 … 81 | `E_PASS` |
| `xy_step` | 1 or 2 (envelope: 1–2) | `E_PASS` |
| `xy_start_q16` | \|x\| < 2^24 (256 cells) | `E_PASS` |
| `n_ang`, `exp_n_ang[k<n_expand]` | 1 … 81 (envelope maximum) | `E_PASS` |
| `n_expand` | 0 … 4 (envelope qualifies 3; model generic 4) | `E_PASS` |
| `range_to_cell_q32`, `pose_to_cell_q32`, `cell_to_pose_q16` | < 2^32 | `E_COEF` |
| `dist_coef_q48`, `ang_coef_q48` | 0 … 2^32−1 | `E_COEF` |
| `dist_min_q15`, `ang_min_q15` | 0 … 32768 | `E_COEF` |
| `cov_band` | 0 … 2^40−1 | `E_COEF` |
| new slot, references | < 31, at most 32 references | `E_SLOT` |

Registers with full C range in the RTL: `beam0`, `beam_inc_q32` (64 b), `same_side_min_d2_q32` (signed 64 b), `zero_score` (signed 64 b), all angles, filter range_min/max (32 b).

## C. Scope

5. **Keyframe test and pose guess are not in the RTL.** The envelope scope is "CSM only … host owns keyframes, odometry". `kf_unit` and `pose_guess` stay in the C model (`ip/s2dip_units.c`) for the host.
6. **Physical interfaces are provisional** (envelope: "Logical interfaces; physical port mapping TBD", "physical HSB/Avalon interfaces remain open"). The RTL has an Avalon-MM slave for registers (read latency 3) and a valid/ready scan stream (`sop` carries slot and pose; exactly `n_beams` of set 0 beats, as `s2dip_cmd_store_scan`). The HSB wire format is not modelled (IP_RTL.md §8).
7. **One match at a time, commands atomic as in the C model.** From the cycle after a START write until the match ends, configuration writes (register sets, kernel, reference list, filter, set_pose) are ignored and set `STATUS.WR_BUSY` (sticky). A START write is held ("pending", `STATUS.busy` = 1) until (a) the reset sweeps are finished and (b) any scan being streamed is complete. While it is pending, no new scan may begin (a scan that has begun is accepted to its end), so a match never sees a half-written slot. `done`/`error` clear when START is written. Tested by `races.vec`. If a host writes START and begins a new scan in the same few cycles, the scan may be accepted before the match (the match then waits for it and uses it) or after the match. Both orders are atomic, but which one happens depends on timing, so hosts should not rely on it. The scheduler that shares the matcher between normal and loop matches is still open, as in the C model.
8. **Counters** reset at every START. In the C model they accumulate, and `pending_max` is a running maximum. The generator resets the model counters before each match so both compare per match. `lane_slots` is not implemented (it is `groups × lanes`).

## D. Implementation choices that cost cycles or memory

9. **Row clear on first write.** Rows do not start on word boundaries (`wstep` is a multiple of 8, words hold 5 cells). Clearing a row is therefore a series of masked read-modify-write beats over the row's words, up to 43 beats for a 1696-cell row, which keeps the neighbour rows' cells. Measured: about 979 rows per normal match, so about 40 k cycles.
10. **Grid writer is serialised per point.** Before each point it waits for the previous point's beats to be written, then reads the hit cell (smear skip, which depends on earlier writes). This costs about 10–15 cycles per point on top of the `2h+1` row beats. It is exact and simple; a forwarding design could save about 30% of BUILD time.
11. **Side filter takes about 8 cycles per point.** The turn decision depends on the previous decision (the "first" point), and the exact test uses 52-bit products. Not a bottleneck: BUILD is dominated by the grid writer.
12. **Reducer takes 3 cycles per lane** (position-table read-modify-write without forwarding). With fewer than about 50 beams per scan the scorer waits for it. Results are unaffected.
13. **Kernel copy.** The host writes the kernel in the C layout (`kernel[k]`, stride `2h+1`). At every match start it is copied into 41 column memories (up to 1,681 cycles) so that a 41-cell row is read in one cycle. This removes any order dependence between writing `kernel_half` and the kernel bytes.
13c. **Reset latency.** The external reset is registered twice inside the IP (timing; no SDC exception needed). Hold `rst` for at least 2 cycles and wait 2 cycles after releasing it before the first bus access; then the sweeps of item 14 run.

14. **Reset sweeps.** After reset the scan store is filled with `0xFFFF` (63,488 cycles) and the row tags are cleared (2,048 cycles), because the C model starts from "no return" and tag 0. `STATUS.init_busy` is high meanwhile, and START or the scan stream wait.
15. **Trig ROM.** It is stored as 16384 × 31-bit M20K words. The 16385th entry (q[16384] = 2^30) is a constant in logic. This is functionally the envelope's "16385 × 31" ROM. The reconstruction (mirror + sign) was checked against the C tables for all 65,536 angles.
16. **Tag RAM duplicated**: 2 × 2048 × 32 bits, for the scorer's row/row+1 lookup (item 2).
17. **Side-filter ring buffer stores {beam, gx, gy, in-grid}** (34 bits), not the 52-bit coordinates. The grid writer needs only the cell, and the test bench recovers coordinates by beam.

13b. **Slot numbers.** Reference-list entries and the set_pose slot are stored with 8 bits. A value ≥ 31 gives `E_SLOT` at START, or `STATUS.STORE_ERR` for set_pose, instead of silently aliasing to 5 bits.

## E. Verification limits

17b. **Independent review.** A multi-agent review compared every RTL module with its C counterpart and the envelope. Each finding was checked by an adversarial verifier. Six confirmed defects were fixed:
   (1) side-filter in-grid test without the C `(int32_t)` cast of the cell (far poses wrap into the grid in C),
   (2) `moments_ang` band threshold computed on 37 bits, which is too narrow for `cov_band` up to 2^40,
   (3) config writes in the cycle after START reached the starting match,
   (4) START during the reset sweep was dropped,
   (5) START while a scan was half streamed used a half-written slot,
   (6) reference-list readback returned the wrong index.
   Each has a directed or random test. For (1) and (2), a check that put the old code back confirmed that the new tests fail on it.

18. The RTL is checked bit for bit against the **IP model**, not against SLAM Toolbox. Accuracy against the golden model is the C model's job (IP_MODEL.md §5–6).
19. Simulated data only (the C model's simulated room). The envelope asks for recorded indoor/industrial datasets: export them in the `--log` format of `slam2d_tb`, then add a vector mode that reads them. Not done.
20. Values near the validated bounds (for example `xy_start` close to 2^24, coefficients close to 2^32) are covered by the width proofs and partly by random tests (coefficients up to 2^32−1). The drive profiles cover realistic values.
21. Waveform-level checks of handshakes under back-pressure are indirect. Every random test covers back-pressure (tiny scans make the reducer and the FIFOs the bottleneck), and every event is compared.

## F. Synthesis and timing

21b. **Block RAM must be forced.** With automatic RAM style, Quartus Prime Pro 26.1 inferred the 8 grid banks, the scan store and the trig ROM as M20K. Its resource-aware inference then implemented the tag RAMs, kernel RAM, offset table, side-filter buffer and position table in registers (552 k registers, 100% ALMs). The same RAMs are inferred correctly when their modules are compiled alone. `csm_ram_sdp` now carries `ramstyle = "M20K"`, and the small FIFOs and kernel columns carry `ramstyle = "MLAB"`. Result: 22,967 ALMs and 29 k registers. Keep these attributes when porting.

22. **Timing closure (300 MHz on speed grade 6).** See `progress.md` for every run. What the work found, for whoever continues it:
    - The device is the slowest Agilex 5 E speed grade (the premium kit's `-6`). At 300 MHz a register stage holds about 3 LUT levels or one carry chain plus a short route.
    - **DSP blocks** need input, pipeline and output registers (`csm_mul` LAT ≥ 3). Two-stage DSPs fail minimum pulse width (about 200 MHz). Products wider than 27×27 need extra stages for their soft adder tree.
    - **M20K read twice per cycle** (true dual port) is limited to about 280 MHz, hence the two trig ROM copies.
    - **Large M20K cascades** (141 blocks per grid bank, 62 in the store, 32 per trig ROM) need address registers in front and output registers behind.
    - **Hyper-Retiming must not be blocked.** No `set_false_path` on the reset (the reset is registered inside the IP), `SYNCHRONIZATION_REGISTER_CHAIN_LENGTH 1` (IP-level compile, no clock crossings), and `SAFE_STATE_MACHINE OFF`.
    - **The remaining limit is control-loop delay.** An FSM or counter register whose next value depends on itself through arithmetic (for example `if (i + 1 == n)`) forms a loop that retiming cannot pipeline. These compares are replaced by flags computed one step ahead and registered, which are exactly equivalent (scorer, point generator, kernel copy, search group/angle loops, mom_pos, scan input).
    - Fast Forward (`quartus_fit csm_top --fastforward`, report `csm_top.fit.fastforward.rpt`) names the limiting loop of each run.
    - Results move by about ±5 MHz from run to run with placement. A seed sweep (`scripts/quartus.sh sta --seed N`) is worth doing once the logic changes settle.
22b. **Registers the host reads right after irq.** A host (and the testbench) may read the result and counter registers in the clock after `irq`. Any pipeline stage added in front of their readback (the copies `res_q`/`pc_q` in `csm_regs`, registered counter enables in `csm_match_ctrl`) must still let the final value land by then. The cycle counter `PC_CYCLES` therefore stops one state early (enable off in M_DONE/M_ERR) and starts from 1, so its count is unchanged. A first version that only delayed the enable read one count short in the testbench; check the counters after any such change (drive match 1: 1,912,191 / 206,659 / 1,705,489).
22c. **`scripts/quartus.sh --reuse` and seeds.** Until run 28 the `-reuse` path of `csm_flow.tcl` did not set the seed, so a reused fit used the seed of the last full run (run 28 "seed 2" was seed 1 again). Fixed; the fit report line "Fitter Initial Placement Seed" shows the seed actually used.
23. Power is not estimated (envelope: "power TBD").
