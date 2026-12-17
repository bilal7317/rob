# Performance: baseline, method, levers

## 1. Baseline (run-29 RTL at its 299.04 MHz post-fit clock)

Mean over the simulated 1.5-lap drive (golden SLAM on a 16 m × 10 m room,
1,440-beam LiDAR). The C numbers come from one laptop core (i5-1335U, WSL2,
gcc 13, -O3 -march=native), fastest of 3 runs.

| Match | FPGA | C IP model | Golden C | Speed-up vs C IP / golden |
|---|---|---|---|---|
| Normal, 26 × 26 × 21 + fine, 105 matches | 8.21 ms (2,455,111 clocks) | 20.3 ms | 17.2 ms | 2.5× / 2.1× |
| Loop, 81 × 81 × 21, 5 matches | 50.5 ms (15,110,510 clocks) | 156 ms | 131 ms | 3.1× / 2.6× |

Profiles 8–25 m, one match each: normal 1.6–6.4 ms (1.5–2.5×), loop about
50.5 ms (3.0–3.4×). Every profile meets the envelope targets (20 / 150 ms).

**Where the clocks go, normal match (mean):**

| Phase | Share | FPGA vs C IP |
|---|---|---|
| build | 30.5 % | 1.7× |
| coarse | 65.4 % | 2.9× |
| fine | 2.6 % | 0.9×, slower |
| ANG | 1.3 % | 0.7×, slower |
| rest | < 0.2 % | — |

Loop match: build 2.4 %, coarse 97.6 %.

**Inside the search:**
- 96 % of the clocks are scorer sweeps, 3.6 % offset tables, 0.5 % overhead.
- 12.7 of 16 lanes are used in the coarse pass.
- The scorer does about 11 candidate × valid-beam steps per clock; the CPU needs
  about 0.86 ns per step.

**Build:** about 60 clocks per reference point in the normal profile. In the loop
profile (3 × 3 kernel) about 23 clocks per point: the writer waits for each
point's smear-skip read.

## 2. Method

- **Same inputs.** Add `--bench FILE.csv` to the vector generator. For every
  match it writes, it:
  - re-runs the golden matcher (`s2d_match_scan`) from the mapper's
    end-of-match hook, with the hook disabled during the re-run;
  - runs `s2dip_cmd_match`;
  - times each phase by repeating the steps of `s2dip_cmd_match` with timers,
    and checks the result equals the model's own match;
  - writes the operation counters.
- **RTL cycles.** Simulate the same vector file with `CSM_PROF=1`; the per-state
  cycle counts come from the `csm_dpi_state` hook. Exclude scan transfer
  (1 clock per beam) and host overhead, and say so.
- **Time** = cycles ÷ post-fit Fmax (also give 300 MHz).
- **One script,** `scripts/perf.sh`, runs: C bench at -O2 and at -O3
  -march=native → RTL simulation → report generator (`tools/perf_report.py`) →
  `performance.md` and `performance.html` (charts with a table view). Run it on
  an idle machine: the C times are wall-clock.
- **Reporting:** state the CPU, compiler, flags and thread count. Say the C side
  is single-threaded and the FPGA figure is not measured on a board.

## 3. Levers, ranked by expected gain

All must stay bit-exact. Measure each one with `perf.sh`.

1. **More lanes.** Sweeps cost ⌈positions / lanes⌉ × n_beams clocks per row and
   heading. LANES = 32 almost halves the coarse pass for 26- and 81-position
   rows. Cost: a wider window (≤ 63 cells → more banks or 2-word windows), more
   accumulators and penalty throughput. The reducer must keep up: 4 clocks per
   lane today; it needs to process lanes in parallel, or the lane queue becomes
   the limit.
2. **Grid build.** Overlap the next point's smear-skip read with the current
   point's row beats (forwarding against in-flight beats keeps it exact), and
   remove the per-point drain. That saves up to about 30 % of BUILD, which is
   31 % of a normal match.
3. **Skip no-return beams.** Sweeps issue all n_beams indices; skipping beams
   with lok = 0 saves about 10 % on the drive data. A compacted index list per
   scan keeps II = 1.
4. **Lane packing in the fine pass and ANG.** The fine pass uses 3 of 16 lanes
   per group, ANG 1 of 16. Pack rows or headings into one sweep.
5. **Overlap offset-table generation** with the last group of the previous
   heading (double-buffer the table): about 3.6 % of search clocks.
6. **Clock:** 300 MHz is the specification. A higher clock needs the structural
   control fixes of timing-closure.md §4 first.
