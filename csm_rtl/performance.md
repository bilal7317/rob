# CSM IP performance

Measured on the run-29 RTL (the IP as of 2026-12-10, timing loop paused). Every number below comes from `scripts/perf.sh`; `performance.html` shows the same data as interactive charts.

## 1. Result in short

- **Normal match** (1,440 beams, 26 × 26 × 21 coarse + 3 × 3 × 11 fine, 8 m / 1 cm): **8.21 ms on the FPGA** (2,455,111 clocks at 299 MHz), against 20.3 ms for the C IP model and 17.2 ms for the golden C on one laptop core (-O3): **2.5× and 2.1× faster**.
- **Loop match** (81 × 81 × 21, 8 m / 5 cm): **50.5 ms on the FPGA** against 156 ms (C IP model) and 131 ms (golden C): **3.1× and 2.6× faster**.
- Throughput: 122 normal matches per second on the FPGA, 20 loop matches per second.
- Every match simulated here was also bit-exact against the C IP model (122 matches, all same).
- Both envelope latency targets (20 ms normal, 150 ms loop) are met with large margin; see §4.

![time per normal match](docs/perf/time_0.svg)

![time per loop match](docs/perf/time_1.svg)

## 2. What was measured, and how

| Item | Setting |
|---|---|
| IP | run-29 RTL (`rtl/`), LANES = 16. Clock: **299.04 MHz**, the post-fit Fmax of Quartus run 29 (seed 2; setup slack −0.011 ns at 300 MHz). Times at 300 MHz are given too |
| FPGA time | clock cycles of the match counted in Verilator (CHECK … DONE, the RTL's `PC_CYCLES`), divided by the clock. Cycle counts are exact (the RTL is cycle-accurate in Verilator); only the clock comes from timing analysis, not a board |
| C IP model | `slam2d_cmodel/ip`, integer, bit-exact specification of the RTL (`s2dip_cmd_match`) |
| Golden C | `slam2d_cmodel/src`, SLAM Toolbox's correlative scan matcher in double precision (`s2d_match_scan`) |
| C host | 13th Gen Intel Core i5-1335U (laptop, 2 P-cores + 8 E-cores, up to 4.6 GHz), one thread; Windows 11, WSL2 Ubuntu 24.04 (kernel 6.18); gcc 13.3. Each match timed 3 times (loop matches once), fastest kept. Two builds: project flags `-O2`, and best case `-O3 -march=native` |
| Matches | the simulated 1.5-lap drive (golden SLAM run on a 16 m × 10 m room, 1,440-beam LiDAR): all 105 normal and 5 loop matches, plus one normal and one loop match for each range profile 8–25 m |
| Same inputs | `csm_vecgen --bench` times both C implementations on the inputs of each match and writes the vector file the RTL then simulates |
| Not included | scan transfer to the IP (1 clock per beam: 1,440 clocks = 4.8 µs per scan), host driver and bus overhead, the host's covariance finish (≈ 6 divisions) |

## 3. Overall performance (8 m drive)

| Match | Matches | FPGA at 299 MHz | FPGA at 300 MHz | C IP model -O3 | C IP model -O2 | Golden C -O3 | Golden C -O2 | Speed-up vs C IP -O3 | Speed-up vs golden -O3 |
|---|---|---|---|---|---|---|---|---|---|
| Normal (26 × 26 × 21 + fine) | 105 | 8.21 ms | 8.18 ms | 20.3 ms | 23.7 ms | 17.2 ms | 16.8 ms | 2.5× | 2.1× |
| Loop (81 × 81 × 21) | 5 | 50.5 ms | 50.4 ms | 156 ms | 198 ms | 131 ms | 117 ms | 3.1× | 2.6× |

Speed-ups are ratios of the mean times. The FPGA time is almost constant from match to match; the C times vary with the number of reference scans (grid build) and with the CPU's turbo state:

![drive](docs/perf/drive_seq.svg)

## 4. Range profiles (one normal + one loop match each)

| Range | Match | Grid cells | Refs | FPGA clocks | FPGA ms | C IP -O3 ms | Golden -O3 ms | × vs C IP | × vs golden | Envelope target |
|---|---|---|---|---|---|---|---|---|---|---|
| 8 m | normal | 26 × 26 × 21 | 1 | 1,912,191 | 6.39 | 15.8 | 15.4 | 2.5× | 2.4× | 20 ms (met) |
| 8 m | loop | 81 × 81 × 21 | 10 | 15,052,943 | 50.3 | 149 | 128 | 3.0× | 2.5× | 150 ms (met) |
| 10 m | normal | 21 × 21 × 21 | 1 | 1,572,636 | 5.26 | 12.9 | 9.35 | 2.5× | 1.8× | 20 ms (met) |
| 10 m | loop | 81 × 81 × 21 | 10 | 15,071,096 | 50.4 | 165 | 131 | 3.3× | 2.6× | 150 ms (met) |
| 12 m | normal | 17 × 17 × 21 | 1 | 1,305,824 | 4.37 | 8.57 | 6.37 | 2.0× | 1.5× | 20 ms (met) |
| 12 m | loop | 81 × 81 × 21 | 11 | 15,117,774 | 50.6 | 168 | 128 | 3.3× | 2.5× | 150 ms (met) |
| 16 m | normal | 13 × 13 × 21 | 1 | 646,371 | 2.16 | 4.87 | 3.43 | 2.3× | 1.6× | 20 ms (met) |
| 16 m | loop | 81 × 81 × 21 | 10 | 15,097,487 | 50.5 | 168 | 123 | 3.3× | 2.4× | 150 ms (met) |
| 20 m | normal | 11 × 11 × 21 | 1 | 562,671 | 1.88 | 3.70 | 2.48 | 2.0× | 1.3× | 20 ms (met) |
| 20 m | loop | 81 × 81 × 21 | 10 | 15,092,545 | 50.5 | 162 | 118 | 3.2× | 2.3× | 150 ms (met) |
| 25 m | normal | 9 × 9 × 21 | 1 | 483,563 | 1.62 | 2.41 | 1.84 | 1.5× | 1.1× | 20 ms (met) |
| 25 m | loop | 81 × 81 × 21 | 10 | 15,097,451 | 50.5 | 170 | 126 | 3.4× | 2.5× | 150 ms (met) |

![speed-up normal](docs/perf/speedup_0.svg)

![speed-up loop](docs/perf/speedup_1.svg)

![time per profile normal](docs/perf/proftime_0.svg)

![time per profile loop](docs/perf/proftime_1.svg)

## 5. Time profile of the functional blocks

Cycles per csm_match_ctrl state, from a simulation-only hook (`csm_dpi_state`, `CSM_PROF=1`); the C phases are timed around the same steps of `s2dip_cmd_match`.

### 5.1 Normal match (mean of 105)

| Phase | RTL states | FPGA clocks | FPGA ms | FPGA share | C IP -O3 ms | C share | Speed-up |
|---|---|---|---|---|---|---|---|
| check · geometry | CHECK, GEOM, INV | 42 | 0.000 | 0.0 % | 0.000 | 0.0 % | — |
| grid build | BEGIN … BWAIT | 749,579 | 2.507 | 30.5 % | 4.376 | 21.5 % | 1.7× |
| local scan | LOCAL, LWAIT | 1,463 | 0.005 | 0.1 % | 0.012 | 0.1 % | 2.4× |
| coarse pass (+ expand) | COARSE, CWAIT, EXP | 1,606,389 | 5.372 | 65.4 % | 15.745 | 77.2 % | 2.9× |
| position moments | MPOS | 696 | 0.002 | 0.0 % | 0.001 | 0.0 % | 0.5× |
| fine pass | FINE, FWAIT | 64,475 | 0.216 | 2.6 % | 0.187 | 0.9 % | 0.9× |
| angular moments | ANG, AWAIT | 32,461 | 0.109 | 1.3 % | 0.071 | 0.3 % | 0.7× |
| result | RES, DONE | 6 | 0.000 | 0.0 % | 0.000 | 0.0 % | 1.7× |
| total |  | 2,455,111 | 8.210 | 100 % | 20.391 | 100 % | 2.5× |

### 5.2 Loop match (mean of 5)

| Phase | RTL states | FPGA clocks | FPGA ms | FPGA share | C IP -O3 ms | C share | Speed-up |
|---|---|---|---|---|---|---|---|
| check · geometry | CHECK, GEOM, INV | 42 | 0.000 | 0.0 % | 0.000 | 0.0 % | — |
| grid build | BEGIN … BWAIT | 356,905 | 1.194 | 2.4 % | 0.364 | 0.2 % | 0.3× |
| local scan | LOCAL, LWAIT | 1,463 | 0.005 | 0.0 % | 0.006 | 0.0 % | 1.3× |
| coarse pass (+ expand) | COARSE, CWAIT, EXP | 14,745,512 | 49.309 | 97.6 % | 156.495 | 99.8 % | 3.2× |
| position moments | MPOS | 6,581 | 0.022 | 0.0 % | 0.004 | 0.0 % | 0.2× |
| fine pass | FINE, FWAIT | 0 | 0.000 | 0.0 % | 0.000 | 0.0 % | — |
| angular moments | ANG, AWAIT | 0 | 0.000 | 0.0 % | 0.000 | 0.0 % | — |
| result | RES, DONE | 7 | 0.000 | 0.0 % | 0.000 | 0.0 % | 4.9× |
| total |  | 15,110,510 | 50.530 | 100 % | 156.869 | 100 % | 3.1× |

![phase share](docs/perf/phase_share.svg)

![phase time normal](docs/perf/phase_time_0.svg)

![phase time loop](docs/perf/phase_time_1.svg)

### 5.3 Inside the blocks

| Work item (mean per match) | Normal | Loop |
|---|---|---|
| valid beams of the new scan | 1,294 | 1,283 |
| references | 9.7 | 12.2 |
| reference points / kept | 12,545 / 11,729 | 15,646 / 15,146 |
| grid hit cells / kernel-row RMWs | 3,281 / 134,508 | 1,164 / 3,491 |
| build clocks per kernel-row RMW | 5.57 | 102.22 |
| offset tables (× n_beams clocks) | 43 | 21 |
| candidate groups (≤ 16 lanes) | 1,125 | 10,206 |
| candidates scored | 14,295 | 137,781 |
| scorer wide reads (one 40-cell window each) | 1,469,778 | 13,094,298 |
| lanes used per group (of 16) | 12.7 | 13.5 |
| FPGA build clocks per reference point | 59.7 | 22.8 |
| search clocks: scorer / tables / other | 95.9 % / 3.6 % / 0.5 % | 99.6 % / 0.2 % / 0.2 % |
| C IP model: ns per candidate × beam (-O3) | 0.86 | 0.89 |
| FPGA: candidate × valid beam per clock (coarse + fine) | 11.1 | 12.0 |

![search budget](docs/perf/search_budget.svg)

## 6. Reading the numbers

- **The coarse pass is the IP's main job** (65 % of a normal match, 98 % of a loop match). There the FPGA is 2.9× (normal) and 3.2× (loop) faster than the C IP model: the scorer reads one 40-cell window per clock and gives one cell to each of 16 candidates, about 11 candidate × beam steps per clock (3.3 ns), where the CPU needs about 0.86 ns per step.
- **The search pipeline itself is efficient:** 96 % of the search clocks of a normal match are scorer sweeps, 4 % offset tables and only 0.5 % overhead (pipeline fill, handshakes, moments, division).
- **But the sweeps carry idle work.** Every sweep issues all 1,440 beam indices, while only about 1,294 have a return; the coarse groups use 12.7 of 16 lanes (26 positions per row = 16 + 10); the fine pass uses 3 of 16 lanes and the angular re-score 1 of 16, so in those two phases the FPGA is not faster than the CPU (0.9× and 0.7×). They are 4 % of a normal match.
- **The grid build is the second cost of a normal match** (31 %, 1.7× faster than C). The drive's normal matches use 9.7 reference scans on average; the writer spends about 60 clocks per reference point. In the loop profile (3 × 3 kernel) most points need only the smear-skip read, yet each still costs about 23 clocks, because the writer handles one point at a time and waits for that read: there the FPGA build is slower than C (0.3×), at 2.4 % of the match it does not matter.
- **Golden C vs C IP model:** on the CPU the golden matcher is faster than the C IP model. Its inner loop is one add per valid beam on a plain byte grid with a lookup table precomputed for all headings; the C IP model reproduces the hardware's exact semantics (row tags checked per lane, flattened row crossing). The FPGA is compared with both.
- **The C numbers are for one CPU core.** Both C matchers are single-threaded; a multi-threaded version could share the headings between cores. The FPGA runs one match at a time.
- **Where more FPGA speed would come from** (not done; ranked by gain): (1) more lanes: the sweeps scale with ⌈positions / lanes⌉, 32 lanes would almost halve the coarse pass; (2) a faster grid build for normal matches: overlap the smear-skip read of the next point with the beats of the current one; (3) skip beam indices without a return in the sweeps (about 10 % of sweep clocks here); (4) pack several fine rows or ANG headings into one 16-lane sweep.

## 7. Reproduce

```
scripts/perf.sh            # about 30 min; writes build/perf/ and regenerates this file and performance.html
scripts/perf.sh --quick    # 10 normal + 2 loop matches, a few minutes
python3 tools/perf_report.py   # only rebuild the report from build/perf/
```
Run it on an idle machine (no Quartus run at the same time): C timings are wall-clock. The FPGA clock (`F_FIT`) is set at the top of `tools/perf_report.py`.
