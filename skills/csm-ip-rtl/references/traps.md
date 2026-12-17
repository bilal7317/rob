# Traps met by the first implementation

Each entry gives the symptom, the cause and the fix. Read this list before
writing a block, and again before a Quartus run.

## A. Specification and model traps

| # | Symptom | Cause | Fix |
|---|---|---|---|
| A1 | GRID and OFFSETS hashes never match | C `trace_hash` seeds FNV with 1469598103934665603, one digit short of the standard 14695981039346656037 | use the model's value in the RTL trace code; record it as [architect] |
| A2 | lane scores differ near the end of a row | C flattened addressing lets a lane group cross into the next row | each lane uses the tag of row0 or row0 + 1 (two tag RAM copies); validator wstep ≥ 32 |
| A3 | offsets overflow for odd register values | envelope says "22-bit + valid, subject to proof" | 24-bit signed + lok + reach, with the reach bound proven, + oq/orr (2048 × 50 b) |
| A4 | far poses land inside the grid in C but not in RTL | C `(int32_t)` cast of cell coordinates wraps | reproduce the cast (side filter's in-grid test, search cells) |
| A5 | ANG moments wrong for large cov_band | band threshold computed on 37 bits | full width: cov_band up to 2⁴⁰ |
| A6 | the C model aborts (FATAL) | bad slot, too many beams, grid too large, n_xy > max_axis, candidate outside the grid, no best pose | validator and error codes E_SLOT … E_CAND; the IP stays usable; test recovery |
| A7 | counters differ from C | C counters accumulate over matches; `pending_max` is a running maximum | RTL resets them at START; the generator resets the model's counters before each match |

## B. Functional bugs found in bring-up

| # | Symptom | Cause | Fix |
|---|---|---|---|
| B1 | side filter releases a stale point | buffer entry read in the same clock it is written | write in the decision cycle |
| B2 | a candidate group scored twice | a 4-bit wait counter wrapped while waiting for the scorer and missed the handshake | saturate the counter; always check ready |
| B3 | smear skip reads the wrong cell | address `row·wstep`, missing `+ col` | `row·wstep + col` |
| B4 | config written right after START changes the running match | a write in the clock after START was accepted | busy includes START and START delayed by one clock; ignored writes set WR_BUSY |
| B5 | START lost during the reset sweep | START accepted only when idle | hold START as pending until the sweeps end |
| B6 | match uses a half-written scan | START while a scan was streaming | hold START until the scan ends; block a new scan while START is pending |
| B7 | reference list reads back wrong | readback index error | test every readable register |
| B8 | PC_CYCLES one short | a registered enable plus a readback copy delayed the last count past "read right after irq" | stop the count one state early and start it at 1; test reads right after irq |

## C. Testbench traps

| # | Symptom | Cause | Fix |
|---|---|---|---|
| C1 | LANES = 7 runs fail on GROUP | group index depends on the lane count | compare by candidate; skip `RL` lines |
| C2 | "unexpected PT event" in error tests | the model aborts, so it has no trace | `XOFF` |
| C3 | register reads time out after reset | the IP registers its reset twice | wait ≥ 2 clocks after release (the TB waits 8) and for init_busy |
| C4 | Verilator compile error | generate-block name equal to a variable name | rename one |
| C5 | the regression "fails" with g++ "Cannot allocate memory" | Verilator build next to a running Quartus fitter (8 GB machine) | rerun when Quartus is idle; report it as an environment failure |

## D. Synthesis traps

| # | Symptom | Cause | Fix |
|---|---|---|---|
| D1 | 552 k registers, 100 % ALMs | resource-aware RAM inference put tag RAM, kernel RAM, offset table, side-filter buffer and position table in registers (power-of-2 RAMs too) | `(* ramstyle = "M20K" *)` in `csm_ram_sdp`, `"MLAB"` on small FIFOs and kernel columns |
| D2 | Quartus reports not where the script looks | Quartus Pro writes reports in the project directory | the report script looks in both places |
| D3 | register FIFOs gave no timing gain | — | keep MLAB FIFOs |

## E. Timing traps

| # | Symptom | Cause | Fix |
|---|---|---|---|
| E1 | minimum pulse width fails near 200 MHz | 2-stage DSPs, dual-read M20K | ≥ 3 DSP stages; two ROM copies |
| E2 | retiming blocked | false path on the reset, synchronizer-chain detection, safe FSM logic | internal registered reset, no exception, SYNCHRONIZATION_REGISTER_CHAIN_LENGTH 1, SAFE_STATE_MACHINE OFF |
| E3 | "Insufficient Registers" chains through counters and FSMs | loop-carried compares (`i + 1 == n`) | registered one-ahead flags |
| E4 | late gains drown in noise | placement moves Fmax 7–14 MHz | two seeds per candidate |
| E5 | "seed 2" equals seed 1 to the picosecond | `--reuse` reopened the project without setting SEED | set SEED in the reuse path; check "Fitter Initial Placement Seed" |
| E6 | last limit at about 299 MHz | FSM state decode → wide enables → readback mux | one-hot registered phase flags, readback from copies, split FSM (timing-closure.md §4) |

## F. Process and reporting traps

| # | Trap | Fix |
|---|---|---|
| F1 | Quartus fit, Quartus synthesis and long simulations in parallel on 8 GB | strictly sequential |
| F2 | claiming timing closure from Fmax alone | slack, hold and minimum pulse width at 300 MHz on the reported seed |
| F3 | reporting the best seed only | report every seed |
| F4 | a fix "obviously" safe | run the full regression before Quartus, every time |
| F5 | losing a good design point while experimenting | freeze a copy with BACKUP.md and a confirmation run |
| F6 | docs drifting behind the RTL | update progress.md and caveats.md after every regression and Quartus run |
