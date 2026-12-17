# Templates for the project documents

Create these four files in phase 0 and fill them as you go. They are the handover:
write for an engineer who was not in the room. Use short sentences, numbers with
units, and report failures plainly.

## progress.md

```markdown
# CSM IP RTL: progress

Target: Agilex 5E 065B (A5ED065BB32AE6S), 300 MHz. Reference: C IP model (bit-exact) and envelope rev X.

## Status summary (YYYY-MM-DD)
| Area | Status |
|---|---|
| RTL, all blocks of the envelope scope | … |
| Bit-exact simulation against the C model | **passing / failing**: which suites |
| Verilator lint | … |
| Quartus synthesis + fit | … within budget? |
| Timing at 300 MHz | closed / not closed: best Fmax per seed, slack |
| Documentation | … |

## Blocks
| Block (envelope diagram) | RTL file | C model | Status |

## Verification results
| Suite | Tests | Result |

### Measured cycles (RTL simulation)
| Match | Cycles | Time at f | Envelope target |

## Bugs found and fixed
1. symptom — cause — fix — test that covers it

## Synthesis, fit and timing (Quartus version, device, speed grade)
| Run | Change | ALMs | Registers | RAM blocks | DSP | Fmax (per seed) | Notes: slack, TNS, critical chain |

Budget (envelope): ≤ 111,200 ALM, ≤ 1,369 M20K, ≤ 169 DSP, 300 MHz post-fit.

## Performance (link to performance.md)

## Next steps
1. …
```

## caveats.md

```markdown
# Caveats, deviations and decisions

Items marked **[architect]** need confirmation from the IP architect.

## A. Specification issues found
N. **Title.** What the documents say, what the C model does, what the RTL does, why. **[architect]** the question.

## B. Profile validator
| Register | Accepted | Error |

## C. Scope
(keyframe test and pose guess on the host; provisional physical interfaces; one match at a time and atomic commands; counters per START)

## D. Implementation choices that cost cycles or memory
(row clear on first write, serialized grid writer, side filter clocks per point, reducer clocks per lane, kernel copy, reset sweeps, trig ROM storage, duplicated tag RAM, …)

## E. Verification limits
(reference = C model, not SLAM Toolbox; simulated data only; values near bounds; back-pressure coverage; independent review findings)

## F. Synthesis and timing
(RAM style, retiming settings, DSP stages, loops, seeds, readback contract, tool bugs)
```

## run.md

```markdown
# Running the CSM RTL flows

All commands run from the project root; generated files go to build/.

## 1. Prerequisites
| Tool | Used for | Checked version |
PATH line for Quartus.

## 2. Quick start
scripts/regress.sh            # lint + smoke + simulation
scripts/regress.sh full       # everything + variants
scripts/quartus.sh syn        # synthesis

## 3. Step by step
### 3.1 Build the C model and the vector generator (make -C tools; the trig ROM check)
### 3.2 Generate test vectors (suites table; direct csm_vecgen calls)
### 3.3 Simulate (sim.sh options table; example output; what a mismatch looks like)
### 3.4 Waveforms
### 3.5 Lint
### 3.6 Regression (quick | full)
### 3.7 Quartus synthesis, fit and timing (syn|fit|sta, --seed, --reuse; reports; run times; memory)
### 3.8 Performance study (perf.sh, CSM_PROF)

## 4. Typical tasks
| Task | Command |

## 5. Troubleshooting
| Symptom | Cause / fix |
```

## guide.md

```markdown
# CSM IP guide: from the algorithm to the RTL

1. What the IP does (plus a terms table)
2. The documents and the models (directory tree; golden model vs IP model)
3. Reading order
4. Number formats
5. The flow of one match (CHECK → GEOM → BEGIN → BUILD → LOCAL → COARSE → [EXPAND] → [FINE → ANG] → RESULT, one subsection per phase with the formulas)
6. RTL files, one by one (file | modules | C counterpart | what to look at); latency and handshake conventions; shared resources
7. Interfaces (register map, scan stream, host sequence)
8. How the RTL is verified
9. Synthesis
```

## performance.md (phase 5)

```markdown
# CSM IP performance
## 1. Result in short
## 2. What was measured, and how (IP version and clock, FPGA time method, C implementations, host CPU and flags, matches, what is excluded)
## 3. Overall performance (table + charts)
## 4. Range profiles
## 5. Time profile of the functional blocks (per-phase tables; inside the blocks)
## 6. Reading the numbers (data-driven; where it gains, where it does not, levers)
## 7. Reproduce
```
