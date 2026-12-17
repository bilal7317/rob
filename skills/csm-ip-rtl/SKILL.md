---
name: csm-ip-rtl
description: Build, verify, close timing on and measure the CSM (correlative scan matching) FPGA IP for 2D LiDAR SLAM on Altera Agilex 5E 065B at 300 MHz, bit-exact to the s2dip C IP model, with the project documents progress.md, caveats.md, run.md and guide.md. Use this skill whenever the task is to write, regenerate, port, extend, debug, verify, synthesize, speed up or document RTL for the CSM / scan-matcher IP, the s2dip C model, its grid memory, scorer, grid builder or match controller, even if the request names only one block, only timing closure, or only the test bench.
---

# CSM IP: RTL from the C model, bit-exact, 300 MHz on Agilex 5E

This skill carries what a first full implementation learned. That implementation
reached a bit-exact IP and 299.0 MHz post-fit, but only after 29 synthesis runs:
most of its timing work went into undoing structures that should never have been
written. Use the design rules here from the first line of RTL, and you can reach
the same result with far fewer iterations, and then improve on it.

## 1. What you are building

A hardware scan matcher. The host (SLAM Toolbox) stores LiDAR scans in on-chip
slots and asks for one match. The IP then:
1. draws the reference scans into a blurred correlation grid (BUILD);
2. scores every candidate pose of the new scan against that grid (coarse pass,
   optional expansion, fine pass);
3. returns the best pose, the scores and the covariance moment sums.

The host keeps keyframes, odometry, the pose graph and the global map.

**The baseline to match or beat.** These are the run-29 numbers of the first
implementation:

| Metric | Baseline | Target |
|---|---|---|
| Function | bit-exact to the C IP model on about 590 tests | the same, with no exceptions |
| Clock | 299.0 MHz post-fit (seed 2; another seed gave 285.9) | ≥ 300 MHz post-fit on more than one seed |
| Resources | about 23.0 k ALMs, 1,277 RAM blocks (1,128 for the grid), 67 DSP | within the envelope budget (≤ 111,200 ALM, ≤ 1,369 M20K, ≤ 169 DSP) |
| Normal match, 8 m / 1 cm, 1,440 beams | 8.21 ms mean over 105 drive matches (match 1: 1,912,191 clocks) | ≤ 20 ms (envelope); lower is better |
| Loop match, 81 × 81 × 21 | 50.5 ms mean | ≤ 150 ms; lower is better |
| Speed-up vs C (one laptop core, -O3) | 2.5× vs C IP model, 2.1× vs golden C (normal) | higher |

`references/performance.md` has the measurement method and the known ways to
beat these numbers.

## 2. Specifications and their order of authority

| Priority | Source | Role |
|---|---|---|
| 1 | `slam2d_cmodel/slam2d_cmodel/ip/` (C IP model: `s2dip.h`, `s2dip_top.c`, `s2dip_build.c`, `s2dip_search.c`, `s2dip_units.c`) | **The specification.** The RTL must equal it bit for bit, match by match. Never modify it. |
| 2 | `CSM_Agilex5E_Operating_Envelope.md` | Scope, maxima, memory and PPA budget, latency targets, open issues |
| 3 | `slam2d_cmodel/.../docs/IP_RTL.md`, `IP_MODEL.md` | Module list, controller states, formats, measured counts, test-vector lines |
| 4 | `CSM_Hardware_Block_Diagram.svg`, `CSM_Grid_Memory_Datapath.svg` | Block and memory structure |
| 5 | `slam2d_cmodel/.../tb/ip_drv.c` | How SLAM parameters become register values (host side) |

If the documents disagree with the C model, the C model wins for behaviour.
Record the disagreement in `caveats.md`, marked **[architect]**. If behaviour seems
wrong in the C model itself, do not "fix" it in RTL: write it up as an
[architect] question and keep the C behaviour. The envelope says it directly:
"do not silently change results."

Read in this order before writing RTL: the envelope with both SVGs, then
IP_MODEL.md and IP_RTL.md, then the C model (`s2dip.h` → `s2dip_cmd_match` in
`s2dip_top.c` → `s2dip_build.c` → `s2dip_search.c` → `s2dip_units.c`), then
`ip_drv.c` `build_cfg()`.

## 3. Rules that are not negotiable

- **Bit-exact.** Every rounding is copied: `rsr(v,s) = (v + 2^(s-1)) >>> s` on
  two's complement, `div_round` rounds half away from zero. Use full C
  intermediate precision until a width is proven, and write the proof in the
  module header.
- **One RTL module per C module**, the same memories and the same order of work
  where order matters. The side filter releases points in scan order, the grid
  writer processes them in that order (the smear skip depends on earlier
  writes), and exact ties are summed.
- **Flattened-address semantics are kept**, including lane groups that run past
  a row end (see `references/architecture.md`, "row crossing").
- **C FATALs become error codes.** The C model aborts on a bad slot, too many
  beams, a grid too large, too many positions, a candidate outside the grid, or
  no best pose. The RTL instead reports STATUS.error with a code and stays
  usable. This needs a profile validator with fixed maxima (envelope
  requirement); `references/architecture.md` has the accepted ranges.
- **Scope:** "CSM only". Keyframe test and pose guess stay on the host.
- **Ask before deviating.** When a choice changes results, latency the host can
  see, or the register map, ask the user, or record it as an [architect] item
  and keep the C behaviour.

## 4. Workflow, with a gate at the end of each phase

Don't move on until the gate holds. At the end of every phase, update the
documents of section 9.

**Phase 0: environment.**
- Check the tools: gcc/make, Verilator ≥ 5.0, Quartus Prime Pro with Agilex 5
  support (put `quartus/bin` in PATH), python3. Check the machine's memory:
  Quartus synthesis peaks near 3.7 GB, the fitter near 8.5 GB virtual.
- Create the project layout: `rtl/ tb/ tools/ scripts/ quartus/ build/`, plus the
  four documents.

*Gate:* the C model builds; `run.md` §1 lists the tool versions.

**Phase 1: reference and vectors before RTL.**
- Write `tools/csm_vecgen.c`. It links the C model and writes "host programs" (vector files). Give it these modes:
  - a simulated drive with the golden mapper (normal and loop matches);
  - random register sets and scans;
  - directed validator errors;
  - host races (START during a scan or the reset sweep, config writes right after START);
  - the trig ROM file, with a check of the quarter-wave reconstruction against the C tables for all 65,536 angles.
- Then write a Verilator testbench skeleton that replays vectors and compares
  DPI trace events.

`references/verification.md` has the vector format, the events and the suites.

*Gate:* vectors generate; the trig ROM check reports 0 mismatches.

**Phase 2: RTL, block by block in data-flow order, written for 300 MHz from the
start.**
- Write `csm_pkg` and `csm_lib` first: the fixed-latency building blocks.
- Then, in data-flow order: registers → scan input and store → trig → point
  generator → side filter → grid writer → grid memory → offset generator →
  scorer → search (penalty, reducer, moments) → match controller → top.
- Bring each block up against its trace event: PT, KEPT, GRID, OFFSETS, GROUP,
  PASS, MOMENTS, RESULT.
- Apply section 6 as you write. Don't plan to "pipeline later".

*Gate:* the smoke suite passes bit-exact.

**Phase 3: verification hardening.**
- Run the full suites and the variants (LANES 7 and 1, TAG_W 2, random initial
  state).
- Commission an independent review of every module against its C function, for
  example a multi-agent review with an adversarial check of each finding. For
  each confirmed defect, add a test, then put the old code back once to prove
  the test catches it.

*Gate:* `scripts/regress.sh full` prints REGRESSION PASS.

**Phase 4: synthesis and timing.**
- Run the Quartus flow with the settings of section 8.
- Read the critical chain of every run (Fast Forward and retime reports) and fix
  the named structure.
- Rerun the full regression after every RTL change, before the next Quartus run.
- Try at least two placement seeds for each serious candidate.
- Freeze a copy of the project at each milestone frequency. Rerun the regression
  and Quartus in the copy, and record its confirmation in a `BACKUP.md`.

*Gate:* post-fit setup slack ≥ 0 at 3.333 ns on at least one seed; hold and
minimum pulse width pass; resources within budget.

**Phase 5: performance study.**
- Measure the same matches on the RTL (cycle counts) and on both C
  implementations. Profile time per phase.
- Write `performance.md` (and an HTML version with charts if asked).

*Gate:* the baseline table of section 1 is matched or beaten, or the reason is
documented.

## 5. Architecture to start from

Start from the proven architecture in `references/architecture.md` and improve it;
don't redesign it blind. Its key decisions:

- **Grid memory:** 8 interleaved banks of 40-bit words, 5 × 7-bit cells per word,
  141 M20K per bank. word = ⌊A/5⌋ via (A × 838,861) ≫ 22, which is exact for
  22-bit A. bank = word mod 8. Any 8 consecutive words form one 40-cell window,
  readable in one clock.
- **Row tags with an epoch:** each match increments the epoch, so the grid is
  emptied in one clock. A row is cleared on its first write; on epoch wrap all
  tags are swept. Keep two tag RAM copies so the scorer can check row0 and row0+1
  in the same clock.
- **Offset table:** 2048 × 50 bits, holding {lok, reach, off[23:0], oq[12:0],
  orr[10:0]}. oq and orr come from the reciprocal `inv = ⌊2³²/wstep⌋ + 1` plus one
  correction step, so the scorer needs no divider.
- **Scorer:** 16 lanes; one beam per clock (II = 1), every beam index issued;
  17 stages; no stall inside a group.
- **Shared ports:** the scan store, trig ROM and grid read port are shared
  between BUILD and SEARCH, switched by registered phase flags.
- **Host interfaces:** Avalon-MM registers (read latency 3), a valid/ready scan
  stream, and `irq`.

## 6. Design rules for 300 MHz on the −6 speed grade, from day one

Each rule cost one or more synthesis runs to learn. `references/timing-closure.md`
has the reasons and the run history.

1. **DSP products:** every product has ≥ 3 register stages (input, pipeline,
   output). Two-stage DSPs fail minimum pulse width near 200 MHz. Products wider
   than 27 × 27 need extra stages for the soft adder tree.
2. **ROMs:** never read one M20K twice per clock; keep two single-read copies
   (the sin and cos ROMs). Dual-read M20K tops out near 280 MHz.
3. **Deep M20K cascades** (141 blocks per bank, 62 in the store, 32 per ROM) need
   registered addresses in front and output registers behind.
4. **Force the RAM style:** `ramstyle = "M20K"` on every RAM template and
   `"MLAB"` on small FIFOs and kernel columns. Without it, Quartus put five RAMs
   into registers: 552 k registers, 100 % of ALMs.
5. **Don't block Hyper-Retiming:**
   - register the reset inside the IP and put no `set_false_path` on it;
   - set `SYNCHRONIZATION_REGISTER_CHAIN_LENGTH 1` (single clock, no CDC);
   - set `SAFE_STATE_MACHINE OFF`.
6. **No loop-carried arithmetic in control:** a register whose next value
   depends on itself through a compare or add, such as `if (i + 1 == n)`, is a
   loop retiming cannot pipeline. Use flags computed one step ahead and
   registered ("last", "more", "room"), exactly equivalent to the compare.
7. **Free-running registers:** values that are stable during a match (geometry,
   snapshot fields, poses, per-group cells) go in registers with no enable and
   no reset, loaded continuously from a stable source.
8. **Registered handshakes:** every busy, done or ready that crosses between
   units is registered. Budget ≥ 3 clocks per phase transition; it costs
   almost nothing.
9. **The match controller must not drive wide logic directly from its state
   register.** This was the last open limit of the first implementation. Its
   state fed the enables of 64-bit result registers and counters, and through
   them the readback mux.
   - Decode phase and enable signals into registered one-hot flags.
   - Give the register block free-running copies of the result and counter words.
   - Build the readback mux in ≥ 3 registered stages.
   - Consider several small FSMs (validator, BUILD sequencer, search sequencer,
     result) instead of one 23-state FSM.
10. **Readback timing contract:** a host may read results and counters in the
    clock after `irq`. Every stage you add in front of the readback must still
    deliver final values by then. Check it with a test that reads immediately
    after `irq`.
11. **Hazards and overlap checks:** compute them one clock ahead, register them,
    and avoid subtracting in the compare (precompute window index + 1).

## 7. Verification essentials

Details are in `references/verification.md`.

- **Compare blocks, not only the result.** The C model at trace level 2 emits
  the events; DPI calls from the RTL (inside `` `ifdef CSM_TRACE ``, never
  synthesized) are compared one by one. A mismatch names the first block that
  differs.
- **Suites:**
  - smoke (random, validator errors with recovery, host races, a few drive
    matches);
  - random 5 × 50;
  - big (2,048 beams);
  - drive (8 m / 1 cm, normal and loop);
  - one normal + one loop match per range profile 8–25 m;
  - all 110 drive matches (nightly).
- **Variants:** LANES = 7 and 1 (results must not depend on the lane count, so
  compare by candidate, not by group index), TAG_W = 2 (the epoch wraps every
  3 matches), random initial register and memory values.
- **Profiling hook:** add a simulation-only state-change DPI hook
  (`csm_dpi_state`) early. It gives exact cycles per phase for free.

## 8. Quartus flow and machine limits

- **Flow settings:**
  - device `A5ED065BB32AE6S`, every port except `clk` as a virtual pin;
  - `OPTIMIZATION_MODE "HIGH PERFORMANCE EFFORT"`, `HYPER_RETIMER_FAST_FORWARD ON`;
  - the retiming settings of rule 6.5;
  - SDC: `create_clock -period 3.333` plus `derive_clock_uncertainty`, and nothing else.
- **Script:** `scripts/quartus.sh syn|fit|sta [--seed N] [--reuse]`. A `--reuse`
  run must set the seed again: a reopened project keeps the old one. Check the
  fit report line "Fitter Initial Placement Seed".
- **Reports:** after every fit, read the "Critical Chain Details" in
  `csm_top.fit.retime.rpt` and the fast-forward report. Record the chain in
  `progress.md` next to the result.
- **Placement noise:** placement alone moves Fmax by 7–14 MHz. Judge a change on
  two seeds, never on one.
- **Machine limits:** on a machine with ≤ 16 GB, never run Quartus and a
  Verilator build or a long simulation at the same time. The fitter takes about
  8.5 GB, and a parallel g++ build then fails with "Cannot allocate memory". That
  is an environment failure, not a test failure: rerun the step, and say so when
  you report.
- **Times on an 8-core / 8 GB WSL machine:** synthesis about 12 min, fit plus
  timing analysis about 20 min, full regression about 15–30 min, performance
  study about 25 min.

## 9. Project documents: create them at the start, update them after every phase

| File | Contents | Update when |
|---|---|---|
| `progress.md` | status table (RTL, bit-exact, lint, fit, timing, docs); block table; verification table; synthesis run table (each run: change, ALMs, registers, RAM blocks, DSP, Fmax per seed, slack and TNS, critical chain); measured cycles; bugs found; next steps | after every regression or Quartus run |
| `caveats.md` | A spec issues ([architect]); B validator ranges; C scope; D implementation choices that cost cycles or memory; E verification limits; F synthesis and timing lessons | whenever a decision, deviation, limit or surprise appears |
| `run.md` | prerequisites, quick start, every script with its options, the vector suites, simulation, waveforms, lint, regression, Quartus (and how to read its reports), performance study, troubleshooting table | whenever a script or option changes |
| `guide.md` | for RTL engineers new to the project: what the IP does, documents and models, reading order, number formats, the flow of one match, every RTL file with its C counterpart, interfaces, verification, synthesis | when the architecture or file set changes |
| `performance.md` | (phase 5) setup, overall numbers, per-profile numbers, per-phase profile, reading of the numbers, how to reproduce | after each performance study |

Templates are in `references/docs-templates.md`. Write the documents for a
reader who wasn't there: short sentences, numbers with units, no unexplained
jargon. Report failures as failures, with the output.

## 10. Traps that cost the first implementation time

`references/traps.md` has the full list, with the symptom and the fix for each.
The ones most likely to recur:

1. The C trace hash seeds FNV with `1469598103934665603`: one digit short of the
   standard basis. Copy the model's value, not the textbook one.
2. RAM inference without a forced `ramstyle` puts the grid tables into
   registers (100 % ALMs).
3. A buffer entry read in the same clock it is written returns old data (side
   filter). Write in the decision cycle.
4. A narrow wait counter that wraps while waiting for a handshake misses it,
   and the group is sent twice. Saturate the counter.
5. A smear-skip address of `row·wstep` instead of `row·wstep + col`.
6. Lane-count variants change the group numbering. Compare results by
   candidate.
7. Tests where the C model aborts produce no trace: mark them (`XOFF`).
8. The C `(int32_t)` casts of cell coordinates wrap far poses into the grid; the
   RTL must reproduce the cast.
9. Band thresholds must hold the full `cov_band` width (up to 2⁴⁰); 37 bits was
   too narrow.
10. Host races:
    - config writes in the clock after START must not reach the match;
    - a START during the reset sweep must not be dropped;
    - a START while a scan is half streamed must wait for the scan.
11. The internal reset is registered twice: hold `rst` ≥ 2 clocks and wait
    before the first bus access. The testbench waits 8.
12. Register copies added for timing in front of the readback broke the "read
    right after `irq`" contract: one count short.
13. `quartus.sh --reuse` silently reused the old seed.
14. Two seeds that report identical results to the picosecond are the same
    placement. Find out why before believing them.
15. Verilator: a generate-block name that equals a variable name clashes.
    Rename one.

## 11. Measuring and improving performance

Use `references/performance.md` for the method: C timing on the same inputs
(`csm_vecgen --bench`), RTL cycles per phase from the DPI hook, time = cycles ÷
post-fit Fmax. The known improvement levers, ranked by expected gain:

1. **32 lanes** almost halve the coarse pass. Rows are ⌈positions / lanes⌉
   groups.
2. **Grid build:** pipeline the per-point smear-skip read with the previous
   point's beats. The writer is serialized per point, about 10–15 clocks per
   point on top of its row beats.
3. **Skip beam indices without a return** in scorer sweeps: about 10 % of sweep
   clocks in the drive data.
4. **Pack the idle lanes** of the fine pass (3 of 16 used) and the ANG
   re-scores (1 of 16).
5. **Overlap the next offset table** with the last group of a heading: about 4 %
   of search clocks.

Each lever must keep the results bit-exact, and the full regression must pass
before you claim the gain.

## 12. Reporting

Report status plainly:
- what passes, with the test counts;
- what fails, with the output;
- the Fmax on each seed, not only the best one;
- what is simulated versus measured on hardware.

Never call timing "closed" without non-negative setup slack at 300 MHz on the
reported seed, with hold and minimum pulse width passing too.
