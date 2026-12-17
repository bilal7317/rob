# Verification method

The RTL is checked against the C IP model bit for bit, event by event. It is not
checked against SLAM Toolbox: accuracy against the golden model is the C model's
job (IP_MODEL.md §5–6).

## 1. Flow

```
tools/csm_vecgen ──runs──> C IP model (trace level 2)
       │ host program            │ expected events + registers + counters
       ▼                         ▼
  build/vec/*.vec ─────────> tb/tb_csm.cpp (Verilator) ──drives──> rtl/csm_top
                                  ▲                                   │
                                  └──── DPI events (CSM_TRACE) ───────┘
```

## 2. Vector file format (plain text, one directive per line)

| Line | Meaning |
|---|---|
| `LANES n` | lane count the model ran with |
| `W addr data` | register write (32-bit, word address) |
| `S slot x y th n` then `D c0 c1 …` | a scan on the stream: n hex range codes |
| `T name` | start of a test case (a match) |
| `X <trace line>` | expected model event |
| `XOFF` | no trace expectations (the model aborts: error tests) |
| `WAIT` | wait for `irq` |
| `R addr value mask` | register check |
| `RL addr value mask` | as R, only when the RTL lane count equals `LANES` |
| `RESET_NOWAIT` | reset without waiting for the reset sweeps |
| `SPLIT k` / `SREST` | stream only k beats of the next scan; stream the rest later |
| `TICKS n` | idle clocks |

The vector files are cumulative: registers and stored scans carry over between
tests.

## 3. Events (C trace line → RTL DPI call → block it checks)

| Event | Checks |
|---|---|
| `PT slot beam x y`, `POINTS n hash` | csm_point_gen |
| `KEPT beam x y`, `KEPT n hash` | csm_side_filter |
| `GRID hash` | csm_grid_writer + csm_grid_mem (simulation-only shadow of every write) |
| `OFFSETS th hash` | csm_offset_gen |
| `GROUP a yi xi0 n scores…` | csm_scorer + csm_pen |
| `PASS n_ang best mx my mth ties` | reducer + divider |
| `MOMENTS_POS …`, `MOMENTS_ANG …` | csm_mom_pos, ANG mode |
| `RESULT x y th best best_coarse` | result |

Hashes are 64-bit FNV-1a in form but use the **C model's seed
1469598103934665603** (one digit short of the standard basis). Every expected
event must be produced by the end of the test.

## 4. Testbench rules

- **Reset:** hold `rst` 10 clocks, release, wait 8 clocks (the IP registers its
  reset twice), poll STATUS.init_busy, then check the ID register.
- **Register reads:** wait for `readdatavalid` (latency 3).
- **Lane variants:** when the vector's LANES differs from the RTL's, compare
  GROUP scores by candidate (a, yi, xi), not by group index, and skip `RL` lines.
- **Error tests:** the model emits no trace; use `XOFF`.
- **On mismatch:** print the first 8 differences with the RTL and model values.
- **Options:** `--wave f.fst`, `--debug` (prints group and lane events),
  `--rand-reset` (random initial state), `--quiet`, `--stop`.
- **Profiling:** with `CSM_PROF=1`, print `PROF name total_cycles
  cycles_per_state[…]`, fed by a simulation-only `csm_dpi_state` hook on every
  state change of the match controller. The sum over the non-IDLE states must
  equal PC_CYCLES.

## 5. Suites (scripts/gen_vectors.sh, scripts/regress.sh)

| Suite | Content | Notes |
|---|---|---|
| smoke | 30 random matches, every validator error + recovery, host races, 2 normal + 1 loop drive match | `regress.sh quick` |
| random | 5 seeds × 50 random matches: random register sets, tiny or odd grids, far poses, kernels above cell_max, every expansion count, penalties on/off, coefficients up to 2³²−1, cov_band near 2⁴⁰ | |
| big | random matches with 2,048-beam scans | |
| errors | each error code, then a good match | |
| races | START during the reset sweep / mid-scan, config writes right after START, int32 wrap of far cells | |
| drive | 5 normal + 2 loop matches, 8 m / 1 cm (1693 × 1696 grid, 41 × 41 kernel, 1,440 beams) | |
| profiles | one normal + one loop match per range profile 10–25 m | |
| drive_all | all 110 drive matches | nightly |
| variants | LANES = 7 (with regenerated lane-dependent counters) and 1; TAG_W = 2; `--rand-reset` | `regress.sh full` |

`regress.sh full` passed with about 590 tests. Run it after every RTL change,
before the next Quartus run. Speed is about 0.5 M clocks/s: a normal match takes
about 4 s, a loop match about 30 s.

## 6. Review and mutation checks

Early in phase 3, run an independent module-by-module review against the C
functions and the envelope, with an adversarial check of each finding. The first
implementation found six real defects this way:
1. a missing `(int32_t)` cast in the side filter's in-grid test;
2. a 37-bit cov_band threshold in ANG mode, too narrow;
3. config writes in the clock after START reached the match;
4. a START during the reset sweep was dropped;
5. a START mid-scan used a half-written slot;
6. the reference-list readback returned the wrong index.

For each defect: add a directed or random test, put the old code back once, and
confirm the new test fails on it.

## 7. Known limits to state in caveats.md

- The data is the C model's simulated room only. The envelope also asks for
  recorded indoor and industrial datasets: they need a log export and a vector
  mode that reads it.
- Values close to the validated bounds are covered by width proofs and partly by
  random tests.
- Handshake behaviour under back-pressure is checked indirectly, through random
  tests with tiny scans.
