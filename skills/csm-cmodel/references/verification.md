# Verification: proving the reproduction is exact

Three levels, in this order:

1. **Bit-exact against the reference** (`scripts/check_all.sh`): every golden
   vector, every level-1 event, every result and counter register. This is the
   acceptance test, and it needs neither the golden model nor the simulator.
2. **Whole-chain regression** (`ip_equiv`, `ip_eval`): only if you also
   reproduce or modify the driver, the golden model or the simulator. The output
   must equal golden-values.md §7.
3. **Mutation check** of your own tests: when you add a test, break the model
   on purpose once and see the test fail.

## 1. Golden vector files (`assets/golden/*.gvec.gz`)

| File | Tests | Origin | Covers |
|---|---|---|---|
| drive_8m | 7 | `csm_vecgen --drive --first 5 --loops 2` | 8 m profile: 5 normal matches (1–5 refs), 2 loop matches (10 refs) |
| prof_10m … prof_25m | 2 each | `--drive --range R --seq-cell C --seq-window W --first 1 --loops 1` | the envelope's range profiles |
| rand_s1 | 50 | `--random -n 50 --seed 1` | random registers: tiny or odd grids, far poses, asymmetric kernels, kernels above cell_max, every n_expand, penalties on/off, large coefficients, cov_band near 2⁴⁰, negative side-filter thresholds, int32 cell wraps |
| rand_big | 8 | `--random --big -n 8 --seed 7` | 2048-beam scans |
| races | 5 | `--races` | matches on an empty store, writes after START (ignored), split scans, int32 wrap of far cells |
| corners | 8 | `scripts/gen_corners.c` | rules the drive data never hits (traps.md †) |
| kf_guess | 24 configs (7,200 decisions, 600 pose guesses) | `scripts/gen_corners.c --kf` | keyframe test (every `>=` boundary, warm-up, ref_on_final, no-rule stage) and pose guess |

Validator error tests (the model FATALs) are not included. A FATAL is the
expected behaviour of the C model for those inputs; the RTL turns them into
error codes.

The files are the CSM RTL vector format, filtered to level-1 events (PT,
per-point KEPT and GROUP lines removed). Line types:

| Line | Meaning for the checker |
|---|---|
| `LANES n` | create the model with `lanes = n` and the RTL generics |
| `W addr data` | register write (map in driver-and-config.md §8) |
| `W 0002 1` | START: run `s2dip_cmd_match` with the CMD and reference list written before it |
| `W 0002 2` | SET_POSE |
| `S slot x y th n` + `D` lines | `s2dip_cmd_store_scan` (n hex codes) |
| `T name` | test start |
| `X line` | expected level-1 trace line, in order (MATCH excluded) |
| `WAIT` | end of the command; writes between START and WAIT are ignored |
| `R addr value mask` / `RL ...` | expected result or counter register |
| `KFCFG`, `KF`, `PG` | keyframe configuration, decision, pose guess (format in `s2dip_check.c`) |

## 2. Running the acceptance test

```
scripts/check_all.sh <model_dir>      # <model_dir>/ip/*.c and ip/s2dip.h (or libs2dip.a)
```

Expected output (about 2 s):

```
trig table           ok (e792cb1d1c3a4695)
corners              ok   (8 tests, 0 failed, 462 checks)
drive_8m             ok   (7 tests, 0 failed, 610 checks)
kf_guess             ok   (24 tests, 0 failed, 7800 checks)
prof_10m             ok   (2 tests, 0 failed, 166 checks)
prof_12m             ok   (2 tests, 0 failed, 168 checks)
prof_16m             ok   (2 tests, 0 failed, 166 checks)
prof_20m             ok   (2 tests, 0 failed, 166 checks)
prof_25m             ok   (2 tests, 0 failed, 166 checks)
races                ok   (5 tests, 0 failed, 309 checks)
rand_big             ok   (8 tests, 0 failed, 467 checks)
rand_s1              ok   (50 tests, 0 failed, 2857 checks)
PASS: bit-exact on every golden vector
```

Single file, with every test listed: `zcat assets/golden/drive_8m.gvec.gz | ./s2dip_check -v`.
On a failure the checker prints the first differing event with the expected and
the produced line. Debug in block order:

| First wrong line | Look at |
|---|---|
| `POINTS ... hash` | trig, beam_angle, range_cells, pose_cells, point rounding |
| `KEPT n=` | side filter |
| `GRID hash` | grid geometry, grid writer, kernel, smear skip, row tags |
| `OFFSETS` | offset_gen (local points, rotation rounding, flattening with wstep) |
| `PASS` | scorer (lane crossing, tags, bounds), penalty, reducer, div_round |
| `MOMENTS_POS` / `MOMENTS_ANG` | table, band, shifts, centre and cell |
| `RESULT` | cell_to_pose rounding, int32 adds |
| register R lines only | counters (what counts, when they reset), FLAGS packing, int64 truncation of the 128-bit sums |

To see level-2 detail, run the reference model and your model with
`s2dip_trace(ip, f, 2)` on the same inputs and `diff` the outputs; the first
`PT`, `KEPT` or `GROUP` line that differs pinpoints the beam or the lane.

## 3. Regenerating golden vectors (only from the reference model)

From `csm_rtl/` (needs the reference model, golden model and simulator built;
`scripts/gen_vectors.sh` builds `build/tools/csm_vecgen` and holds every command):

```
scripts/gen_vectors.sh drive profiles random big races     # writes build/vec/*.vec
for f in drive_8m prof_10m prof_12m prof_16m prof_20m prof_25m rand_s1 rand_big races; do
  grep -v -E '^X (PT |KEPT [0-9]|GROUP )' build/vec/$f.vec | gzip -9 > <skill>/assets/golden/$f.gvec.gz
done
```

The underlying calls: `csm_vecgen -o F --drive --first 5 --loops 2` (drive_8m),
`--drive --range 12 --seq-cell 0.015 --seq-window 0.48 --first 1 --loops 1`
(prof_12m; see driver-and-config.md §7 for the others), `--random -n 50 --seed 1`,
`--random --big -n 8 --seed 7`, `--races`.

Corners and keyframe vectors:

```
cc -O2 -std=c99 -D_POSIX_C_SOURCE=200809L -I<ref>/ip scripts/gen_corners.c <ref>/libs2dip.a -lm -o gen_corners
./gen_corners | gzip -9 > assets/golden/corners.gvec.gz
./gen_corners --kf | gzip -9 > assets/golden/kf_guess.gvec.gz
```

Never generate golden files with the model under test (traps.md D2).

## 4. Mutation check (proof that the tests can fail)

The skill was validated this way. The reference model was copied, one rule was
changed, and `check_all.sh` was run on the copy:

| Mutation | Failed tests |
|---|---|
| trig index truncated instead of rounded | all |
| `div_round` half up instead of half away from zero | 58 |
| kernel transposed | 53 |
| no smear skip | 47 |
| side filter `ss > 0` | 1 (corners) |
| angle penalty floor shift instead of `rsr` | 2 (corners) |
| cov_band `<=` instead of `<` | 1 (corners) |
| keyframe time / distance / heading `>` instead of `>=` | 4 / 10 / 12 (kf_guess) |
| keyframe warm-up `<=` | 7 |
| keyframe reference always moves | 8 |
| "all" of a stage with no rule passes | 2 |
| pose guess floor instead of `rsr` | all of kf_guess |
| penalty also applied when sum = 0 | 0: equivalent (score is 0 either way) |
| row tag of `idx / wstep` instead of the carried row | 0: equivalent for every index that is read |

When you add a rule or change one, add a directed case to `gen_corners.c`, put
the old behaviour back once, and confirm that the case fails.

## 5. Whole-chain regression (golden model + simulator + driver + IP model)

In `slam2d_cmodel/`:

```
make                         # -std=c99 -O2; no -ffast-math, no -march flags
./ip_equiv                   # 5 configurations x 110 matches: 0 differ
./ip_eval --only PROPOSED --only B0
```

Compare with golden-values.md §7 exactly: difference counts, mm and mrad values,
bit widths, memory and operation counts. A difference with a passing
`check_all.sh` points to the driver, the golden model, the simulator, or the
floating-point build. It does not point to the IP model.

## 6. What the checks do not cover

- The validator (the C model FATALs instead).
- Epoch wrap after 2³² matches (only by reading the code: clear tags, epoch = 1).
- `lanes` other than 16 against the golden files. The final results do not
  depend on lanes, but the GROUP lines and the groups/lanes_used/wide_reads
  counters do (RL lines). Run `ip_equiv` for 1, 7 and 32 lanes.
- Other trig_bits, cell_bits, score_frac_bits and moment settings: covered only
  by `ip_equiv` (fine formats, 4-bit cells) and `ip_eval` (all variants).
