# Traps: how a reproduction drifts from the reference without anyone noticing

Each item lists the symptom and the cause. The marked items (†) are silent on the
drive data: only the corner vectors or a mutation catch them. Read this list
before writing code, and again before you declare the model done.

## A. Arithmetic

| # | Trap | Symptom | Rule |
|---|---|---|---|
| A1 | `rsr` written as truncation, or as round-half-to-even | positions and offsets off by one cell; GRID or OFFSETS hash differs | add 2^(s−1), then arithmetic shift right |
| A2 † | `div_round` written as `rsr`-style (half up) or as floor | heading mean of exact ties off by 1 count | half away from zero: `−((−a + b/2)/b)` for a < 0 |
| A3 | logical (unsigned) shift on negative values | large errors on negative coordinates | `i128 >>` must be arithmetic |
| A4 | 64-bit products where the model uses `__int128` | wrong results on large coordinates, cov sums, penalty products | `(i128)` on every product the model widens: range × trig, rotation, penalty, moments, side-filter cross product |
| A5 | no wrap on `(int32_t)` casts (saturate, throw, or a wider type) | far-pose tests differ (`wrap_int32_cells`, random) | two's-complement wrap: grid_writer gx/gy, pass_run gx0/gy, result pose, pose guess |
| A6 | angles in a signed type, or modulo done by hand | mth near ±180° differs | `uint32` arithmetic modulo 2³²; `(int32_t)` only where the model writes it (rel, th − mth, heading difference) |
| A7 † | angle penalty `du` with a floor shift instead of `rsr(rel, 8)` | best changes on ...0x80 angles | `rsr((int32_t)rel, 8)` |
| A8 | penalty shift by 30 on a 64-bit product | overflow at large scores | `((i128)score * pd * pa) >> 30` |
| A9 | `beam_angle` rounded instead of truncated | PT and POINTS hash differ | `(u128)i * beam_inc_q32 >> 32`, no rounding |
| A10 | trig index without the half-step add | almost every match differs | `(a + 2^(31−bits)) >> (32 − bits)`, uint32 add |

## B. Algorithm details

| # | Trap | Symptom | Rule |
|---|---|---|---|
| B1 | side filter releases the last pending segment at the end of the scan | KEPT n too large | pending points at the end are dropped |
| B2 † | side filter `ss > 0` instead of `ss >= 0` | collinear test differs | `>=` keeps |
| B3 | side filter cross product with the new turn point | KEPT differs | compute `ss` with the old turn point (fx, fy), then update it |
| B4 | side filter releases the turn point itself | KEPT differs | release `pend[0 .. n_pend−2]`, keep p as `pend[0]` |
| B5 | grid writer: in-grid test against `width` instead of `roi_side` | GRID differs near the border | `0 ≤ gx < roi_side` |
| B6 | smear skip only skips the hit, not the blur | GRID, cells_set, rows_rmw differ | skip the whole point |
| B7 | kernel transposed | GRID differs on asymmetric kernels | `kernel[(i+h) + ks·(j+h)]`, i = x |
| B8 | points written in a different order (e.g. sorted) | GRID differs where the blur skip interacts | scan order, reference after reference |
| B9 | scorer clips a lane at the end of its row | scores differ near the grid's right edge | flattened index; the tag of the row the index falls in |
| B10 | scorer reads stale cells of a row with an old tag | scores differ in the second match | gate every read by `row_tag[rw] == epoch` |
| B11 | grid cleared per match instead of row tags, with a different `rows_cleared` | counters differ | clear a row on its first write in the epoch; count it |
| B12 | distance penalty from the absolute position instead of the offset from the centre | fine pass scores differ | `ex`, `ey` relative to the pass centre |
| B13 | penalty in the angular moments | MOMENTS_ANG differs | no penalty there |
| B14 † | cov_band with `<=` | MOMENTS differ on edge scores | `v < best − cov_band` drops; the band uses the unshifted score |
| B15 | `mom_score_shift` before the band test | MOMENTS differ | band test first, then shift |
| B16 | reducer table filled during the fine pass, or not cleared per expansion | MOMENTS_POS differ | `fill_table` = 1 only for coarse and expansions; `memset` at every pass start |
| B17 | heading mean done circularly (atan2) | mth differs | linear mean of signed `rel` |
| B18 | ties with a tolerance | ties and mean differ | exact equality only |
| B19 | `best` starting at 0 | empty grids give 0 ties | `best = −1` |
| B20 | expansion loop that stops on `<` or runs the fine pass on each | n_expand_used differs | `po.best <= zero_score` re-tested before each expansion |
| B21 | angular moments centred on the coarse pose instead of the fine best cell | MOMENTS_ANG differs | cell from the fine `mx`, `my`; angles around the fine centre; `du` relative to the fine `mth` |
| B22 | store length from the match set in use | short or long scans in set 1 tests | `regs.match[0].n_beams` |

## C. Driver and configuration

| # | Trap | Symptom | Rule |
|---|---|---|---|
| C1 | registers computed in float, or rounded differently | roi_side, kernel or coefficients off by one | IEEE double, `llround`/`s2d_round` half away from zero; compare with golden-values.md §2 |
| C2 | `beam_inc_q32` in double | off by a few counts → PT differs | `long double`, × 2⁶⁴ |
| C3 | the RTL generics replaced by the SLAM-model generics (or the reverse) | memory sizes, FATALs, `full` and scores differ | RTL: 2048 / 31 / 1693 / 81 / 16 / 16 / 7 / 16 / 8 / 1 / 8 / 4 / 12 |
| C4 | wire format changed (pose 1 mm, 16-bit heading, ...) | 29 to 100 % of matches move | 0.1 mm, 32-bit heading, 1 mm ranges in 16 bits |
| C5 | range codes that round to `none` | beams lost at the far limit | clamp to `none − 1` |
| C6 | laser `range_threshold` left at 25 m for the 8 m profile | roi 5093 → profile rejected | set it from the profile |
| C7 | scan pose = robot pose instead of sensor pose | breaks when the laser offset is not zero | `s2d_scan_sensor_pose` |
| C8 | `-ffast-math`, `-ffp-contract=fast`, or a GNU dialect with FMA contraction | golden-model and driver doubles change | `-std=c99` (fp-contract off), no fast-math; check ip_eval |

## D. Process

| # | Trap | Rule |
|---|---|---|
| D1 | comparing the IP model with the golden model match by match | not possible: near-ties (IP_MODEL.md §5). Judge accuracy by ip_eval statistics; judge the reproduction by bit-exact vectors |
| D2 | regenerating the golden vectors with the reproduction | never: the reproduction is checked against vectors from the reference. Only regenerate after a deliberate, documented change |
| D3 | "fixing" an odd rule (FNV basis, row crossing, dropped pending points, `(int32_t)` wraps) | these are the specification. Record the question as [architect] in caveats.md; keep the behaviour |
| D4 | trusting a passing drive run | the drive data never hits several rules (†). Run every golden file, including corners and kf_guess |
| D5 | changing the trace format | the testbench compares text. Keep every printf format |
| D6 | counters compared without a reset | `pending_max` is a running max; reset the counters before each match, as the RTL does |
| D7 | following the stale names in IP_MODEL.md §4 (`s2dip_cfg`, `s2dip_kf_cfg`, `tie_tol`, a best-pose store mode, a heading-mean mode) | those belong to the earlier flat model (`tb/s2dip_v1.*`). `ip/s2dip.h` wins: there is no tie tolerance and no mode generic |
| D8 | a model change without the RTL in step | a change in the model is a change in the RTL specification: new golden vectors, RTL regression, both documented |
