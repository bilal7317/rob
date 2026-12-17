---
name: csm-cmodel
description: Reproduce, port, extend or audit the bit-accurate C reference model of the CSM (correlative scan matching) FPGA IP, `s2dip` in slam2d_cmodel/ip, together with its host driver, register values, RTL configuration and golden test vectors, so that its results are bit-identical to the model the CSM RTL is verified against. Use this skill whenever someone wants to rebuild the CSM C model, write it in another language, change a number format or a register, derive register values for a new range profile, generate or check test vectors for the CSM RTL, or explain what the reference computes. Also use it when the conversation mentions s2dip, ip_drv, csm_vecgen, golden vectors, bit-exactness of the scan matcher, or SLAM Toolbox scan matching in fixed point, even if the user does not say "C model".
---

# CSM IP reference model (C), reproduced exactly

The C IP model is the specification of the CSM RTL. The RTL is checked against
it bit for bit, event by event. A reproduction that is "almost" right is wrong:
one rounding rule off moves a pose by one cell in a few matches, and the RTL
built from it no longer matches the agreed reference.

This skill gives:
- every rule of the model (references/algorithms.md);
- how the host turns SLAM parameters into the exact register values the RTL
  uses (references/driver-and-config.md);
- the expected numbers (references/golden-values.md);
- an automatic bit-exact acceptance test that needs nothing but the model under
  test (`scripts/check_all.sh` with `assets/golden/`).

## 1. What the model is

Two reference levels:

```
SLAM Toolbox 2.8.5 ──(function by function, double)──> golden model  src/, include/
                                                          │  judged by accuracy over whole drives (ip_eval)
                                                          ▼  never match by match: near-ties (IP_MODEL.md §5)
                         integer, register-driven ──>  IP model  ip/  (s2dip)   ◄── this skill
                                                          │  bit for bit, event by event
                                                          ▼
                                                     CSM RTL (csm_rtl/)
```

The IP model:
- is integer only;
- has one C module per RTL module (scan filter, keyframe test, pose guess, trig
  ROM, scan store, point_gen, side_filter, grid_writer, grid_mem, offset_gen,
  cand_gen, scorer, penalty, reducer, moments, match controller);
- is configured by generics (fixed at creation) and registers (two match sets:
  0 normal, 1 loop).

The host driver (`tb/ip_drv.c`) computes the register values and finishes the
covariance in double precision. The RTL implements the matcher (BUILD →
LOCAL → COARSE → [EXPAND] → [FINE] → RESULT). The keyframe test and the pose
guess are in the model but run on the host in the current RTL.

## 2. Sources, in order of authority

1. **The reference code** `slam2d_cmodel/slam2d_cmodel/ip/*.{c,h}` and
   `tb/ip_drv.c`, and **the golden vectors** in `assets/golden/` made from it. If
   anything in this skill disagrees with them, they win. Report the
   disagreement.
2. This skill's references: algorithms.md (behaviour), driver-and-config.md
   (registers, generics, wire format, host finish), formats-and-api.md (formats,
   public API), golden-values.md (numbers).
3. `docs/IP_MODEL.md` (format choices and the tests behind them),
   `docs/IP_RTL.md` (module ↔ RTL mapping, trace format),
   `CSM_Agilex5E_Operating_Envelope.md` (profiles, memory budget). IP_MODEL.md
   §4 uses some stale names (traps.md D7).

If you have the reference code, read it alongside algorithms.md; the two say
the same thing. If you do not, algorithms.md and driver-and-config.md are
complete enough to rebuild it, and `check_all.sh` tells you whether you did.

## 3. Rules that are not negotiable

1. **Integers only in the IP model.** Floating point appears only in the trig
   table built at creation, in the driver, and in the host finish. Keep the
   model's widths: int64 coordinates, `__int128` products and moment sums.
2. **Rounding exactly as written.** Use `rsr` (add half, arithmetic shift: half
   towards +∞) for fixed point, and `div_round` (half away from zero) for tie
   means. Floor shifts where the model has a bare `>>`. Two's-complement wrap on
   every `(int32_t)` cast. uint32 modulo arithmetic for angles.
3. **Order of work as written.** Points in scan order, references in list order,
   kernel rows top to bottom. The side filter drops the last pending segment.
   Lanes run on across row ends (flattened index, row tag of the row it lands
   in). Exact ties only, `best` starting at −1.
4. **Odd rules are the specification.** Keep them, and record any question as
   **[architect]** in `caveats.md`:
   - FNV basis 1469598103934665603 (one digit short of the standard);
   - lane row crossing;
   - dropped pending points;
   - `int32` wraps of far cells;
   - store length taken from set 0;
   - `new_slot` not range-checked.
5. **Keep the public API and the trace format** (`ip/s2dip.h`, every printf
   format). The checker, `csm_vecgen` and the RTL testbench depend on them.
6. **The golden vectors come only from the reference.** Never regenerate them
   with the model under test. After a deliberate model change, regenerate them
   from the changed reference, and record the change (§8).
7. **Build:** `-O2 -std=c99 -D_POSIX_C_SOURCE=200809L`. No `-ffast-math`, no
   FMA contraction, no `-march=native` for the golden or driver code.
   GCC/Clang (`__int128`, arithmetic `>>` on negatives).

## 4. Workflow with gates

Do the phases in order; each gate is a command that must pass.

| Phase | Work | Gate |
|---|---|---|
| 0. Set up | Read algorithms.md §1–3, formats-and-api.md, traps.md. Build `scripts/s2dip_check.c` against the **reference** model and run `scripts/check_all.sh <ref>`, to prove the harness works on your machine. Create `progress.md`, `caveats.md`, `run.md` (§9). | reference passes all files; trig hash `e792cb1d1c3a4695` |
| 1. Skeleton | `s2dip.h` as given; creation and generics checks; helpers `rsr`, `div_round`; trig unit; conversions; trace and hash functions; counters | `s2dip_check --trig` hash matches |
| 2. Host commands | scan filter, store, set_pose, keyframe test, pose guess | `kf_guess` passes |
| 3. Grid builder | grid_begin and row tags, point_gen, side_filter, grid_writer, grid_hash | every POINTS, KEPT and GRID line of drive_8m matches (the first failure is then at OFFSETS or later) |
| 4. Search | offset_gen, pass_run (cand_gen, scorer, penalty, reducer), moments_pos, moments_ang, result, expansion loop | all golden files pass: `check_all.sh` prints PASS |
| 5. Driver (if in scope) | `build_cfg`, `ip_drv_init`, wire conversions, raw codes, host finish | your registers equal golden-values.md §2 for every profile; host finish equals §6 |
| 6. Whole chain (if the golden model or simulator is in scope) | `make`, `ip_equiv`, `ip_eval --only PROPOSED --only B0` | output equals golden-values.md §7 |
| 7. Hand-off | Fill progress.md (results of every gate), caveats.md, run.md | a reader can rerun every gate from run.md |

On a failure, read verification.md §2 (first wrong line → block to look at),
and diff level-2 traces against the reference.

## 5. The configuration the RTL uses (memorise these)

- **Generics** (`rtl_params`): max_beams 2048, n_slots 31, max_grid_side 1693,
  max_axis 81, lanes 16, range_bits 16, cell_bits 7, trig_bits 16,
  score_frac_bits 8, smear_skip 1, mom_score_shift 8, mom_pos_frac 4,
  mom_ang_shift 12.
- **Wire:** pose 0.1 mm int32, heading uint32 (2³² per turn), range 1 mm
  uint16 with 0xFFFF = no return, time in µs.
- **Profiles** (driver-and-config.md §7):
  - 8 m (default): normal 1 cm cells, 0.5 m window, 41 × 41 kernel, grid
    1693 × 1696, 26 × 26 × 21 coarse + 3 × 3 × 11 fine; loop 5 cm cells, 8 m
    window, 3 × 3 kernel, 81 × 81 × 21.
  - 10/12/16/20/25 m with 1.25/1.5/2/2.5/3.125 cm cells.
- **Key register values, 8 m set 0:** roi 1651, kernel_half 20, cell_max 100,
  coarse start −25 cells, step 2, ang_start 0xf1c7cc47, ang_step 0x016c052c;
  zero_score 36, cov_band 3,686,400, dist_coef_q48 85,899, ang_coef_q48 258,726;
  min penalties 16384 / 29491 (Q15). Full tables: golden-values.md §2.
- **Reference result,** 8 m drive match 1: `RESULT x=25331 y=17503 th=0011a941
  best=30733228 best_coarse=30686638`, with 1,387,125 wide reads and 14,295
  lanes used.

## 6. Top traps (full list: references/traps.md)

1. Rounding: `rsr` vs truncation, `div_round` half away from zero; arithmetic
   shifts on negatives.
2. `(int32_t)` wraps and uint32 angle arithmetic (far poses, ±180°).
3. Side filter: `ss` from the old turn point; release all but the turn point;
   `ss >= 0`; drop the tail.
4. Grid writer: in-grid test against `roi_side`; the smear skip skips the
   blur too; kernel layout `[(i+h) + ks·(j+h)]`; scan order.
5. Scorer: lanes cross row ends (flattened index, the row tag of the landing
   row); bounds 0 ≤ idx < size; one wide read per valid beam per group.
6. Penalty: distance from the pass centre; skipped for sum 0; angle `du` =
   `rsr(rel, 8)`; i128 products; floor `>> 48`, `>> 30`.
7. Reducer and moments: table only in coarse and expansion passes, cleared each
   pass; band test `<` on the unshifted score; no penalty in the angular
   moments; angular moments at the fine best cell.
8. Driver: IEEE double expressions exactly; `long double` for `beam_inc_q32`;
   `range_threshold` from the profile; codes clamp to 0xFFFE.
9. Comparing with the golden SLAM model match by match: it cannot work. Use
   ip_eval statistics for accuracy and golden vectors for exactness.

## 7. Verification (references/verification.md)

- `scripts/check_all.sh <model_dir>`: about 2 s; the trig hash plus 11 files:
  88 matches, 24 keyframe configurations (7,200 decisions), 600 pose guesses,
  13,337 checks.
- The suite was itself checked by mutation: each changed rounding or comparison
  rule makes at least one file fail (verification.md §4). The drive and random
  vectors miss three matcher rules: side filter `ss == 0`, the angle-penalty
  half, and the cov_band edge. `corners` exists for those, and `kf_guess` for
  the keyframe boundaries.
- If you add a rule, add a directed case to `scripts/gen_corners.c`, generate it
  with the reference, and prove that it fails on the old behaviour.

## 8. Changing the model (new format, new register, improvement)

The model is the RTL specification, so a change is a specification change:
1. Write the reason, the old and new rule, and the expected effect in
   `caveats.md`, marked [architect] until it is approved.
2. Prove the effect on accuracy with `ip_eval` (shadow and `--closed` over
   several seeds; single drives vary by 15 to 34 mm, so only averages count).
   Compare with IP_MODEL.md §6.
3. Keep the previous version, and show bit-identity where the change should be
   neutral (the `ip_equiv` method: old model against new, every output field).
4. Regenerate the golden vectors from the new reference (verification.md §3),
   update golden-values.md, and tell the RTL owner: the RTL regression must be
   rerun.

## 9. Project documents to keep

Create them in phase 0 and update them after every gate. Write for an engineer
who was not there: short sentences, numbers with units, failures reported plainly.

- **progress.md:** status table (phase, gate, result, date); every
  `check_all.sh` result (paste the summary); differences found and fixed, as
  symptom → cause → fix → test that covers it; register-table comparison per
  profile; ip_equiv/ip_eval results if run; next steps.
- **caveats.md:** odd rules kept on purpose (rule 4 above), with an
  [architect] question each; deviations from the reference (should be none);
  platform notes (compiler, libm, trig hash); what the checks do not cover
  (verification.md §6); open points from IP_MODEL.md §7.
- **run.md:** prerequisites (gcc version, make, python3); build commands; how
  to run `check_all.sh`, a single file with `-v`, level-2 trace diffs; how to
  regenerate vectors (reference only); ip_equiv and ip_eval; troubleshooting
  table (first wrong line → block).

## 10. Reference files

| File | Read when |
|---|---|
| references/algorithms.md | writing or reviewing any module (normative, with code) |
| references/driver-and-config.md | register values, generics, wire format, profiles, host finish, register map |
| references/formats-and-api.md | number formats, rounding vocabulary, `s2dip.h` verbatim, module structure, build flags |
| references/golden-values.md | checking numbers by eye: trig, registers per profile, results, counters, corners, ip_eval output |
| references/verification.md | running and extending the checks; regenerating vectors; mutation results |
| references/traps.md | before coding, and before declaring done |
| scripts/check_all.sh, s2dip_check.c | the acceptance test |
| scripts/gen_corners.c | directed corner and keyframe cases (run with the reference) |
| scripts/extract_golden.py | decode a golden file into register and result tables |
| assets/golden/*.gvec.gz | the golden vectors |
