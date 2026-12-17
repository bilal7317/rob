# Formats and public API

## 1. Number formats (RTL configuration)

| Value | Format | Range / width measured on the drive | Notes |
|---|---|---|---|
| Pose x, y | int32 counts of 0.1 mm (`pose_lsb` = 1e-4 m) | ±214 km | int32 adds wrap |
| Pose heading, all angles | uint32 binary angle, 2³² = one turn | — | modulo 2³²; `(int32_t)` gives the signed difference |
| Range | uint16 counts of 1 mm; 0xFFFF = no return | 0 to 65.534 m | `range_bits` = 16 |
| Time | uint64 microseconds | — | keyframe test only |
| Point and candidate coordinates | int64, Q16 cells, relative to the new scan | points 28 bits signed, candidates 24 | |
| sin, cos | int32 Q30, table of 2¹⁶ entries per turn | ±2³⁰ | |
| Grid cell | uint8 holding 0 to cell_max (100 at 7 bits) | 7 bits | |
| Offset (flattened) | int64 `ox + oy·wstep` | ox, oy 12 bits signed each | the RTL stores 24-bit signed + valid |
| Raw sum | int64 | 18 bits (1440 × 100 = 144,000; 2048 × 127 max) | |
| Score | `sum << 8`, then × pd × pa >> 30 | 26 bits | |
| Penalty | Q15, 1.0 = 32768 | 0 to 32768 | |
| Coefficients | `dist_coef_q48`, `ang_coef_q48`: int64, Q48 scale | 85,899 … 2,147,484 in the profiles | |
| Moment sums | i128 in the model | position 37 bits, angle 43 bits | registers return the low 64 bits |
| `full` | `(n_beams · cell_max) << score_frac_bits` | 36,864,000 at 1440 beams | |

Widths come from `s2dip_seen` after the drive (`ip_eval`'s "Largest values seen"
table). Keep the model's 64- and 128-bit intermediates; never narrow them in the
model. Narrowing is an RTL decision, backed by a width proof.

## 2. Rounding vocabulary

| Name | Definition | Used for |
|---|---|---|
| `rsr(v, s)` | `(v + 2^(s−1)) >> s`, arithmetic shift: half towards +∞ | every fixed-point product and conversion |
| `div_round(a, b)` | half away from zero | means of ties (x, y, heading) |
| `llround`, `s2d_round` | half away from zero, on doubles | driver only |
| `>> 48`, `>> 30` without rounding | floor | penalty, beam angle (`>> 32`), score scaling |

## 3. Public API (`ip/s2dip.h`): keep it exactly

The golden checker and the RTL vector generator compile against this header.
Keep the names, types, field order, constants and function signatures. Internals
(`s2dip_priv.h`) may be organised differently, as long as the behaviour in
algorithms.md is exact. A reproduction that also keeps the module structure
of `s2dip_priv.h` stays one-to-one with the RTL modules, which is the reason
the model exists (IP_RTL.md §1).

```c
/*
 * s2dip.h - SLAM 2D IP: bit-accurate reference model of the FPGA IP,
 * written in the same structure as the RTL.
 *
 * Structure
 *   - Generics (s2dip_params) are fixed when the IP is created. All memories
 *     are sized then; nothing is allocated while the IP runs.
 *   - Registers (s2dip_regs) are written by the host.
 *   - The host drives the IP with commands (s2dip_cmd_*), as it would
 *     through the register interface and the HSB link.
 *   - Inside, each RTL module is one C module with its own memories, and
 *     modules pass data through streams (see s2dip_priv.h and docs/IP_RTL.md).
 *
 * Formats
 *   length    pose x, y   int32 counts; the host sets the count size (0.1 mm)
 *             range       unsigned code of range_bits bits; all ones = no return
 *   angle     binary angle, uint32, 2^32 counts = one turn
 *   time      uint64, microseconds
 *   cells     signed, S2DIP_CF fraction bits, relative to the new scan
 *   sin, cos  S2DIP_TQ fraction bits, from a table
 *   penalty   S2DIP_PQ fraction bits (1.0 = 32768)
 *   score     raw sum of cell values, shifted left by score_frac_bits
 */
#ifndef S2DIP_H
#define S2DIP_H

#include <stdint.h>
#include <stdio.h>

#ifdef __cplusplus
extern "C" {
#endif

__extension__ typedef __int128 s2dip_i128;

#define S2DIP_CF 16
#define S2DIP_TQ 30
#define S2DIP_PQ 15
#define S2DIP_MAX_KERNEL 41
#define S2DIP_MAX_EXPAND 4
#define S2DIP_MATCH_SETS 2   /* register sets: 0 normal match, 1 loop match */
#define S2DIP_MAX_LANES 64

typedef uint32_t s2dip_angle;
typedef struct { int32_t x, y; s2dip_angle th; } s2dip_pose;

/* ---------------------------------------------------------------------
 * Generics: fixed when the IP is created (RTL parameters)
 * --------------------------------------------------------------------- */
typedef struct {
  int max_beams;          /* beams per scan */
  int n_slots;            /* scan store: scans held on chip */
  int max_grid_side;      /* matching grid cells per side, with border */
  int max_axis;           /* positions per axis in one pass */
  int lanes;              /* candidates scored with one grid read (1 to 64) */
  int range_bits;         /* bits of a range code */
  int cell_bits;          /* bits of a grid cell, 1 to 8 */
  int trig_bits;          /* sin and cos table: 2^trig_bits entries per turn */
  int score_frac_bits;    /* fraction bits kept after the penalty */
  int smear_skip;         /* 1: no blur when the cell is already at the top level */
  int mom_score_shift;    /* covariance: bits dropped from a score */
  int mom_pos_frac;       /* covariance: fraction bits of a position difference */
  int mom_ang_shift;      /* covariance: bits dropped from an angle difference */
} s2dip_params;

/* ---------------------------------------------------------------------
 * Registers
 * --------------------------------------------------------------------- */
typedef struct {
  uint32_t range_min;     /* codes outside [range_min, range_max] become "no return" */
  uint32_t range_max;
} s2dip_filter_regs;

typedef struct {
  int use_time, use_dist, use_head, use_every_n;
  int combine_all;        /* 0: any rule passes; 1: all rules must pass */
  uint64_t t_min;
  int64_t d2_min;         /* pose counts^2 */
  s2dip_angle head_min;
  uint32_t every_n;
  uint32_t warmup;        /* reject until this many scans were seen (0 = off) */
  int ref_on_final;       /* 0: reference moves when this stage passes; 1: on keyframe */
} s2dip_kf_stage;

typedef struct { int n_stages; s2dip_kf_stage st[2]; } s2dip_kf_regs;

typedef struct {
  int32_t n_xy;           /* positions per axis */
  int64_t xy_start_q16;   /* first offset from the centre, cells */
  int32_t xy_step;        /* step, whole cells (the lanes are this far apart) */
  int32_t n_ang;
  s2dip_angle ang_start;  /* first angle, relative to the centre heading */
  s2dip_angle ang_step;
} s2dip_pass;

typedef struct {
  /* scan geometry */
  int32_t n_beams;
  s2dip_angle beam0;
  uint64_t beam_inc_q32;
  uint64_t range_to_cell_q32;
  uint64_t pose_to_cell_q32;
  uint64_t cell_to_pose_q16;
  /* grid builder */
  int32_t roi_side;
  int32_t kernel_half;
  uint8_t kernel[S2DIP_MAX_KERNEL * S2DIP_MAX_KERNEL];
  uint8_t cell_max;
  int same_side;
  int64_t same_side_min_d2_q32;
  /* candidates */
  s2dip_pass coarse, fine;
  int32_t n_expand;
  int32_t exp_n_ang[S2DIP_MAX_EXPAND];
  s2dip_angle exp_ang_start[S2DIP_MAX_EXPAND];
  int64_t zero_score;
  /* score rule */
  int64_t dist_coef_q48;
  int32_t dist_min_q15;
  int64_t ang_coef_q48;
  int32_t ang_min_q15;
  /* best pose */
  int64_t cov_band;
} s2dip_match_regs;

typedef struct {
  s2dip_filter_regs filter;
  s2dip_kf_regs kf;
  s2dip_pose last_odom, last_corr;    /* pose guess: last keyframe, written by the host */
  s2dip_match_regs match[S2DIP_MATCH_SETS];
} s2dip_regs;

/* ---------------------------------------------------------------------
 * Results
 * --------------------------------------------------------------------- */
typedef struct {
  s2dip_pose pose;             /* best sensor pose */
  int64_t best, best_coarse, full;
  s2dip_i128 pos_norm, pos_xx, pos_xy, pos_yy;
  s2dip_i128 ang_norm, ang_tt;
  int has_fine;
  int32_t n_ties;
  int32_t n_expand_used;
} s2dip_result;

/* Operation counts, to size the RTL. Reset with s2dip_counters_reset. */
typedef struct {
  uint64_t matches;
  uint64_t trig_lookups;
  uint64_t points_in, points_kept;     /* grid builder: reference points */
  uint64_t pending_max;                /* side filter: largest buffer use */
  uint64_t cells_set, rows_rmw;        /* grid writer: hit cells, blur row writes */
  uint64_t rows_cleared;               /* grid memory: rows cleared on first write */
  uint64_t offsets;                    /* offset entries computed */
  uint64_t groups;                     /* candidate groups (up to "lanes" candidates) */
  uint64_t lane_slots, lanes_used;     /* lanes offered and lanes holding a candidate */
  uint64_t wide_reads;                 /* scorer: one per beam per group */
  uint64_t angular_reads;              /* angular covariance re-scores */
} s2dip_counters;

/* Largest values seen, to check the bit widths of the RTL */
typedef struct {
  int64_t offset_x, offset_y, raw_sum, score, pt_q16, cand_q16;
  s2dip_i128 pos_acc, ang_acc;
  int32_t ties;
} s2dip_seen;

/* ---------------------------------------------------------------------
 * The IP
 * --------------------------------------------------------------------- */
typedef struct s2dip s2dip;

s2dip *s2dip_create(const s2dip_params *p);      /* sizes every memory */
void s2dip_destroy(s2dip *ip);
s2dip_regs *s2dip_regs_of(s2dip *ip);            /* the register block */
const s2dip_params *s2dip_params_of(const s2dip *ip);

/* Keyframe test on one odometry sample. Returns 1 for a keyframe. */
int s2dip_cmd_keyframe(s2dip *ip, uint64_t t, s2dip_pose odom);

/* Pose guess from the odometry and the last-keyframe registers */
s2dip_pose s2dip_cmd_pose_guess(s2dip *ip, s2dip_pose odom);

/* Write a scan into a store slot: raw codes go through the scan filter. */
void s2dip_cmd_store_scan(s2dip *ip, int slot, s2dip_pose pose, const uint32_t *raw);

/* Change the pose of a stored scan (after the host corrects it). */
void s2dip_cmd_set_pose(s2dip *ip, int slot, s2dip_pose pose);

/* Match the scan in new_slot against the scans in ref_slots,
 * with register set "set". */
void s2dip_cmd_match(s2dip *ip, int set, int new_slot, const int *ref_slots, int n_refs,
                     int penalize, int refine, s2dip_result *out);

/* sin and cos from the trig table (used by the host for checks) */
void s2dip_sincos(s2dip *ip, s2dip_angle a, int32_t *c, int32_t *s);

const s2dip_counters *s2dip_counters_of(const s2dip *ip);
void s2dip_counters_reset(s2dip *ip);
s2dip_seen *s2dip_seen_of(s2dip *ip);

/* Test vectors: level 0 off, 1 = one line per block result with a hash,
 * 2 = every stream token. The file stays open until set to NULL. */
void s2dip_trace(s2dip *ip, FILE *f, int level);

uint32_t s2dip_range_none(const s2dip *ip);
int s2dip_bits_signed(s2dip_i128 max_abs);
int s2dip_bits_unsigned(s2dip_i128 max_val);

#ifdef __cplusplus
}
#endif
#endif
```

## 4. Internal structure to mirror (`ip/s2dip_priv.h`)

One struct per RTL module and one function per module behaviour:

| Struct / function | Module | File |
|---|---|---|
| `trig_unit`, `trig_init`, `trig_lookup` | trig ROM | s2dip_units.c |
| `scan_store` (ranges n_slots × max_beams, poses) | scan store | s2dip_top.c |
| `scan_filter_run` | scan filter | s2dip_units.c |
| `kf_unit`, `kf_run` | keyframe test | s2dip_units.c |
| `pose_guess_run` | pose guess | s2dip_units.c |
| `grid_geom`, `grid_mem` (`cells`, `row_tag`, `epoch`), `grid_begin`, `grid_read` | grid memory | s2dip_build.c |
| `point_gen_run` → `pt_fifo pts` | point generator | s2dip_build.c |
| `side_filter` (`pend`), `side_filter_run` → `pt_fifo kept` | side filter | s2dip_build.c |
| `grid_writer_run` | grid writer | s2dip_build.c |
| `offset_gen` (`lx`, `ly`, `lok`, `off`, `off_ok`), `offset_gen_local`, `offset_gen_table` | offset generator | s2dip_search.c |
| `group_tok`, `pass_run` | candidate generator + sequencing of a pass | s2dip_search.c |
| `scorer_run` → `sums[lanes]` | scorer | s2dip_search.c |
| `penalty` | penalty | s2dip_search.c |
| `reducer` (`table`, `best`, `sx`, `sy`, `sa`, `cnt`) | reducer | s2dip_search.c |
| `moments_pos`, `moments_ang` | moments | s2dip_search.c |
| `s2dip_cmd_match` | match controller | s2dip_top.c |
| `trace_hash`, `trace_hash_i64`, `trace_hash_pt`, `trace_line`, `grid_hash` | test-vector output | s2dip_top.c |

`pt_tok` = {int32 beam; int64 x, y}. `group_tok` = {a, rel, yi, xi0, n, base0,
ex0, ey, x0, y}. `centre` = {cx, cy (Q16), cth}. `pass_out` = {best, mx, my, mth,
ties}.

## 5. Build

```
CFLAGS = -O2 -std=c99 -Wall -Wextra -pedantic -D_POSIX_C_SOURCE=200809L
IPSRC  = ip/s2dip_top.c ip/s2dip_units.c ip/s2dip_build.c ip/s2dip_search.c  ->  libs2dip.a
```

`__int128` is a GCC/Clang extension (declared with `__extension__` to keep
`-pedantic` quiet). `open_memstream` needs `_POSIX_C_SOURCE=200809L`. Link with
`-lm`.
