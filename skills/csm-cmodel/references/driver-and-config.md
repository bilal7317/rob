# Driver and configuration: from SLAM parameters to register values

The driver (`tb/ip_drv.c`) is the host side. It turns SLAM Toolbox parameters
into register values once, packs scans and poses into the wire format, and
finishes each match on the host (covariance). The RTL is verified with the
register values it produces. A different value here skews every RTL result,
even if the model itself is exact.

## Contents
1. Fixed inputs: golden parameters, laser, simulator
2. Wire format and conversions
3. Register derivation (`build_cfg`), formula by formula
4. Generics: SLAM model (`ip_drv_init`) versus RTL (`rtl_params`)
5. Scan filter and keyframe registers
6. Host-side finish of a match (covariance)
7. The RTL verification configuration
8. Register map (word addresses) and command encoding
9. Memory estimate (`ip_drv_memory`)

All arithmetic in this file is IEEE-754 double, as in C. `s2d_round(v)` =
`v ≥ 0 ? floor(v + 0.5) : ceil(v − 0.5)` (half away from zero). `llround` also
rounds half away from zero. `PI = 3.14159265358979323846`.

## 1. Fixed inputs

**Golden parameters** (`s2d_params_default`, SLAM Toolbox
`mapper_params_online_async.yaml`) used by the driver:

| Parameter | Value |
|---|---|
| minimum_time_interval (ROS gate) | 0.5 s |
| minimum_travel_distance | 0.5 m |
| minimum_travel_heading | 0.5 rad |
| karto_minimum_time_interval | 3600 s |
| scan_buffer_size | 10 |
| correlation_search_space_dimension / resolution / smear_deviation | 0.5 m / 0.01 m / 0.1 m |
| loop_search_space_dimension / resolution / smear_deviation | 8.0 m / 0.05 m / 0.03 m |
| coarse_search_angle_offset / coarse_angle_resolution | 0.349 rad / 0.0349 rad |
| fine_search_angle_offset (used as the fine step) | 0.00349 rad |
| distance_variance_penalty / angle_variance_penalty | 0.5 / 1.0 |
| minimum_distance_penalty / minimum_angle_penalty | 0.5 / 0.9 |
| use_response_expansion | 1 |

Other golden parameters (loop search, optimizer, occupancy grid) do not reach
the IP registers.

**Laser** (`sim_laser(l, 1440)`): n_beams 1440, angle_min −π,
angle_inc 2π/1440, range_min 0.1 m, range_max 25 m. `range_threshold` =
range_max unless set: the RTL drive profile sets it to **8 m**, and the other
profiles to 10/12/16/20/25 m.

**Simulator** (`tb/sim.c`): 16 m × 10 m room with a central block, fixed seed
(`sim_init(laps, 0)`), 1.5 laps, odometry drift and LiDAR noise. The golden
mapper (`src/`) decides which matches happen and with which inputs. The IP model
does not reproduce it; it receives the inputs at the golden matcher's hook.

## 2. Wire format and conversions

```c
typedef struct { double pose_lsb; int heading_bits; double range_lsb; int range_bits; } ip_wire;
/* RTL configuration and "PROPOSED": {1e-4, 32, 1e-3, 16}: 0.1 mm poses, 32-bit headings, 1 mm uint16 ranges */

rad_to_bam(a): t = a / (2*PI); t -= floor(t); return (uint32_t)(uint64_t)llround(t * 4294967296.0);
  /* llround can return 2^32 for t near 1; the uint32 cast wraps it to 0 */
bam_to_rad(b): (double)(int32_t)b * (2*PI / 4294967296.0)

pose_to_wire(p): x = (int32_t)llround(p.x / pose_lsb); y likewise; th = rad_to_bam(p.th);
  if (heading_bits < 32) { step = 1u << (32 - heading_bits); th = (th + step/2) & ~(step - 1); }
pose_from_wire(w): {w.x * pose_lsb, w.y * pose_lsb, bam_to_rad(w.th)}
time_to_wire(t) = (uint64_t)llround(t * 1e6)            /* microseconds */

raw_codes(r[i]): none = (1 << range_bits) - 1;
  if (!isfinite(r) || r < 0) code = none;
  else { v = s2d_round(r / range_lsb); code = v > none - 1 ? none - 1 : v; }   /* never "none" by rounding */
```

The scan pose sent to the IP is the **sensor** pose
(`s2d_scan_sensor_pose(scan, laser)`: the scan's corrected pose plus the laser
offset, which is zero in every test). For a normal match the corrected pose is
the golden pose guess at the time of the hook.

## 3. Register derivation (`build_cfg(c, p, l, w, prm, search, res, smear)`)

Called twice: set 0 (normal) with `correlation_search_space_*`, set 1 (loop)
with `loop_search_space_*`.

```c
c->n_beams           = l->n_beams;
c->beam0             = rad_to_bam(l->angle_min);
c->beam_inc_q32      = (uint64_t)llroundl((long double)l->angle_inc / (2.0L*PI) * 18446744073709551616.0L);  /* LONG DOUBLE */
c->range_to_cell_q32 = (uint64_t)llround(w->range_lsb / res * 4294967296.0);
c->pose_to_cell_q32  = (uint64_t)llround(w->pose_lsb  / res * 4294967296.0);
c->cell_to_pose_q16  = (uint64_t)llround(res / w->pose_lsb * 65536.0);

ss_side  = (int)(s2d_round(search / res) + 1);          /* positions across the window */
margin   = (int)ceil(l->range_threshold / res);
c->roi_side = ss_side + 2 * margin;

L = prm->cell_bits >= 7 ? 100 : (1 << prm->cell_bits) - 1;          /* cell levels */
h = (int)s2d_round(2.0 * smear / res);                                /* FATAL if 2h+1 > 41 */
c->kernel_half = h;  c->cell_max = L;
for (i = -h; i <= h; i++) for (j = -h; j <= h; j++) {
  double d = hypot(i * res, j * res);
  double v = s2d_round(exp(-0.5 * pow(d / smear, 2)) * 100.0);       /* SLAM Toolbox value, 0..100 */
  c->kernel[(i + h) + (2*h + 1) * (j + h)] = (uint8_t)s2d_round(v * L / 100.0);
}
c->same_side = 1;
c->same_side_min_d2_q32 = llround(s2d_sq(0.1 / res) * 4294967296.0);   /* 0.1 m, squared, Q32 cells^2 */

/* coarse pass: whole window, every second cell */
off_cells = 0.5 * (ss_side - 1);
c->coarse.n_xy         = (int32_t)(s2d_round(off_cells * 2.0 / 2.0) + 1);
c->coarse.xy_start_q16 = -llround(off_cells * 65536.0);
c->coarse.xy_step      = 2;
c->coarse.n_ang        = (int32_t)(s2d_round(p->coarse_search_angle_offset * 2.0 / p->coarse_angle_resolution) + 1);
c->coarse.ang_start    = rad_to_bam(-p->coarse_search_angle_offset);
c->coarse.ang_step     = rad_to_bam(p->coarse_angle_resolution);

/* fine pass: one coarse step around the coarse result, every cell */
c->fine.n_xy = 3;  c->fine.xy_start_q16 = -65536;  c->fine.xy_step = 1;
fine_off = 0.5 * p->coarse_angle_resolution;
c->fine.n_ang     = (int32_t)(s2d_round(fine_off * 2.0 / p->fine_search_angle_offset) + 1);
c->fine.ang_start = rad_to_bam(-fine_off);
c->fine.ang_step  = rad_to_bam(p->fine_search_angle_offset);

/* angle-range expansion when there is no response */
c->n_expand = p->use_response_expansion ? 3 : 0;
for (k = 0; k < c->n_expand; k++) {
  off = p->coarse_search_angle_offset + (k + 1) * 20.0 * PI / 180.0;
  c->exp_n_ang[k]     = (int32_t)(s2d_round(off * 2.0 / p->coarse_angle_resolution) + 1);
  c->exp_ang_start[k] = rad_to_bam(-off);
}                                                 /* exp_*[3] stay 0 (memset) */

full = ((int64_t)l->n_beams * L) << prm->score_frac_bits;
c->zero_score = (int64_t)floor(1e-6 * (double)full);

/* penalty = 1 - 0.2 d^2 / variance, not below the minimum */
c->dist_coef_q48 = llround(0.2 / p->distance_variance_penalty * res * res * 32768.0 * 65536.0);
c->dist_min_q15  = (int32_t)llround(p->minimum_distance_penalty * 32768.0);
u = 2.0 * PI / 16777216.0;                        /* one 2^-24 turn, in radians */
c->ang_coef_q48  = llround(0.2 / p->angle_variance_penalty * u * u * 32768.0 * 281474976710656.0);
c->ang_min_q15   = (int32_t)llround(p->minimum_angle_penalty * 32768.0);

c->cov_band = llround(0.1 * (double)full);
```

Why these scale factors:
- Distance penalty: `d2` in the model is (Q16 cells)² = Q32 cells²;
  `(coef · d2) >> 48` = 0.2·d²/var·2¹⁵ with d in metres.
- Angle penalty: `du` is in 2⁻²⁴ turn; `(coef · du²) >> 48` = 0.2·θ²/var·2¹⁵.
- The coarse step is 2 cells: `coarse.n_xy` = s2d_round((ss_side − 1)/2) + 1 = 26
  for a 51-cell window (0.5 m at 1 cm), and the positions are −25, −23, … +25 cells.

**Floating-point sensitivity.** Several values sit near integer boundaries:
- `ceil(8 / 0.01)` must give 800;
- `s2d_round(0.48 / 0.015)` must give 32;
- `beam_inc_q32` uses `long double` (x87 80-bit on x86-64);
- the kernel depends on `exp`, `pow` and `hypot`.

Derive the values with these exact expressions in C double (and long double
where shown), then compare every register with `golden-values.md` §2. The tables
there are authoritative; on a mismatch, find the expression that differs.

## 4. Generics

**SLAM-model configuration** (`ip_drv_init`, used by `ip_eval` and `ip_equiv`):
max_beams = l->n_beams; n_slots = 1 + max_refs; range_bits = wire range_bits;
max_grid_side = the larger set width (`roi_side + 2·(kernel_half + 1)`);
max_axis = the larger `coarse.n_xy`. Other generics come from the variant:

| Generic | B0 (finest) | PROPOSED | RTL (`rtl_params`) |
|---|---|---|---|
| max_beams | n_beams | n_beams | **2048** |
| n_slots | 1 + max_refs | 1 + max_refs | **31** |
| max_grid_side | from registers | from registers | **1693** |
| max_axis | from registers | from registers | **81** |
| lanes | 16 | 16 | **16** (1 to 64 legal; the RTL tests 1, 7, 16) |
| range_bits | 32 | 16 | **16** |
| cell_bits | 8 | 7 | **7** |
| trig_bits | 20 | 16 | **16** |
| score_frac_bits | 16 | 8 | **8** |
| smear_skip | 1 | 1 | **1** |
| mom_score_shift | 0 | 8 | **8** |
| mom_pos_frac | 8 | 4 | **4** |
| mom_ang_shift | 8 | 12 | **12** |
| wire | {1e-5, 32, 1e-5, 32} | {1e-4, 32, 1e-3, 16} | **{1e-4, 32, 1e-3, 16}** |

`ip_eval` uses `max_refs = scan_buffer_size + 64` and the default 25 m laser.
`csm_vecgen` uses `max_refs = 30` and **skips matches with more than 30
references**.

## 5. Scan filter and keyframe registers

```c
filter.range_min = (uint32_t)llround(l->range_min / range_lsb);         /* 100 */
filter.range_max = (uint32_t)llround(l->range_threshold / range_lsb);   /* 8000 at 8 m */

kf.n_stages = 2;
/* stage 0: ROS gate, all rules must pass */
st[0] = { use_time 1, t_min = llround(minimum_time_interval * 1e6) = 500000,
          use_dist 1, d2_min = (int64_t)ceil(0.8 * sq(minimum_travel_distance) / sq(pose_lsb) - 1e-9) = 20000000,
          combine_all 1, warmup 5, ref_on_final 0 };
/* stage 1: Karto, any rule passes, compared with the last keyframe */
st[1] = { use_time 1, t_min = llround(karto_minimum_time_interval * 1e6) = 3600000000,
          use_head 1, head_min = rad_to_bam(minimum_travel_heading) = 341782638,
          use_dist 1, d2_min = (int64_t)ceil((sq(minimum_travel_distance) - 1e-6) / sq(pose_lsb) - 1e-9) = 24999900,
          combine_all 0, ref_on_final 1 };
```

Values shown are for 0.1 mm poses. The pose guess uses `regs.last_odom` and
`regs.last_corr` (wire poses), which the host writes before each guess.

## 6. Host-side finish of a match (`ip_drv_match`)

Inputs: the raw result, `res` (cell size of the set used), `step = 2·res`,
`full = raw.full` (double), the generics, coarse_ang_res = 0.0349, and
fine_ang_res = 0.00349. TOL = 1e-6, MAX_VARIANCE = 500.0.

```c
mean = pose_from_wire(raw.pose);
response = min(raw.best / full, 1.0);
m = identity;
bc = raw.best_coarse / full;
if (bc < TOL) { m00 = m11 = MAX_VARIANCE; m22 = 4 * sq(coarse_ang_res); }
else {
  norm = raw.pos_norm * 2^mom_score_shift / full;
  if (norm > TOL) {
    k = res*res / 2^(2*mom_pos_frac) / raw.pos_norm;
    vxx = pos_xx*k; vxy = pos_xy*k; vyy = pos_yy*k;
    min_v = 0.1 * step * step;  vxx = max(vxx, min_v); vyy = max(vyy, min_v);
    mult = 1 / bc;
    m00 = vxx*mult; m01 = m10 = vxy*mult; m11 = vyy*mult; m22 = 4 * sq(coarse_ang_res);
  }
  if (|m00| <= TOL) m00 = MAX_VARIANCE;  if (|m11| <= TOL) m11 = MAX_VARIANCE;
}
if (raw.has_fine) {
  u = 2*PI / 2^(32 - mom_ang_shift);
  norm = raw.ang_norm * 2^mom_score_shift / full;
  acc  = raw.ang_tt * 2^mom_score_shift * u*u / full;
  if (norm > TOL) { if (acc < TOL) acc = sq(fine_ang_res); acc /= norm; }
  else acc = 1000 * sq(fine_ang_res);
  m22 = acc;
}
```

The 128-bit sums are converted with `(double)`. With the RTL generics they fit
in 64 bits (37 and 43 bits measured). Worked example: `golden-values.md` §5.

## 7. The RTL verification configuration (`csm_rtl/tools/csm_vecgen.c`)

- `rtl_params(lanes)` = the RTL column of the table in §4; wire
  `{1e-4, 32, 1e-3, 16}`; `ip_drv_init(..., max_refs = 30)`.
- `--drive` defaults: laps 1.5, range 8 m, 1440 beams, seq 0.01 m / 0.5 m,
  loop 0.05 m / 8 m. It rejects a profile whose grid width exceeds 1693 or
  whose max_axis exceeds 81.
- Profiles (`scripts/gen_vectors.sh profiles`):

| Profile | --range | --seq-cell | --seq-window | Set 0 roi / kernel / width / stride / n_xy | Set 1 roi / width |
|---|---|---|---|---|---|
| 8 m (default) | 8 | 0.01 | 0.5 | 1651 / 41 / 1693 / 1696 / 26 | 481 / 485 |
| 10 m | 10 | 0.0125 | 0.5 | 1641 / 33 / 1675 / 1680 / 21 | 561 / 565 |
| 12 m | 12 | 0.015 | 0.48 | 1633 / 27 / 1661 / 1664 / 17 | 641 / 645 |
| 16 m | 16 | 0.02 | 0.48 | 1625 / 21 / 1647 / 1648 / 13 | 801 / 805 |
| 20 m | 20 | 0.025 | 0.5 | 1621 / 17 / 1639 / 1640 / 11 | 961 / 965 |
| 25 m | 25 | 0.03125 | 0.5 | 1617 / 13 / 1631 / 1632 / 9 | 1161 / 1165 |

- Per match, the generator stores the new scan in slot 0 and the references in
  slots 1 to n (the RTL streams them), resets the counters, runs the match at
  trace level 2, and writes the expected events and registers.
- The 0.48 m windows keep an even number of coarse steps at 1.5 and 2 cm cells.

## 8. Register map (word addresses) and command encoding

64-bit registers are LO at the address and HI at +1. Match set s base =
`0x100 + 0x40·s`; kernel of set s at `0x1000 + 0x800·s + k` (one byte per word,
C layout `kernel[k]`, k < 41²).

| Offset | Register | Offset | Register |
|---|---|---|---|
| 0x00 | n_beams | 0x10–0x16 | coarse pass: n_xy, xy_start (64), xy_step, n_ang, ang_start, ang_step |
| 0x01 | beam0 | 0x18–0x1E | fine pass, same layout |
| 0x02 | beam_inc_q32 (64) | 0x20 | n_expand |
| 0x04 | range_to_cell_q32 (64) | 0x21–0x24 | exp_n_ang[0..3] |
| 0x06 | pose_to_cell_q32 (64) | 0x25–0x28 | exp_ang_start[0..3] |
| 0x08 | cell_to_pose_q16 (64) | 0x2A | zero_score (64) |
| 0x0A | roi_side | 0x2C | dist_coef_q48 (64) |
| 0x0B | kernel_half | 0x2E | dist_min_q15 |
| 0x0C | cell_max (8 bits) | 0x30 | ang_coef_q48 (64) |
| 0x0D | same_side | 0x32 | ang_min_q15 |
| 0x0E | same_side_min_d2_q32 (64) | 0x34 | cov_band (64) |

Global: CTRL 0x02 (bit0 START, bit1 SET_POSE, bit2 CLR_STICKY); CMD 0x04 =
`set | new_slot << 1 | penalize << 6 | refine << 7 | n_refs << 8`; FILTER_MIN
0x05; FILTER_MAX 0x06; SET_POSE slot/x/y/th 0x08–0x0B; reference list
0x10 + j. Results: RES_X 0x40, RES_Y 0x41, RES_TH 0x42, BEST 0x43, BEST_COARSE
0x45, FULL 0x47, POS_NORM 0x49, POS_XX 0x4B, POS_XY 0x4D, POS_YY 0x4F,
ANG_NORM 0x51, ANG_TT 0x53 (64-bit, 128-bit sums truncated to int64), FLAGS 0x55
(`has_fine | n_expand_used << 4`), TIES 0x56. Counters 0x64–0x6F (points_in,
points_kept, pending_max, cells_set, rows_rmw, rows_cleared, offsets, groups,
lanes_used, wide_reads (64), angular_reads). The keyframe test and the pose
guess are host-side in the current RTL and have no registers.

## 9. Memory estimate (`ip_drv_memory`, bits)

- grid = side · stride · cell_bits + side · 16;
- offsets = nb · (2·bits_signed(rc) + 1), with rc = (roi − 1)/2 + 1;
- local_pts = nb · 2 · bits_signed(rc << 16);
- ref_pts = nb · 2 · (coord_bits + 2) · 2;
- probs = max_axis² · (bits_unsigned(nb · cell_max) + frac);
- ranges = mem_refs · nb · range_bits, with mem_refs = 1 + scan_buffer_size + 20;
- poses = mem_refs · (64 + heading_bits);
- kernel = (2h + 1)² · cell_bits;
- trig = (2^(trig_bits − 2) + 1) · 31.

Reported in `ip_eval` in Mb (2²⁰ bits). PROPOSED at 25 m: 174.97 Mb total.
