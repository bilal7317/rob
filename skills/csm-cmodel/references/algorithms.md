# Algorithms: every module, exactly

This is the behavioural specification of the C IP model (`s2dip`). The code
blocks are normative: reproduce the operations, their order, the integer widths,
the casts and the comparisons as written. The prose explains why.

## Contents
1. Helpers: rounding and division
2. Trig unit
3. Fixed-point conversions
4. Scan filter and scan store
5. Keyframe test
6. Pose guess
7. Match controller (`s2dip_cmd_match`)
8. Grid geometry and grid memory (row tags)
9. point_gen
10. side_filter
11. grid_writer
12. offset_gen (local points, offset table)
13. Candidates, scorer, penalty, reducer (`pass_run`)
14. Positional moments
15. Angular moments
16. Result
17. Trace output and hashes
18. Counters and "seen" maxima
19. Creation: generics checks and memory sizes

Types: `i128` = `__int128`, `u128` = `unsigned __int128`, `s2dip_angle` =
`uint32_t` (2³² counts = one turn). Constants: `S2DIP_CF = 16` (cell fraction
bits), `S2DIP_TQ = 30` (trig fraction bits), `S2DIP_PQ = 15` (penalty fraction
bits), `S2DIP_MAX_KERNEL = 41`, `S2DIP_MAX_EXPAND = 4`, `S2DIP_MATCH_SETS = 2`,
`S2DIP_MAX_LANES = 64`.

## 1. Helpers: rounding and division

```c
/* round to nearest, half up (towards +infinity), on two's complement values */
static inline int64_t rsr(i128 v, int s) { return (int64_t)((v + ((i128)1 << (s - 1))) >> s); }

/* a / b rounded to nearest, half AWAY from zero, b > 0 */
static inline int64_t div_round(i128 a, i128 b)
{
  return (int64_t)(a >= 0 ? (a + b / 2) / b : -((-a + b / 2) / b));
}
```

- `>>` on a negative `i128` must be an arithmetic (floor) shift. GCC and Clang do
  this; check any other compiler or language. `rsr(-3, 1)` = −1, `rsr(-1, 1)` = 0,
  `rsr(-128, 8)` = 0, `rsr(-384, 8)` = −1.
- `rsr` and `div_round` round halves differently, on purpose. `div_round(-5, 2)` = −3,
  `div_round(5, 2)` = 3, `div_round(-1, 2)` = −1.
- Every `(int64_t)` and `(int32_t)` cast of a wider value wraps modulo 2⁶⁴ / 2³²
  (two's complement). This matters for far poses (section 11 and 13).

## 2. Trig unit

ROM contents, built once at creation with `bits = trig_bits` (16 in the RTL
configuration):

```c
for (i = 0; i < (1 << bits); i++) {
  double a = 2.0 * S2DIP_PI * (double)i / (double)(1 << bits);   /* S2DIP_PI = 3.14159265358979323846 */
  cos_tab[i] = (int32_t)llround(cos(a) * (double)(1 << 30));
  sin_tab[i] = (int32_t)llround(sin(a) * (double)(1 << 30));
}
```

Lookup, nearest entry (round the angle, then wrap):

```c
uint32_t idx = (uint32_t)(a + (1u << (31 - bits))) >> (32 - bits);   /* uint32 add wraps */
*c = cos_tab[idx]; *s = sin_tab[idx];
cnt.trig_lookups++;
```

The tables depend on `libm` `cos`/`sin` and `llround`. Check the result against
the hash in `golden-values.md` §1 (`s2dip_check --trig`). If a platform gives a
different table, ship the table as data. Do not "fix" the formula.
Every lookup counts one `trig_lookups`, including the host-side `s2dip_sincos`.

## 3. Fixed-point conversions

```c
s2dip_angle beam_angle(r, i) = r->beam0 + (uint32_t)(((u128)(uint32_t)i * r->beam_inc_q32) >> 32);
int64_t range_cells(r, code) = rsr((i128)code * (i128)r->range_to_cell_q32, 32 - 16);   /* Q16 cells */
int64_t pose_cells(r, d)     = rsr((i128)d * (i128)r->pose_to_cell_q32, 32 - 16);       /* Q16 cells */
```

`beam_inc_q32` is a 64-bit value: turns per beam × 2⁶⁴. The product is truncated
(`>> 32`, no rounding), then cast to 32 bits and added modulo 2³².

## 4. Scan filter and scan store

```c
uint32_t none = range_bits >= 32 ? 0xFFFFFFFF : (1u << range_bits) - 1;   /* 0xFFFF for 16 bits */
out[i] = (c == none || c < range_min || c > range_max) ? none : c;          /* bounds are inclusive */
```

`s2dip_cmd_store_scan(slot, pose, raw)`:
- `FATAL` if the slot is outside 0 to n_slots − 1, or if
  `regs.match[0].n_beams > max_beams`.
- Stores n = `regs.match[0].n_beams` codes: always the length from **set 0**,
  even for scans later matched with set 1. Codes at index n and above keep
  their old values (they are not reset to `none`). A later match with more beams
  reads them; `rand_s1` checks this.
- Stores the pose.

At creation every stored code is `none` and every pose is zero.
`s2dip_cmd_set_pose(slot, pose)` replaces only the pose.

## 5. Keyframe test

State per stage k (0, 1): `have_ref`, `ref_t`, `ref` (pose), `seen`, `since`,
all zero at creation.

```c
int accept = 1;
for (k = 0; k < n_stages; k++) {
  s = &cfg->st[k];
  st->seen[k]++; st->since[k]++;
  if (!st->have_ref[k]) pass = 1;                      /* first scan */
  else {
    n = 0; any = 0; all = 1;
    if (s->use_time)    { r = (t - ref_t[k]) >= s->t_min;                           n++; any |= r; all &= r; }  /* uint64 */
    if (s->use_dist)    { i128 dx = (int64_t)odom.x - ref[k].x, dy = (int64_t)odom.y - ref[k].y;
                          r = dx*dx + dy*dy >= (i128)s->d2_min;                     n++; any |= r; all &= r; }
    if (s->use_head)    { int32_t d = (int32_t)(odom.th - ref[k].th);
                          uint32_t ad = d < 0 ? 0u - (uint32_t)d : (uint32_t)d;
                          r = ad >= s->head_min;                                    n++; any |= r; all &= r; }
    if (s->use_every_n) { r = since[k] >= s->every_n;                               n++; any |= r; all &= r; }
    pass = s->combine_all ? (n > 0 && all) : any;      /* a stage with no rule never passes */
    if (s->warmup && seen[k] < s->warmup) pass = 0;
  }
  if (!pass) { accept = 0; break; }                    /* later stages are not evaluated: their seen/since do not count */
  if (!s->ref_on_final) set_ref(k, t, odom);           /* have_ref = 1, ref_t = t, ref = odom, since = 0 */
}
if (accept) for (k = 0; k < n_stages; k++) if (cfg->st[k].ref_on_final) set_ref(k, t, odom);
return accept;
```

Rules that are easy to get wrong:
- `n_stages` is 0, 1 or 2 (`st[2]`); larger values index past the array in the
  reference, so they are illegal.
- `|heading difference|` of 0x80000000 is 2³¹ (unsigned), not negative.
- `seen` and `since` increment before the test, and only for the stages reached.
- A stage with `ref_on_final = 1` moves its reference only when the whole test
  accepts.

## 6. Pose guess

```c
s2dip_pose lo = regs.last_odom, lc = regs.last_corr;
s2dip_angle d = lc.th - lo.th;
trig_lookup(d, &cs, &sn);
int64_t dx = (int64_t)odom.x - lo.x, dy = (int64_t)odom.y - lo.y;
g.x  = lc.x + (int32_t)rsr((i128)cs * dx - (i128)sn * dy, 30);   /* int32 adds wrap */
g.y  = lc.y + (int32_t)rsr((i128)sn * dx + (i128)cs * dy, 30);
g.th = odom.th + d;
```

## 7. Match controller (`s2dip_cmd_match(set, new_slot, refs, n_refs, penalize, refine, out)`)

```c
if (set < 0 || set >= 2) FATAL; r = &regs.match[set];
if (r->n_beams > max_beams) FATAL;
memset(out, 0, sizeof *out);
out->full = ((int64_t)r->n_beams * r->cell_max) << score_frac_bits;
cnt.matches++; trace_match++;  trace(1, "MATCH id=%llu set=%d new=%d refs=%d penalize=%d refine=%d\n", ...);

/* BUILD */
grid_begin(r);
for (j = 0; j < n_refs; j++) {
  if (refs[j] < 0 || refs[j] >= n_slots) FATAL;
  point_gen(r, refs[j], new_slot, &pts);  side_filter(r, &pts, &kept);  grid_writer(r, &kept);
}
trace(1, "GRID hash=%016llx\n", grid_hash());

/* LOCAL */
offset_gen_local(r, new_slot);

/* COARSE */
centre ce = {0, 0, store.pose[new_slot].th};
pass_run(r, &r->coarse, r->coarse.n_ang, r->coarse.ang_start, ce, penalize, /*fill_table*/1, &po);
moments_pos(r, &r->coarse, ce, &po, out);

/* EXPAND: only while the best is at or below zero_score */
for (k = 0; k < r->n_expand && po.best <= r->zero_score; k++) {
  pass_run(r, &r->coarse, r->exp_n_ang[k], r->exp_ang_start[k], ce, penalize, 1, &po);   /* coarse xy, coarse ang_step */
  moments_pos(r, &r->coarse, ce, &po, out);                                               /* overwrites the sums */
  out->n_expand_used = k + 1;
}
out->best_coarse = po.best;

/* FINE */
if (refine) {
  centre cf = {po.mx, po.my, po.mth};
  pass_run(r, &r->fine, r->fine.n_ang, r->fine.ang_start, cf, penalize, /*fill_table*/0, &po);
  moments_ang(r, cf, &po, out);
  out->has_fine = 1;
}

/* RESULT: see section 16 */
```

Notes:
- `n_expand` must be 0 to 4 (`S2DIP_MAX_EXPAND`). The reference loop has no
  cap and would read past `exp_n_ang[]`; the RTL validator rejects larger values
  (E_PASS).
- `new_slot` is **not** range-checked by the C model; only `refs[j]` are. The RTL
  validator checks both. Use valid slots.
- `n_refs = 0` is legal: the grid stays empty and every candidate scores 0.
- The new scan may also be one of its own references.

## 8. Grid geometry and grid memory (row tags)

```c
grid_begin(r):
  border = r->kernel_half + 1;
  width  = r->roi_side + 2 * border;
  wstep  = (width + 7) & ~7;              /* row stride, multiple of 8 cells */
  half   = (r->roi_side - 1) / 2;         /* C division truncates */
  size   = (int64_t)wstep * width;
  if (width > max_grid_side) FATAL;
  epoch++;                                 /* uint32 */
  if (epoch == 0) { all row_tag = 0; epoch = 1; }   /* wrap: clear the tags once */

grid_read(idx):  row = idx / wstep;  return row_tag[row] == epoch ? cells[idx] : 0;

row_for_write(row):                        /* first write of a row in this epoch clears it */
  if (row_tag[row] != epoch) { cells[row*wstep .. row*wstep + wstep-1] = 0; row_tag[row] = epoch; cnt.rows_cleared++; }
  return &cells[row * wstep];
```

`cells` is sized `max_grid_side × ((max_grid_side + 7) & ~7)` bytes and
`row_tag` has `max_grid_side` entries. The layout of a match uses that match's
`wstep`, so the same memory holds grids of different shapes. Stale data from older
epochs is never visible, because a row with an old tag reads as zero. The epoch
starts at 0 at creation, so the first match uses epoch 1.

## 9. point_gen (one reference scan → points relative to the new scan)

```c
ref = &store.pose[ref_slot]; nw = &store.pose[new_slot];
int64_t ox = pose_cells(r, (int64_t)ref->x - nw->x);
int64_t oy = pose_cells(r, (int64_t)ref->y - nw->y);
for (i = 0; i < r->n_beams; i++) {
  c = ranges[ref_slot][i];
  if (c == none) continue;
  rc = range_cells(r, c);
  trig_lookup(ref->th + beam_angle(r, i), &cs, &sn);        /* uint32 add */
  t.beam = i;
  t.x = ox + rsr((i128)rc * cs, 30);
  t.y = oy + rsr((i128)rc * sn, 30);
  emit(t);  trace(2, "PT %d %d %lld %lld\n", ref_slot, i, t.x, t.y);
}
cnt.points_in += n;  trace(1, "POINTS slot=%d n=%d hash=%016llx\n", ref_slot, n, hash);
```

The points are in the world-aligned frame centred on the new scan (not rotated
by the new scan's heading). The rotation is applied on the new scan's side
(section 12).

## 10. side_filter (keep points seen from the same side as the new scan)

```c
if (!r->same_side) { pass every point through; }
else {
  have_first = 0; fx = fy = 0; n_pend = 0;
  for each point p in order {
    pend[n_pend++] = p;   cnt.pending_max = max(cnt.pending_max, n_pend);
    if (!have_first) { fx = p.x; fy = p.y; have_first = 1; }
    i128 dx = fx - p.x, dy = fy - p.y;
    if (dx*dx + dy*dy > (i128)r->same_side_min_d2_q32) {      /* strict ">" */
      i128 ss = (i128)fx * p.y - (i128)fy * p.x;              /* uses the OLD turn point */
      fx = p.x; fy = p.y;
      if (ss >= 0) release pend[0 .. n_pend-2] in order;        /* not p itself */
      pend[0] = p; n_pend = 1;
    }
  }
  /* points still pending at the end of the scan are DROPPED */
}
for each released point: trace(2, "KEPT %d %lld %lld\n", beam, x, y);
cnt.points_kept += n;  trace(1, "KEPT n=%d hash=%016llx\n", n, hash);
```

- `same_side_min_d2_q32` is in Q32 cells² (Q16 coordinates squared). It may be
  negative: then every point is a turn point.
- `ss == 0` keeps the segment.
- `pending_max` is a running maximum. It is not reset by a match, only by
  `s2dip_counters_reset`.

## 11. grid_writer (hit cell, then the blur kernel, one row at a time)

```c
h = r->kernel_half; ks = 2*h + 1;
for each kept point p in order {
  int32_t gx = (int32_t)rsr(p.x, 16) + half;        /* int32 cast WRAPS for far points */
  int32_t gy = (int32_t)rsr(p.y, 16) + half;
  if (gx < 0 || gx >= r->roi_side || gy < 0 || gy >= r->roi_side) continue;   /* roi, not width */
  row = gy + border; col = gx + border;
  if (grid_read(row * wstep + col) == r->cell_max && smear_skip) continue;    /* skip hit AND blur */
  row_for_write(row)[col] = r->cell_max;   cnt.cells_set++;
  for (j = -h; j <= h; j++) {                        /* one read-modify-write per kernel row */
    uint8_t *rp = row_for_write(row + j) + col;
    const uint8_t *kp = r->kernel + h + ks * (j + h);
    for (i = -h; i <= h; i++) if (kp[i] > rp[i]) rp[i] = kp[i];   /* max */
    cnt.rows_rmw++;
  }
}
```

- Kernel layout: `kernel[(i + h) + ks * (j + h)]`, where i is the x (column)
  offset and j the y (row) offset. Random tests use asymmetric kernels, so a
  transposed layout fails.
- The order of points matters, because the blur-skip test reads earlier writes.
- Kernel values may exceed `cell_max`; the max rule still applies.

## 12. offset_gen

Once per match, the new scan in its own frame (no rotation, no pose):

```c
for (i = 0; i < r->n_beams; i++) {
  lok[i] = (ranges[new_slot][i] != none);
  if (!lok[i]) continue;
  rc = range_cells(r, ranges[new_slot][i]);
  trig_lookup(beam_angle(r, i), &cs, &sn);
  lx[i] = rsr((i128)rc * cs, 30);  ly[i] = rsr((i128)rc * sn, 30);
}
```

One table per candidate angle `th` (absolute heading):

```c
trig_lookup(th, &cs, &sn);
for (i = 0; i < r->n_beams; i++) {
  off_ok[i] = lok[i];
  if (!lok[i]) continue;
  int64_t ox = rsr((i128)cs * lx[i] - (i128)sn * ly[i], 30 + 16);   /* whole cells */
  int64_t oy = rsr((i128)sn * lx[i] + (i128)cs * ly[i], 30 + 16);
  off[i] = ox + oy * wstep;                                         /* flattened grid offset */
}
cnt.offsets += r->n_beams;     /* all beams, valid or not */
trace(1, "OFFSETS th=%08x hash=%016llx\n", th, hash);               /* hash over off[] of valid beams */
```

The rounding is applied once, to the rotated Q16 point. It is not applied to
the cell position of each candidate. This is why `off` can be precomputed once
per angle.

## 13. Candidates, scorer, penalty, reducer (`pass_run`)

```c
pass_run(r, ps, n_ang, ang_start, ce, penalize, fill_table, po):
  fs = score_frac_bits; lanes = generic lanes; nx = ps->n_xy; step = ps->xy_step;
  if (nx > max_axis) FATAL;
  reducer_begin(nx*nx, fill_table);    /* table[0..nx*nx-1] = 0 if fill_table; best = -1; sx = sy = sa = 0; cnt = 0 */

  for (a = 0; a < n_ang; a++) {
    rel = ang_start + (uint32_t)a * ps->ang_step;           /* uint32, wraps */
    offset_gen_table(r, ce.cth + rel);
    pa = 1 << 15;
    if (penalize) { int64_t du = rsr((int32_t)rel, 8);       /* 2^-24 turn units */
                    pa = penalty(r->ang_coef_q48, r->ang_min_q15, (i128)du * du); }
    for (yi = 0; yi < nx; yi++) {
      ey = ps->xy_start_q16 + (int64_t)yi * step * 65536;   /* offset from the centre, Q16 cells */
      y  = ce.cy + ey;
      int32_t gy = (int32_t)rsr(y, 16) + half + border;
      for (xi0 = 0; xi0 < nx; xi0 += lanes) {                 /* one group = up to "lanes" candidates */
        n   = min(nx - xi0, lanes);
        ex0 = ps->xy_start_q16 + (int64_t)xi0 * step * 65536;
        x0  = ce.cx + ex0;
        int32_t gx0 = (int32_t)rsr(x0, 16) + half + border;
        int32_t gx_last = gx0 + (n - 1) * step;
        if (gx0 < 0 || gx_last >= width || gy < 0 || gy >= width) FATAL("candidate outside the grid");
        base0 = (int64_t)gx0 + (int64_t)gy * wstep;
        scorer(base0, n, step);                                /* fills sums[0..n-1] */
        cnt.groups++; cnt.lane_slots += lanes; cnt.lanes_used += n;
        trace(2, "GROUP a=%d yi=%d xi0=%d n=%d", a, yi, xi0, n);
        for (k = 0; k < n; k++) {
          ex = ex0 + (int64_t)k * step * 65536;
          sum = sums[k];
          score = sum << fs;
          if (penalize && sum != 0) {
            pd = penalty(r->dist_coef_q48, r->dist_min_q15, (i128)ex*ex + (i128)ey*ey);
            score = (int64_t)(((i128)score * pd * pa) >> 30);
          }
          trace(2, " %lld", score);
          reducer_push(score, yi*nx + xi0 + k, x0 + (int64_t)k*step*65536, y, rel);
        }
        trace(2, "\n");
      }
    }
  }
  if (red.cnt <= 0) FATAL("no best pose");
  po->best = red.best;  po->ties = red.cnt;
  po->mx  = div_round(red.sx, red.cnt);
  po->my  = div_round(red.sy, red.cnt);
  po->mth = ce.cth + (s2dip_angle)(int32_t)div_round(red.sa, red.cnt);
  trace(1, "PASS n_ang=%d best=%lld mx=%lld my=%lld mth=%08x ties=%d\n", n_ang, best, mx, my, mth, ties);
```

Scorer, one group:

```c
for (k = 0; k < n; k++) sums[k] = 0;
for (i = 0; i < r->n_beams; i++) {
  if (!off_ok[i]) continue;
  idx0 = base0 + off[i];
  row = idx0 >= 0 ? idx0 / wstep : -((-idx0 + wstep - 1) / wstep);   /* floor division */
  col = idx0 - row * wstep;
  cnt.wide_reads++;                                                  /* one per valid beam per group */
  for (k = 0; k < n; k++) {
    idx = idx0 + (int64_t)k * step;
    rw = row; cl = col + (int64_t)k * step;
    while (cl >= wstep) { cl -= wstep; rw++; }                      /* lane runs on into the next row */
    if (idx < 0 || idx >= size) continue;                            /* off the grid: adds nothing */
    if (row_tag[rw] == epoch) sums[k] += cells[idx];
  }
}
```

Penalty:

```c
static int32_t penalty(int64_t coef_q48, int32_t min_q15, i128 d2) {
  int64_t p = (1 << 15) - (int64_t)((coef_q48 * d2) >> 48);   /* i128 product, arithmetic shift */
  return (int32_t)(p < min_q15 ? min_q15 : p);
}
```

Reducer:

```c
reducer_push(score, pos_index, x, y, rel):
  if (fill_table && score > table[pos_index]) table[pos_index] = score;   /* max over angles; starts at 0 */
  if (score > best)       { best = score; sx = x; sy = y; sa = (int32_t)rel; cnt = 1; }
  else if (score == best) { sx += x; sy += y; sa += (int32_t)rel; cnt++; }   /* exact ties only */
```

Key points:
- **Group geometry.** The lanes of a group are consecutive positions on one row:
  `xy_step` cells apart, same angle, same `yi`. The group order is angle →
  row → group. The final values do not depend on the order (max, exact ties,
  sums), but GROUP trace lines and the `groups`/`lane_slots`/`lanes_used`
  counters depend on `lanes`.
- **Lane overflow.** A lane can run past the end of a grid row into the next
  row (flattened addressing). It then reads the cell at the flattened index,
  gated by that row's tag. Do not clip the lane at the row end, or the result
  changes.
- **Distance penalty** uses the offset from the centre (`ex`, `ey`, Q16), not
  the absolute position. It is skipped when `sum == 0` (the score is 0 anyway).
- **Angle penalty** is computed once per angle from `rel`, rounded to 2⁻²⁴ turn.
- `score` = `sum << fs` (26 bits at fs = 8), then
  `(score · pd · pa) >> 30`, floor (arithmetic shift).
- `best` starts at −1, so a pass whose scores are all 0 ties on every candidate.
- The heading mean is a linear mean of the signed 32-bit `rel` values. There is
  no circular mean.
- The positional mean `mx`, `my` is in Q16 cells relative to the new scan, and
  is not snapped to a cell.

## 14. Positional moments (after each coarse or expansion pass)

```c
nx = ps->n_xy; sh = 16 - mom_pos_frac; ss = mom_score_shift;
dx = po->mx - ce.cx; dy = po->my - ce.cy;
pos_norm = pos_xx = pos_xy = pos_yy = 0;
for (yi = 0; yi < nx; yi++) {
  ey = rsr(ps->xy_start_q16 + (int64_t)yi * ps->xy_step * 65536 - dy, sh);
  for (xi = 0; xi < nx; xi++) {
    v = table[yi*nx + xi];                       /* best (penalized) score at this position, over all angles */
    if (v < po->best - r->cov_band) continue;    /* the band uses the UNSHIFTED score; "<" drops */
    if (ss) v = rsr(v, ss);
    ex = rsr(ps->xy_start_q16 + (int64_t)xi * ps->xy_step * 65536 - dx, sh);
    pos_norm += v;  pos_xx += (i128)ex*ex*v;  pos_xy += (i128)ex*ey*v;  pos_yy += (i128)ey*ey*v;
  }
}
trace(1, "MOMENTS_POS norm=%lld xx=%lld xy=%lld yy=%lld\n", (long long)pos_norm, ...);   /* printed as int64 */
```

## 15. Angular moments (after the fine pass)

```c
ps = &r->fine;
gx = (int32_t)rsr(po->mx, 16) + half + border;  gy = (int32_t)rsr(po->my, 16) + half + border;
base0 = gx + gy * wstep;                          /* the cell of the fine best pose: one lane */
ang_norm = ang_tt = 0;
for (a = 0; a < ps->n_ang; a++) {
  th = ce.cth + ps->ang_start + (uint32_t)a * ps->ang_step;   /* ce = the fine pass centre (coarse result) */
  offset_gen_table(r, th);                                     /* emits an OFFSETS line, counts offsets */
  scorer(base0, n = 1, step = 1);                              /* its wide reads count as angular_reads */
  v = sums[0] << score_frac_bits;                              /* NO penalty here */
  if (v < po->best - r->cov_band) continue;                    /* po->best = fine best (penalized) */
  if (mom_score_shift) v = rsr(v, mom_score_shift);
  du = rsr((int32_t)(th - po->mth), mom_ang_shift);
  ang_norm += v;  ang_tt += (i128)du * du * v;
}
trace(1, "MOMENTS_ANG norm=%lld tt=%lld\n", ...);
```

Counters: only `offsets` (in `offset_gen_table`) and `angular_reads` (the
scorer's wide reads, moved out of `wide_reads`) grow here. `groups`,
`lane_slots` and `lanes_used` are not counted for the angular scorer.

There is no "outside the grid" check here; the cell comes from a fine-pass
candidate, which was checked.

## 16. Result

```c
s = &store.pose[new_slot];
out->best  = po.best;   out->n_ties = po.ties;            /* from the last pass run (fine if refine) */
out->pose.x = s->x + (int32_t)rsr((i128)po.mx * (i128)r->cell_to_pose_q16, 16 + 16);
out->pose.y = s->y + (int32_t)rsr((i128)po.my * (i128)r->cell_to_pose_q16, 16 + 16);
out->pose.th = po.mth;
trace(1, "RESULT x=%d y=%d th=%08x best=%lld best_coarse=%lld\n", ...);
```

Without `refine`: best = best_coarse, `has_fine` = 0, angular sums 0, and the
pose comes from the coarse (or last expansion) pass.

## 17. Trace output and hashes

`s2dip_trace(ip, FILE*, level)`: level 0 off, 1 = block results, 2 = also every
stream token. Formats, exactly (printf):

| Level | Line |
|---|---|
| 1 | `MATCH id=%llu set=%d new=%d refs=%d penalize=%d refine=%d` |
| 1 | `STORE slot=%d x=%d y=%d th=%08x hash=%016llx` (in store_scan) |
| 1 | `KEYFRAME t=%llu x=%d y=%d th=%08x -> %d` / `GUESS x=%d y=%d th=%08x -> x=%d y=%d th=%08x` |
| 1 | `POINTS slot=%d n=%d hash=%016llx` |
| 2 | `PT %d %d %lld %lld` (slot, beam, x, y) |
| 1 | `KEPT n=%d hash=%016llx`; level 2: `KEPT %d %lld %lld` (beam, x, y) |
| 1 | `GRID hash=%016llx` |
| 1 | `OFFSETS th=%08x hash=%016llx` |
| 2 | `GROUP a=%d yi=%d xi0=%d n=%d` + ` %lld` per lane |
| 1 | `PASS n_ang=%d best=%lld mx=%lld my=%lld mth=%08x ties=%d` |
| 1 | `MOMENTS_POS norm=%lld xx=%lld xy=%lld yy=%lld`, `MOMENTS_ANG norm=%lld tt=%lld` |
| 1 | `RESULT x=%d y=%d th=%08x best=%lld best_coarse=%lld` |

A line prints when a trace file is set and the trace level is at least the
line's level. `MATCH id` counts matches since creation, starting at 1. `STORE`
hashes the n stored (filtered) codes, 4 bytes each.

Every block's hash starts at `h = 0` (a fresh local per POINTS, KEPT, OFFSETS,
STORE and GRID line). A block with no input prints `0000000000000000`; for
example, a reference scan with no returns gives `POINTS ... n=0 hash=0000000000000000`.

Hash: FNV-1a, 64 bits, prime 1099511628211, with the **non-standard basis
1469598103934665603** (one digit shorter than the standard 14695981039346656037).
The basis is applied when the running value is 0 (`if (h == 0) h = basis`).
Inputs are little-endian bytes:
- range codes: 4 bytes;
- points: beam (4 bytes), x (8), y (8);
- offsets: `off[i]` (8 bytes) for valid beams only;
- grid: for each row 0 to width − 1, `width` cell bytes (zeros for rows with an
  old tag). Padding columns up to `wstep` are not included.

The 128-bit moment sums are printed as `(long long)` casts, and so are the
register results.

## 18. Counters and "seen" maxima

`s2dip_counters` (reset only by `s2dip_counters_reset`): matches, trig_lookups,
points_in, points_kept, pending_max (running max), cells_set, rows_rmw,
rows_cleared, offsets, groups, lane_slots, lanes_used, wide_reads (coarse,
expansion and fine scorer only), angular_reads (the angular-moment scorer).
The golden flow resets the counters before every match, as the RTL does at START.

`s2dip_seen` keeps the largest absolute values: offset_x/y, raw_sum, score,
pt_q16, cand_q16 (y and x0 of each group), pos_acc (xx, yy, norm), ang_acc (tt),
and ties. They are never reset. Use them for width proofs. Each is updated
where its value is computed (`seen64`/`seen128` = keep the largest |v|).
`ties` is the largest tie count of any pass. No check covers these fields.

`s2dip_bits_unsigned(v)` = the number of bits of v (1 for v ≤ 0 or v = 1);
`s2dip_bits_signed(m)` = `s2dip_bits_unsigned(m) + 1`.

## 19. Creation: generics checks and memory sizes

`s2dip_create` FATALs unless: 4 ≤ trig_bits ≤ 24; 1 ≤ cell_bits ≤ 8;
0 ≤ score_frac_bits ≤ 20; 1 ≤ lanes ≤ 64; 8 ≤ range_bits ≤ 32;
1 ≤ mom_pos_frac ≤ 16; 1 ≤ mom_ang_shift ≤ 24; 0 ≤ mom_score_shift ≤ 30.
Memories, all zero-filled: ranges n_slots × max_beams (filled with `none`),
poses n_slots, grid max_grid_side × round8(max_grid_side) bytes, row_tag
max_grid_side × uint32, pending/lx/ly/off max_beams, table max_axis², point
FIFOs max_beams.

`cell_bits` and `max_beams` are not used by the matching arithmetic. Cells are
`uint8_t`; the cell levels come from the registers (`cell_max`, kernel), which
the driver computes from `cell_bits` (driver-and-config.md §3).
