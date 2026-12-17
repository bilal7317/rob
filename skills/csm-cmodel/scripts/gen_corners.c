/*
 * gen_corners.c - directed corner cases for the C IP model, written as a
 * golden vector file (same format as the CSM RTL vectors, level-1 events).
 *
 * Run with the REFERENCE model (slam2d_cmodel/ip) to make the golden file;
 * the reproduction is then checked with s2dip_check. Each case targets a
 * rounding or comparison rule that the drive and random vectors do not hit:
 *
 *   tie_mean_neg_half   div_round of a negative exact half (heading mean of ties)
 *   tie_mean_pos_half   div_round of a positive exact half
 *   side_collinear      side filter cross product exactly 0 (ss >= 0 keeps)
 *   ang_pen_round_neg   angle penalty rsr(rel, 8) at a ...80 half, negative rel
 *   ang_pen_round_pos   same, positive rel
 *   cov_band_edge       a score exactly at best - cov_band (kept: "<" drops)
 *   expand_all          zero_score above any score: every expansion runs
 *   no_refine           refine = 0: result from the coarse pass only
 *
 * Build:  cc -O2 -std=c99 -D_POSIX_C_SOURCE=200809L -I<ref>/ip gen_corners.c <ref>/libs2dip.a -lm
 * Usage:  ./gen_corners > corners.gvec
 *         ./gen_corners --kf > kf_guess.gvec   (keyframe test and pose guess)
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "s2dip.h"

#define PI_D 3.14159265358979323846
#define SET_BASE(s) (0x0100 + 0x40 * (s))
#define KER_BASE(s) (0x1000 + 0x800 * (s))

static s2dip *ip;

static void W(unsigned a, unsigned d) { printf("W %04x %08x\n", a, d); }
static void W64(unsigned a, uint64_t v) { W(a, (uint32_t)v); W(a + 1, (uint32_t)(v >> 32)); }
static void R(unsigned a, uint32_t v) { printf("R %04x %08x ffffffff\n", a, v); }
static void R64(unsigned a, uint64_t v) { R(a, (uint32_t)v); R(a + 1, (uint32_t)(v >> 32)); }

static void emit_pass(unsigned b, const s2dip_pass *p)
{
  W(b + 0, (uint32_t)p->n_xy); W64(b + 1, (uint64_t)p->xy_start_q16); W(b + 3, (uint32_t)p->xy_step);
  W(b + 4, (uint32_t)p->n_ang); W(b + 5, p->ang_start); W(b + 6, p->ang_step);
}

static void emit_regs(void)
{
  s2dip_regs *rg = s2dip_regs_of(ip);
  W(0x5, rg->filter.range_min);
  W(0x6, rg->filter.range_max);
  for (int s = 0; s < 2; s++) {
    const s2dip_match_regs *m = &rg->match[s];
    unsigned b = SET_BASE(s);
    W(b + 0x00, (uint32_t)m->n_beams); W(b + 0x01, m->beam0); W64(b + 0x02, m->beam_inc_q32);
    W64(b + 0x04, m->range_to_cell_q32); W64(b + 0x06, m->pose_to_cell_q32); W64(b + 0x08, m->cell_to_pose_q16);
    W(b + 0x0A, (uint32_t)m->roi_side); W(b + 0x0B, (uint32_t)m->kernel_half); W(b + 0x0C, m->cell_max);
    W(b + 0x0D, (uint32_t)m->same_side); W64(b + 0x0E, (uint64_t)m->same_side_min_d2_q32);
    emit_pass(b + 0x10, &m->coarse); emit_pass(b + 0x18, &m->fine);
    W(b + 0x20, (uint32_t)m->n_expand);
    for (int k = 0; k < S2DIP_MAX_EXPAND; k++) { W(b + 0x21 + k, (uint32_t)m->exp_n_ang[k]); W(b + 0x25 + k, m->exp_ang_start[k]); }
    W64(b + 0x2A, (uint64_t)m->zero_score); W64(b + 0x2C, (uint64_t)m->dist_coef_q48); W(b + 0x2E, (uint32_t)m->dist_min_q15);
    W64(b + 0x30, (uint64_t)m->ang_coef_q48); W(b + 0x32, (uint32_t)m->ang_min_q15); W64(b + 0x34, (uint64_t)m->cov_band);
    int ks = 2 * m->kernel_half + 1;
    for (int k = 0; k < ks * ks; k++) W(KER_BASE(s) + (unsigned)k, m->kernel[k]);
  }
}

static void store(int slot, s2dip_pose p, const uint32_t *raw, int n)
{
  s2dip_cmd_store_scan(ip, slot, p, raw);
  printf("S %d %d %d %u %d\n", slot, p.x, p.y, p.th, n);
  for (int i = 0; i < n; i += 32) {
    printf("D");
    for (int k = i; k < n && k < i + 32; k++) printf(" %x", raw[k]);
    printf("\n");
  }
}

static void match(const char *name, int set, int new_slot, const int *refs, int n_refs, int pen, int refine)
{
  char *buf = NULL;
  size_t len = 0;
  FILE *ms = open_memstream(&buf, &len);
  s2dip_counters_reset(ip);
  s2dip_trace(ip, ms, 1);
  s2dip_result r;
  s2dip_cmd_match(ip, set, new_slot, refs, n_refs, pen, refine, &r);
  s2dip_trace(ip, NULL, 0);
  fclose(ms);
  printf("T %s\n", name);
  for (char *l = strtok(buf, "\n"); l; l = strtok(NULL, "\n"))
    if (strncmp(l, "MATCH", 5)) printf("X %s\n", l);
  free(buf);
  for (int j = 0; j < n_refs; j++) W(0x10 + (unsigned)j, (uint32_t)refs[j]);
  W(0x4, (uint32_t)(set | (new_slot << 1) | (pen << 6) | (refine << 7) | (n_refs << 8)));
  W(0x2, 1);
  printf("WAIT\n");
  R(0x40, (uint32_t)r.pose.x); R(0x41, (uint32_t)r.pose.y); R(0x42, r.pose.th);
  R64(0x43, (uint64_t)r.best); R64(0x45, (uint64_t)r.best_coarse); R64(0x47, (uint64_t)r.full);
  R64(0x49, (uint64_t)(int64_t)r.pos_norm); R64(0x4B, (uint64_t)(int64_t)r.pos_xx);
  R64(0x4D, (uint64_t)(int64_t)r.pos_xy); R64(0x4F, (uint64_t)(int64_t)r.pos_yy);
  R64(0x51, (uint64_t)(int64_t)r.ang_norm); R64(0x53, (uint64_t)(int64_t)r.ang_tt);
  R(0x55, (uint32_t)(r.has_fine | (r.n_expand_used << 4))); R(0x56, (uint32_t)r.n_ties);
  const s2dip_counters *c = s2dip_counters_of(ip);
  R(0x64, (uint32_t)c->points_in); R(0x65, (uint32_t)c->points_kept); R(0x66, (uint32_t)c->pending_max);
  R(0x67, (uint32_t)c->cells_set); R(0x68, (uint32_t)c->rows_rmw); R(0x69, (uint32_t)c->rows_cleared);
  R(0x6A, (uint32_t)c->offsets); R(0x6B, (uint32_t)c->groups); R(0x6C, (uint32_t)c->lanes_used);
  R64(0x6D, c->wide_reads); R(0x6F, (uint32_t)c->angular_reads);
}

/* a plain register set: 1 cm cells, 1 mm ranges, 0.1 mm poses, small grid */
static void base_set(s2dip_match_regs *m, int n_beams)
{
  memset(m, 0, sizeof *m);
  m->n_beams = n_beams;
  m->beam0 = 0x80000000u;
  m->beam_inc_q32 = (uint64_t)((((unsigned __int128)1) << 64) / (unsigned)n_beams);
  m->range_to_cell_q32 = (uint64_t)llround(1e-3 / 0.01 * 4294967296.0);
  m->pose_to_cell_q32 = (uint64_t)llround(1e-4 / 0.01 * 4294967296.0);
  m->cell_to_pose_q16 = (uint64_t)llround(0.01 / 1e-4 * 65536.0);
  m->roi_side = 301;
  m->kernel_half = 2;
  m->cell_max = 100;
  static const uint8_t k5[25] = {14, 32, 41, 32, 14, 32, 74, 95, 74, 32, 41, 95, 100, 95, 41,
                                 32, 74, 95, 74, 32, 14, 32, 41, 32, 14};
  memcpy(m->kernel, k5, sizeof k5);
  m->same_side = 1;
  m->same_side_min_d2_q32 = llround(10.0 * 10.0 * 4294967296.0);
  m->coarse = (s2dip_pass){7, -3 * 2 * 65536, 2, 5, (uint32_t)-(2 * (1 << 22)), 1u << 22};
  m->fine = (s2dip_pass){3, -65536, 1, 5, (uint32_t)-(2 * (1 << 20)), 1u << 20};
  m->n_expand = 0;
  m->zero_score = -1;
  m->dist_coef_q48 = 1 << 20;
  m->dist_min_q15 = 16384;
  m->ang_coef_q48 = 1 << 16;
  m->ang_min_q15 = 29491;
  m->cov_band = ((int64_t)n_beams * 100 << 8) / 10;
}

/* a room-like scan: distance to the walls of a 2.4 m x 1.6 m box, mm codes */
static void room_scan(uint32_t *raw, int n, double cx, double cy, double th)
{
  for (int i = 0; i < n; i++) {
    double a = th - PI_D + 2.0 * PI_D * i / n, c = cos(a), s = sin(a), d = 1e9;
    if (c > 1e-9) d = fmin(d, (1.2 - cx) / c);
    if (c < -1e-9) d = fmin(d, (-1.2 - cx) / c);
    if (s > 1e-9) d = fmin(d, (0.8 - cy) / s);
    if (s < -1e-9) d = fmin(d, (-0.8 - cy) / s);
    raw[i] = (uint32_t)llround(d * 1000.0);
  }
}

/* ---- keyframe test and pose guess: directed + random sequences (--kf) ---- */
static uint64_t ks = 0x2545F4914F6CDD1Dull;
static uint64_t krnd(void) { ks ^= ks << 13; ks ^= ks >> 7; ks ^= ks << 17; return ks; }
static int64_t krr(int64_t lo, int64_t hi) { return lo + (int64_t)(krnd() % (uint64_t)(hi - lo + 1)); }

static void kf_emit_cfg(const s2dip_kf_regs *k)
{
  printf("KFCFG %d", k->n_stages);
  for (int i = 0; i < 2; i++) {
    const s2dip_kf_stage *s = &k->st[i];
    printf(" %d %d %d %d %d %llu %lld %u %u %u %d", s->use_time, s->use_dist, s->use_head, s->use_every_n,
           s->combine_all, (unsigned long long)s->t_min, (long long)s->d2_min, s->head_min, s->every_n,
           s->warmup, s->ref_on_final);
  }
  printf("\n");
}

static int run_kf(void)
{
  s2dip_params p;
  memset(&p, 0, sizeof p);
  p.max_beams = 16; p.n_slots = 1; p.max_grid_side = 16; p.max_axis = 4; p.lanes = 16;
  p.range_bits = 16; p.cell_bits = 7; p.trig_bits = 16; p.score_frac_bits = 8; p.smear_skip = 1;
  p.mom_score_shift = 8; p.mom_pos_frac = 4; p.mom_ang_shift = 12;
  printf("# keyframe test and pose guess (gen_corners.c --kf)\n");
  for (int cfg = 0; cfg < 24; cfg++) {
    s2dip *k = s2dip_create(&p);
    s2dip_regs *rg = s2dip_regs_of(k);
    s2dip_kf_regs *kr = &rg->kf;
    memset(kr, 0, sizeof *kr);
    /* quantized values so that the ">=" boundaries are hit exactly:
       time in 50 ms units, moves along x in 5 mm units, headings in 2^24 units */
    if (cfg == 0) {   /* SLAM Toolbox stages as ip_drv_init writes them (0.1 mm poses) */
      kr->n_stages = 2;
      kr->st[0] = (s2dip_kf_stage){1, 1, 0, 0, 1, 500000, 20000000, 0, 0, 5, 0};
      kr->st[1] = (s2dip_kf_stage){1, 1, 1, 0, 0, 3600000000ull, 24999900, 341782638u, 0, 0, 1};
    } else {          /* random rules */
      kr->n_stages = cfg < 4 ? 1 : 2;
      for (int i = 0; i < 2; i++) {
        s2dip_kf_stage *st = &kr->st[i];
        st->use_time = (int)krr(0, 1); st->use_dist = (int)krr(0, 1); st->use_head = (int)krr(0, 1);
        st->use_every_n = (int)krr(0, 1); st->combine_all = (int)krr(0, 1);
        st->t_min = (uint64_t)krr(0, 8) * 50000u;
        int64_t dq = krr(0, 12) * 50;                    /* 5 mm units, in 0.1 mm counts */
        st->d2_min = krr(0, 9) ? dq * dq : -krr(0, 5);
        st->head_min = (uint32_t)krr(0, 6) << 24;
        st->every_n = (uint32_t)krr(0, 6);
        st->warmup = (uint32_t)(krr(0, 3) ? 0 : krr(1, 8));
        st->ref_on_final = (int)krr(0, 1);
      }
      if (cfg % 3 == 1) { kr->st[0].ref_on_final = 1; kr->st[1].combine_all = 1; }  /* stage 0 passes, 1 fails */
      if (cfg == 2 || cfg == 5) {   /* a stage with no rule: "all" of nothing must not pass */
        kr->st[cfg == 2 ? 0 : 1].use_time = kr->st[cfg == 2 ? 0 : 1].use_dist = 0;
        kr->st[cfg == 2 ? 0 : 1].use_head = kr->st[cfg == 2 ? 0 : 1].use_every_n = 0;
        kr->st[cfg == 2 ? 0 : 1].combine_all = 1;
      }
    }
    kf_emit_cfg(kr);
    uint64_t t = (uint64_t)krr(0, 20) * 50000u;
    s2dip_pose o = {(int32_t)krr(-2000, 2000) * 50, (int32_t)krr(-2000, 2000) * 50, (uint32_t)krr(0, 255) << 24};
    for (int i = 0; i < 300; i++) {
      t += (uint64_t)krr(1, 4) * 50000u;
      int axis = (int)krr(0, 1);
      int32_t mv = (int32_t)krr(-3, 3) * 50;
      if (axis) o.x += mv; else o.y += mv;
      o.th += (uint32_t)((int32_t)krr(-2, 2) << 24);
      if (i % 97 == 50) o.x = (int32_t)((uint32_t)o.x + 0x7FFFFF00u);  /* large jump: wrap of x - ref */
      int r = s2dip_cmd_keyframe(k, t, o);
      printf("KF %llu %d %d %u %d\n", (unsigned long long)t, o.x, o.y, o.th, r);
    }
    for (int i = 0; i < 25; i++) {   /* pose guess */
      s2dip_pose lo = {(int32_t)krnd(), (int32_t)krnd(), (uint32_t)krnd()};
      s2dip_pose lc = {lo.x + (int32_t)krr(-30000, 30000), lo.y + (int32_t)krr(-30000, 30000),
                       lo.th + (uint32_t)krr(-(1 << 27), 1 << 27)};
      s2dip_pose od = {lo.x + (int32_t)krr(-20000, 20000), lo.y + (int32_t)krr(-20000, 20000),
                       lo.th + (uint32_t)krr(-(1 << 28), 1 << 28)};
      if (i % 10 == 0) { lc = lo; }   /* no correction yet */
      if (i % 10 == 1) { lc.th = lo.th + 0x80000000u; }   /* half-turn correction */
      rg->last_odom = lo;
      rg->last_corr = lc;
      s2dip_pose g = s2dip_cmd_pose_guess(k, od);
      printf("PG %d %d %u %d %d %u %d %d %u %d %d %u\n", lo.x, lo.y, lo.th, lc.x, lc.y, lc.th, od.x, od.y,
             od.th, g.x, g.y, g.th);
    }
    s2dip_destroy(k);
  }
  printf("END\n");
  return 0;
}

int main(int argc, char **argv)
{
  if (argc > 1 && !strcmp(argv[1], "--kf")) return run_kf();
  s2dip_params p;
  memset(&p, 0, sizeof p);
  p.max_beams = 2048; p.n_slots = 31; p.max_grid_side = 1693; p.max_axis = 81; p.lanes = 16;
  p.range_bits = 16; p.cell_bits = 7; p.trig_bits = 16; p.score_frac_bits = 8; p.smear_skip = 1;
  p.mom_score_shift = 8; p.mom_pos_frac = 4; p.mom_ang_shift = 12;
  ip = s2dip_create(&p);
  s2dip_regs *rg = s2dip_regs_of(ip);
  printf("LANES 16\n# corner cases for the C IP model (gen_corners.c)\n");
  uint32_t raw[2048];
  int nb = 360;
  rg->filter.range_min = 50;
  rg->filter.range_max = 30000;
  base_set(&rg->match[0], nb);
  base_set(&rg->match[1], nb);
  s2dip_pose c0 = {12345, -6789, 0x10000000u};

  /* 1, 2: empty grid (no references): every candidate ties at score 0 */
  room_scan(raw, nb, 0.1, -0.05, 0.0);
  emit_regs();
  store(0, c0, raw, nb);
  {
    s2dip_match_regs *m = &rg->match[0];
    m->coarse = (s2dip_pass){1, 0, 2, 2, 0xFFFFFFFDu, 1};   /* rel -3, -2: mean -2.5 */
    m->fine = (s2dip_pass){1, 0, 1, 2, 0xFFFFFFFBu, 1};     /* rel -5, -4: mean -4.5 */
    emit_regs();
    match("tie_mean_neg_half", 0, 0, NULL, 0, 0, 1);
    m->coarse = (s2dip_pass){1, 0, 2, 2, 2, 1};             /* 2, 3: mean 2.5 */
    m->fine = (s2dip_pass){1, 0, 1, 4, 0xFFFFFFFEu, 1};     /* -2..1: mean -0.5 */
    emit_regs();
    match("tie_mean_pos_half", 0, 0, NULL, 0, 0, 1);
  }

  /* 3: every beam on one ray: the side-filter cross product is exactly 0 */
  base_set(&rg->match[0], nb);
  {
    s2dip_match_regs *m = &rg->match[0];
    m->beam_inc_q32 = 0;
    m->same_side_min_d2_q32 = llround(3.0 * 3.0 * 4294967296.0);
    for (int i = 0; i < nb; i++) raw[i] = (uint32_t)(300 + 7 * (i % 40) + (i / 40) * 3);
    emit_regs();
    s2dip_pose ax = {c0.x, c0.y, 0x80000000u};   /* beam0 + th = 0: points on the x axis, y = 0 */
    store(1, ax, raw, nb);
    store(2, (s2dip_pose){c0.x + 50, c0.y - 30, ax.th}, raw, nb);
    int r12[2] = {1, 2};
    match("side_collinear", 0, 1, r12, 2, 1, 1);
  }

  /* 4, 5: angle penalty, rel with low byte 0x80 (rsr rounds half up) */
  base_set(&rg->match[0], nb);
  {
    s2dip_match_regs *m = &rg->match[0];
    m->ang_coef_q48 = 0xC0000000ll;
    m->ang_min_q15 = 0;
    room_scan(raw, nb, 0.1, -0.05, 0.0);
    emit_regs();
    store(3, c0, raw, nb);
    room_scan(raw, nb, 0.12, -0.04, 0.02);
    store(4, (s2dip_pose){c0.x + 200, c0.y + 100, c0.th + 0x00380000u}, raw, nb);
    int r4[1] = {4};
    m->coarse = (s2dip_pass){7, -6 * 65536, 2, 6, 0xFF4F0080u, 0x00008000u};  /* negative rel, ...80 */
    emit_regs();
    match("ang_pen_round_neg", 0, 3, r4, 1, 1, 1);
    m->coarse = (s2dip_pass){7, -6 * 65536, 2, 6, 0x00AF0080u, 0x00008000u};  /* positive rel, ...80 */
    emit_regs();
    match("ang_pen_round_pos", 0, 3, r4, 1, 1, 1);
  }

  /* 6: cov_band edge: band = best - (a score that exists), found by a first run */
  base_set(&rg->match[0], nb);
  {
    s2dip_match_regs *m = &rg->match[0];
    int r4[1] = {4};
    s2dip_result r0;
    m->cov_band = 0;
    s2dip_cmd_match(ip, 0, 3, r4, 1, 0, 0, &r0);
    /* second-best positional score of that pass: scan the score levels from the sums */
    int64_t lo = 0, hi = r0.best, band = 0;
    for (int it = 0; it < 64 && lo < hi; it++) {   /* smallest band that adds a position */
      int64_t mid = lo + (hi - lo) / 2;
      m->cov_band = mid;
      s2dip_result rr;
      s2dip_cmd_match(ip, 0, 3, r4, 1, 0, 0, &rr);
      if (rr.pos_norm > r0.pos_norm) hi = mid; else lo = mid + 1;
    }
    band = lo;   /* best - band equals a real score: that position sits exactly on the edge */
    m->cov_band = band;
    emit_regs();
    match("cov_band_edge", 0, 3, r4, 1, 0, 1);
  }

  /* 7: zero_score above any score: all four expansions run */
  base_set(&rg->match[1], nb);
  {
    s2dip_match_regs *m = &rg->match[1];
    m->n_expand = 4;
    m->zero_score = (int64_t)1 << 40;
    m->exp_n_ang[0] = 3; m->exp_ang_start[0] = 0xFF000000u;
    m->exp_n_ang[1] = 4; m->exp_ang_start[1] = 0xFE800000u;
    m->exp_n_ang[2] = 5; m->exp_ang_start[2] = 0xFE000000u;
    m->exp_n_ang[3] = 2; m->exp_ang_start[3] = 0x00400000u;
    emit_regs();
    int r4[1] = {4};
    match("expand_all", 1, 3, r4, 1, 1, 1);
  }

  /* 8: refine = 0 */
  {
    int r34[2] = {4, 3};
    match("no_refine", 0, 0, r34, 2, 1, 0);
  }

  printf("END\n");
  s2dip_destroy(ip);
  return 0;
}
