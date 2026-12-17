/*
 * s2dip_check.c - replay a golden vector file on a C IP model and compare.
 *
 * Uses only the public API of ip/s2dip.h, so it checks any reproduction of
 * the model that keeps that interface. Reads the host program of a golden
 * vector file (the CSM RTL vector format, filtered to level-1 events):
 *
 *   LANES n           lane count the golden model ran with (sets the generic)
 *   W addr data       register write (CSM register map, word address)
 *   S slot x y th n   store a scan; followed by D lines with n hex codes
 *   T name            start of a test case
 *   X <line>          expected level-1 trace line of the match
 *   WAIT              end of the command (writes between START and WAIT are
 *                     ignored, as in the IP)
 *   R / RL addr v m   expected result / counter register value
 *   KFCFG n s0.. s1.. keyframe registers (11 fields per stage, see below)
 *   KF t x y th r     keyframe command on odometry sample, expected result r
 *   PG lo.. lc.. od.. g..  pose guess: last_odom, last_corr, odometry, expected guess
 *   other lines       ignored (RESET_NOWAIT, SPLIT, SREST, TICKS, XOFF, END, #)
 *
 * KFCFG stage fields: use_time use_dist use_head use_every_n combine_all t_min
 * d2_min head_min every_n warmup ref_on_final. A KFCFG line creates a fresh IP
 * (keyframe state cleared).
 *
 * Usage:  zcat drive_8m.gvec.gz | ./s2dip_check [-v] [--lanes N]
 *         ./s2dip_check --trig          print the trig-table checks
 * Exit code 0 only if every test matches bit for bit.
 *
 * Build:  cc -O2 -std=c99 -D_POSIX_C_SOURCE=200809L -I<model>/ip \
 *            s2dip_check.c <model>/libs2dip.a -lm -o s2dip_check
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <inttypes.h>
#include "s2dip.h"

/* ---- register map (word addresses), same numbers as csm_regmap.h ---- */
#define A_CTRL 0x0002
#define A_CMD 0x0004
#define A_FMIN 0x0005
#define A_FMAX 0x0006
#define A_SP_SLOT 0x0008
#define A_SP_X 0x0009
#define A_SP_Y 0x000A
#define A_SP_TH 0x000B
#define A_REF0 0x0010
#define SET_BASE(s) (0x0100 + 0x40 * (s))
#define KER_BASE(s) (0x1000 + 0x800 * (s))

static s2dip *ip;
static s2dip_params prm;
static uint32_t regw[0x4000];          /* shadow of every word written */
static int ref_list[32];
static int in_cmd;                     /* between START and WAIT */
static int verbose;
static long n_tests, n_fail, n_checks;
static char tname[256];
static int test_bad;

/* expected and produced event lines of the current test */
static char **xexp;
static int n_xexp, cap_xexp;
static s2dip_result res;
static s2dip_counters cnt;
static int have_res;

static uint64_t w64(uint32_t a) { return (uint64_t)regw[a] | ((uint64_t)regw[a + 1] << 32); }

/* rebuild register set s from the written words */
static void load_pass(uint32_t b, s2dip_pass *p)
{
  p->n_xy = (int32_t)regw[b + 0];
  p->xy_start_q16 = (int64_t)w64(b + 1);
  p->xy_step = (int32_t)regw[b + 3];
  p->n_ang = (int32_t)regw[b + 4];
  p->ang_start = regw[b + 5];
  p->ang_step = regw[b + 6];
}

static void load_regs(void)
{
  s2dip_regs *rg = s2dip_regs_of(ip);
  rg->filter.range_min = regw[A_FMIN];
  rg->filter.range_max = regw[A_FMAX];
  for (int s = 0; s < 2; s++) {
    uint32_t b = SET_BASE(s);
    s2dip_match_regs *m = &rg->match[s];
    m->n_beams = (int32_t)regw[b + 0x00];
    m->beam0 = regw[b + 0x01];
    m->beam_inc_q32 = w64(b + 0x02);
    m->range_to_cell_q32 = w64(b + 0x04);
    m->pose_to_cell_q32 = w64(b + 0x06);
    m->cell_to_pose_q16 = w64(b + 0x08);
    m->roi_side = (int32_t)regw[b + 0x0A];
    m->kernel_half = (int32_t)regw[b + 0x0B];
    m->cell_max = (uint8_t)regw[b + 0x0C];
    m->same_side = (int)regw[b + 0x0D];
    m->same_side_min_d2_q32 = (int64_t)w64(b + 0x0E);
    load_pass(b + 0x10, &m->coarse);
    load_pass(b + 0x18, &m->fine);
    m->n_expand = (int32_t)regw[b + 0x20];
    for (int k = 0; k < S2DIP_MAX_EXPAND; k++) {
      m->exp_n_ang[k] = (int32_t)regw[b + 0x21 + k];
      m->exp_ang_start[k] = regw[b + 0x25 + k];
    }
    m->zero_score = (int64_t)w64(b + 0x2A);
    m->dist_coef_q48 = (int64_t)w64(b + 0x2C);
    m->dist_min_q15 = (int32_t)regw[b + 0x2E];
    m->ang_coef_q48 = (int64_t)w64(b + 0x30);
    m->ang_min_q15 = (int32_t)regw[b + 0x32];
    m->cov_band = (int64_t)w64(b + 0x34);
    for (int k = 0; k < S2DIP_MAX_KERNEL * S2DIP_MAX_KERNEL; k++)
      m->kernel[k] = (uint8_t)regw[KER_BASE(s) + k];
  }
}

static void fail(const char *fmt, const char *a, const char *b)
{
  if (!test_bad) printf("FAIL %s\n", tname);
  test_bad = 1;
  printf("  ");
  printf(fmt, a, b);
  printf("\n");
}

static void run_match(void)
{
  load_regs();
  uint32_t c = regw[A_CMD];
  int set = (int)(c & 1), new_slot = (int)((c >> 1) & 31), pen = (int)((c >> 6) & 1);
  int refine = (int)((c >> 7) & 1), n_refs = (int)((c >> 8) & 63);
  for (int j = 0; j < n_refs && j < 32; j++) ref_list[j] = (int)regw[A_REF0 + j];

  char *buf = NULL;
  size_t len = 0;
  FILE *ms = open_memstream(&buf, &len);
  s2dip_counters_reset(ip);
  s2dip_trace(ip, ms, 1);
  s2dip_cmd_match(ip, set, new_slot, ref_list, n_refs, pen, refine, &res);
  s2dip_trace(ip, NULL, 0);
  fclose(ms);
  cnt = *s2dip_counters_of(ip);
  have_res = 1;

  /* produced level-1 lines, without MATCH */
  int k = 0;
  char *line = buf;
  while (line && *line) {
    char *nl = strchr(line, '\n');
    if (nl) *nl = 0;
    if (strncmp(line, "MATCH", 5) != 0) {
      n_checks++;
      if (k >= n_xexp) fail("extra event: got '%s'%s", line, "");
      else if (strcmp(line, xexp[k]) != 0) fail("event: want '%s'\n    got  '%s'", xexp[k], line);
      k++;
    }
    line = nl ? nl + 1 : NULL;
  }
  for (; k < n_xexp; k++) fail("missing event: want '%s'%s", xexp[k], "");
  free(buf);
}

/* value of a readable result / counter register */
static int reg_value(uint32_t a, uint32_t *v)
{
  uint64_t q;
  switch (a) {
  case 0x40: *v = (uint32_t)res.pose.x; return 1;
  case 0x41: *v = (uint32_t)res.pose.y; return 1;
  case 0x42: *v = res.pose.th; return 1;
  case 0x55: *v = (uint32_t)(res.has_fine | (res.n_expand_used << 4)); return 1;
  case 0x56: *v = (uint32_t)res.n_ties; return 1;
  case 0x64: *v = (uint32_t)cnt.points_in; return 1;
  case 0x65: *v = (uint32_t)cnt.points_kept; return 1;
  case 0x66: *v = (uint32_t)cnt.pending_max; return 1;
  case 0x67: *v = (uint32_t)cnt.cells_set; return 1;
  case 0x68: *v = (uint32_t)cnt.rows_rmw; return 1;
  case 0x69: *v = (uint32_t)cnt.rows_cleared; return 1;
  case 0x6A: *v = (uint32_t)cnt.offsets; return 1;
  case 0x6B: *v = (uint32_t)cnt.groups; return 1;
  case 0x6C: *v = (uint32_t)cnt.lanes_used; return 1;
  case 0x6D: *v = (uint32_t)cnt.wide_reads; return 1;
  case 0x6E: *v = (uint32_t)(cnt.wide_reads >> 32); return 1;
  case 0x6F: *v = (uint32_t)cnt.angular_reads; return 1;
  }
  if (a >= 0x43 && a <= 0x54) {
    uint32_t base = a - ((a - 0x43) & 1);
    switch (base) {
    case 0x43: q = (uint64_t)res.best; break;
    case 0x45: q = (uint64_t)res.best_coarse; break;
    case 0x47: q = (uint64_t)res.full; break;
    case 0x49: q = (uint64_t)(int64_t)res.pos_norm; break;
    case 0x4B: q = (uint64_t)(int64_t)res.pos_xx; break;
    case 0x4D: q = (uint64_t)(int64_t)res.pos_xy; break;
    case 0x4F: q = (uint64_t)(int64_t)res.pos_yy; break;
    case 0x51: q = (uint64_t)(int64_t)res.ang_norm; break;
    case 0x53: q = (uint64_t)(int64_t)res.ang_tt; break;
    default: return 0;
    }
    *v = (a == base) ? (uint32_t)q : (uint32_t)(q >> 32);
    return 1;
  }
  return 0; /* STATUS and other RTL-only registers are not checked here */
}

static void end_test(void)
{
  if (!tname[0]) return;
  n_tests++;
  if (test_bad) n_fail++;
  else if (verbose) printf("ok   %s\n", tname);
  for (int i = 0; i < n_xexp; i++) free(xexp[i]);
  n_xexp = 0;
  tname[0] = 0;
  test_bad = 0;
  have_res = 0;
}

static uint64_t fnv(uint64_t h, const void *d, size_t n)
{
  const uint8_t *p = d;
  for (size_t i = 0; i < n; i++) { h ^= p[i]; h *= 1099511628211ull; }
  return h;
}

static int trig_report(void)
{
  s2dip_params p;
  memset(&p, 0, sizeof p);
  p.max_beams = 16; p.n_slots = 1; p.max_grid_side = 16; p.max_axis = 4; p.lanes = 16;
  p.range_bits = 16; p.cell_bits = 7; p.trig_bits = 16; p.score_frac_bits = 8; p.smear_skip = 1;
  p.mom_score_shift = 8; p.mom_pos_frac = 4; p.mom_ang_shift = 12;
  s2dip *t = s2dip_create(&p);
  uint64_t h = 14695981039346656037ull;  /* standard FNV-1a basis, used only here */
  for (uint32_t i = 0; i < 65536; i++) {
    int32_t c, s;
    s2dip_sincos(t, i << 16, &c, &s);
    h = fnv(h, &c, 4);
    h = fnv(h, &s, 4);
  }
  int32_t c, s;
  printf("trig_bits 16: FNV-1a(cos,sin interleaved, little-endian) = %016" PRIx64 "\n", h);
  uint32_t probe[] = {0, 1u << 16, 0x00008000u, 0x00007FFFu, 0x20000000u, 0x40000000u, 0x80000000u,
                      0x0011a941u, 0xFFFF8000u};
  for (size_t i = 0; i < sizeof probe / sizeof probe[0]; i++) {
    s2dip_sincos(t, probe[i], &c, &s);
    printf("  angle %08x -> cos %11d sin %11d\n", probe[i], c, s);
  }
  s2dip_destroy(t);
  return 0;
}

int main(int argc, char **argv)
{
  int lanes_override = 0;
  for (int i = 1; i < argc; i++) {
    if (!strcmp(argv[i], "-v")) verbose = 1;
    else if (!strcmp(argv[i], "--trig")) return trig_report();
    else if (!strcmp(argv[i], "--lanes") && i + 1 < argc) lanes_override = atoi(argv[++i]);
    else { fprintf(stderr, "usage: %s [-v] [--lanes N] < file.gvec | %s --trig\n", argv[0], argv[0]); return 2; }
  }
  /* generics of the CSM RTL (csm_vecgen rtl_params) */
  memset(&prm, 0, sizeof prm);
  prm.max_beams = 2048; prm.n_slots = 31; prm.max_grid_side = 1693; prm.max_axis = 81;
  prm.lanes = 16; prm.range_bits = 16; prm.cell_bits = 7; prm.trig_bits = 16; prm.score_frac_bits = 8;
  prm.smear_skip = 1; prm.mom_score_shift = 8; prm.mom_pos_frac = 4; prm.mom_ang_shift = 12;

  static char line[1 << 16];
  uint32_t *codes = malloc(2048 * sizeof(uint32_t));
  while (fgets(line, sizeof line, stdin)) {
    line[strcspn(line, "\r\n")] = 0;
    if (!strncmp(line, "LANES ", 6)) {
      prm.lanes = lanes_override ? lanes_override : atoi(line + 6);
      if (ip) s2dip_destroy(ip);
      ip = s2dip_create(&prm);
      continue;
    }
    if (!ip) { ip = s2dip_create(&prm); }
    if (!strncmp(line, "KFCFG ", 6)) {
      end_test();
      static int kf_no;
      snprintf(tname, sizeof tname, "keyframe_cfg%d", kf_no++);
      s2dip_destroy(ip);
      ip = s2dip_create(&prm);
      s2dip_kf_regs *k = &s2dip_regs_of(ip)->kf;
      char *p = line + 6, *e;
      k->n_stages = (int)strtol(p, &e, 10); p = e;
      for (int i = 0; i < 2; i++) {
        s2dip_kf_stage *s = &k->st[i];
        s->use_time = (int)strtol(p, &e, 10); p = e;
        s->use_dist = (int)strtol(p, &e, 10); p = e;
        s->use_head = (int)strtol(p, &e, 10); p = e;
        s->use_every_n = (int)strtol(p, &e, 10); p = e;
        s->combine_all = (int)strtol(p, &e, 10); p = e;
        s->t_min = strtoull(p, &e, 10); p = e;
        s->d2_min = strtoll(p, &e, 10); p = e;
        s->head_min = (uint32_t)strtoul(p, &e, 10); p = e;
        s->every_n = (uint32_t)strtoul(p, &e, 10); p = e;
        s->warmup = (uint32_t)strtoul(p, &e, 10); p = e;
        s->ref_on_final = (int)strtol(p, &e, 10); p = e;
      }
      continue;
    }
    if (!strncmp(line, "KF ", 3)) {
      unsigned long long t;
      int x, y, want;
      unsigned th;
      if (sscanf(line + 3, "%llu %d %d %u %d", &t, &x, &y, &th, &want) != 5) continue;
      s2dip_pose o = {x, y, th};
      int got = s2dip_cmd_keyframe(ip, (uint64_t)t, o);
      n_checks++;
      if (got != want) fail("keyframe: '%s' got the other decision%s", line, "");
      continue;
    }
    if (!strncmp(line, "PG ", 3)) {
      long long v[12];
      if (sscanf(line + 3, "%lld %lld %lld %lld %lld %lld %lld %lld %lld %lld %lld %lld", &v[0], &v[1], &v[2],
                 &v[3], &v[4], &v[5], &v[6], &v[7], &v[8], &v[9], &v[10], &v[11]) != 12) continue;
      s2dip_regs *rg = s2dip_regs_of(ip);
      rg->last_odom = (s2dip_pose){(int32_t)v[0], (int32_t)v[1], (uint32_t)v[2]};
      rg->last_corr = (s2dip_pose){(int32_t)v[3], (int32_t)v[4], (uint32_t)v[5]};
      s2dip_pose g = s2dip_cmd_pose_guess(ip, (s2dip_pose){(int32_t)v[6], (int32_t)v[7], (uint32_t)v[8]});
      n_checks++;
      if (g.x != (int32_t)v[9] || g.y != (int32_t)v[10] || g.th != (uint32_t)v[11])
        fail("pose guess: '%s' differs%s", line, "");
      continue;
    }
    if (line[0] == 'W' && line[1] == ' ') {
      unsigned a, d;
      if (sscanf(line + 2, "%x %x", &a, &d) != 2) continue;
      if (in_cmd) continue;                        /* ignored by the IP during a match */
      if (a == A_CTRL) {
        if (d & 1) { run_match(); in_cmd = 1; }
        if (d & 2) {
          s2dip_pose p = {(int32_t)regw[A_SP_X], (int32_t)regw[A_SP_Y], regw[A_SP_TH]};
          s2dip_cmd_set_pose(ip, (int)regw[A_SP_SLOT], p);
        }
        continue;
      }
      if (a < 0x4000) regw[a] = d;
    } else if (line[0] == 'S' && line[1] == ' ') {
      int slot, n;
      long long x, y;
      unsigned long th;
      if (sscanf(line + 2, "%d %lld %lld %lu %d", &slot, &x, &y, &th, &n) != 5) continue;
      int got = 0;
      while (got < n && fgets(line, sizeof line, stdin)) {
        char *p = line + 1;   /* skip 'D' */
        char *e;
        for (;;) {
          unsigned long v = strtoul(p, &e, 16);
          if (e == p) break;
          if (got < 2048) codes[got] = (uint32_t)v;
          got++;
          p = e;
        }
      }
      load_regs();                                 /* store uses match[0].n_beams and the filter */
      s2dip_pose ps = {(int32_t)x, (int32_t)y, (uint32_t)th};
      s2dip_cmd_store_scan(ip, slot, ps, codes);
    } else if (line[0] == 'T' && line[1] == ' ') {
      end_test();
      snprintf(tname, sizeof tname, "%.250s", line + 2);
    } else if (line[0] == 'X' && line[1] == ' ') {
      if (!strncmp(line, "XOFF", 4)) continue;
      if (n_xexp == cap_xexp) {
        cap_xexp = cap_xexp ? 2 * cap_xexp : 256;
        xexp = realloc(xexp, (size_t)cap_xexp * sizeof *xexp);
      }
      xexp[n_xexp++] = strdup(line + 2);
    } else if (!strcmp(line, "WAIT")) {
      in_cmd = 0;
    } else if ((line[0] == 'R' && line[1] == ' ') || (line[0] == 'R' && line[1] == 'L')) {
      int rl = line[1] == 'L';
      unsigned a, v, m;
      if (sscanf(line + (rl ? 3 : 2), "%x %x %x", &a, &v, &m) != 3) continue;
      if (rl && prm.lanes != 16 && lanes_override) continue;
      uint32_t got;
      if (!have_res || !reg_value(a, &got)) continue;
      n_checks++;
      if ((got & m) != (v & m)) {
        char want[64], have[64];
        snprintf(want, sizeof want, "reg %04x = %08x", a, v & m);
        snprintf(have, sizeof have, "%08x", got & m);
        fail("register: want %s, got %s", want, have);
      }
    }
  }
  end_test();
  printf("%ld tests, %ld failed, %ld checks\n", n_tests, n_fail, n_checks);
  if (ip) s2dip_destroy(ip);
  free(codes);
  return n_fail ? 1 : (n_tests ? 0 : 1);
}
