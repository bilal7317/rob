# Golden values: what a correct reproduction must give

Every number here was produced by the reference model
(`slam2d_cmodel/ip`, the version the CSM RTL is verified against). The full
bit-exact check is `scripts/check_all.sh <model_dir>`. These tables let you
check by eye, and locate a difference.

## Contents
1. Trig table
2. Register values of the RTL profiles
3. Results of the drive and profile matches
4. Operation counters
5. Corner cases
6. Host finish: a worked example
7. Whole-drive regressions (ip_equiv, ip_eval)

## 1. Trig table (trig_bits = 16, Q30)

`s2dip_check --trig`: FNV-1a over (cos, sin) for indices 0 to 65535 (angle
`i << 16`), each value as 4 little-endian bytes, cos first, with the
**standard** basis 14695981039346656037:

    e792cb1d1c3a4695

| Angle | cos | sin |
|---|---|---|
| 0x00000000 | 1073741824 | 0 |
| 0x00010000 | 1073741819 | 102944 |
| 0x00008000 (rounds up to index 1) | 1073741819 | 102944 |
| 0x00007fff (rounds to index 0) | 1073741824 | 0 |
| 0x20000000 (45°) | 759250125 | 759250125 |
| 0x40000000 | 0 | 1073741824 |
| 0x80000000 | −1073741824 | 0 |
| 0x0011a941 | 1073740225 | 1852986 |
| 0xffff8000 (wraps to index 0) | 1073741824 | 0 |

The RTL stores a quarter-wave sine ROM of 16,384 entries (+1 for the quarter
point, which equals 2³⁰) and rebuilds the sign. `csm_vecgen --trig-rom` checks that
reconstruction against these tables: 0 mismatches.

## 2. Register values of the RTL profiles

Driver output (`ip_drv_init` with the RTL generics and wire format), as written
to the RTL. Filter `range_min` = 100 in every profile. Angles are shown as hex
binary angles.

### Register set 0: normal (set 0)

| Register | drive_8m | prof_10m | prof_12m | prof_16m | prof_20m | prof_25m |
|---|---|---|---|---|---|---|
| range_max (filter) | 8000 | 10000 | 12000 | 16000 | 20000 | 25000 |
| n_beams | 1440 (all) |  |  |  |  |  |
| beam0 | 0x80000000 (all) |  |  |  |  |  |
| beam_inc_q32 | 0x2d82d82d82d82e (all) |  |  |  |  |  |
| range_to_cell_q32 | 429496730 | 343597384 | 286331153 | 214748365 | 171798692 | 137438953 |
| pose_to_cell_q32 | 42949673 | 34359738 | 28633115 | 21474836 | 17179869 | 13743895 |
| cell_to_pose_q16 | 6553600 | 8192000 | 9830400 | 13107200 | 16384000 | 20480000 |
| roi_side | 1651 | 1641 | 1633 | 1625 | 1621 | 1617 |
| kernel_half | 20 | 16 | 13 | 10 | 8 | 6 |
| cell_max | 100 (all) |  |  |  |  |  |
| same_side | 1 (all) |  |  |  |  |  |
| same_side_min_d2_q32 | 429496729600 | 274877906944 | 190887435378 | 107374182400 | 68719476736 | 43980465111 |
| coarse.n_xy | 26 | 21 | 17 | 13 | 11 | 9 |
| coarse.xy_start_q16 | -1638400 | -1310720 | -1048576 | -786432 | -655360 | -524288 |
| coarse.xy_step | 2 (all) |  |  |  |  |  |
| coarse.n_ang | 21 (all) |  |  |  |  |  |
| coarse.ang_start | 0xf1c7cc47 (all) |  |  |  |  |  |
| coarse.ang_step | 0x16c052c (all) |  |  |  |  |  |
| fine.n_xy | 3 (all) |  |  |  |  |  |
| fine.xy_start_q16 | -65536 (all) |  |  |  |  |  |
| fine.xy_step | 1 (all) |  |  |  |  |  |
| fine.n_ang | 11 (all) |  |  |  |  |  |
| fine.ang_start | 0xff49fd6a (all) |  |  |  |  |  |
| fine.ang_step | 0x2466eb (all) |  |  |  |  |  |
| n_expand | 3 (all) |  |  |  |  |  |
| exp_n_ang[0] | 41 (all) |  |  |  |  |  |
| exp_n_ang[1] | 61 (all) |  |  |  |  |  |
| exp_n_ang[2] | 81 (all) |  |  |  |  |  |
| exp_n_ang[3] | 0 (all) |  |  |  |  |  |
| exp_ang_start[0] | 0xe38ee8b9 (all) |  |  |  |  |  |
| exp_ang_start[1] | 0xd556052a (all) |  |  |  |  |  |
| exp_ang_start[2] | 0xc71d219c (all) |  |  |  |  |  |
| exp_ang_start[3] | 0x0 (all) |  |  |  |  |  |
| zero_score | 36 (all) |  |  |  |  |  |
| dist_coef_q48 | 85899 | 134218 | 193274 | 343597 | 536871 | 838861 |
| dist_min_q15 | 16384 (all) |  |  |  |  |  |
| ang_coef_q48 | 258726 (all) |  |  |  |  |  |
| ang_min_q15 | 29491 (all) |  |  |  |  |  |
| cov_band | 3686400 (all) |  |  |  |  |  |

### Register set 1: loop (set 1)

| Register | drive_8m | prof_10m | prof_12m | prof_16m | prof_20m | prof_25m |
|---|---|---|---|---|---|---|
| range_max (filter) | 8000 | 10000 | 12000 | 16000 | 20000 | 25000 |
| n_beams | 1440 (all) |  |  |  |  |  |
| beam0 | 0x80000000 (all) |  |  |  |  |  |
| beam_inc_q32 | 0x2d82d82d82d82e (all) |  |  |  |  |  |
| range_to_cell_q32 | 85899346 (all) |  |  |  |  |  |
| pose_to_cell_q32 | 8589935 (all) |  |  |  |  |  |
| cell_to_pose_q16 | 32768000 (all) |  |  |  |  |  |
| roi_side | 481 | 561 | 641 | 801 | 961 | 1161 |
| kernel_half | 1 (all) |  |  |  |  |  |
| cell_max | 100 (all) |  |  |  |  |  |
| same_side | 1 (all) |  |  |  |  |  |
| same_side_min_d2_q32 | 17179869184 (all) |  |  |  |  |  |
| coarse.n_xy | 81 (all) |  |  |  |  |  |
| coarse.xy_start_q16 | -5242880 (all) |  |  |  |  |  |
| coarse.xy_step | 2 (all) |  |  |  |  |  |
| coarse.n_ang | 21 (all) |  |  |  |  |  |
| coarse.ang_start | 0xf1c7cc47 (all) |  |  |  |  |  |
| coarse.ang_step | 0x16c052c (all) |  |  |  |  |  |
| fine.n_xy | 3 (all) |  |  |  |  |  |
| fine.xy_start_q16 | -65536 (all) |  |  |  |  |  |
| fine.xy_step | 1 (all) |  |  |  |  |  |
| fine.n_ang | 11 (all) |  |  |  |  |  |
| fine.ang_start | 0xff49fd6a (all) |  |  |  |  |  |
| fine.ang_step | 0x2466eb (all) |  |  |  |  |  |
| n_expand | 3 (all) |  |  |  |  |  |
| exp_n_ang[0] | 41 (all) |  |  |  |  |  |
| exp_n_ang[1] | 61 (all) |  |  |  |  |  |
| exp_n_ang[2] | 81 (all) |  |  |  |  |  |
| exp_n_ang[3] | 0 (all) |  |  |  |  |  |
| exp_ang_start[0] | 0xe38ee8b9 (all) |  |  |  |  |  |
| exp_ang_start[1] | 0xd556052a (all) |  |  |  |  |  |
| exp_ang_start[2] | 0xc71d219c (all) |  |  |  |  |  |
| exp_ang_start[3] | 0x0 (all) |  |  |  |  |  |
| zero_score | 36 (all) |  |  |  |  |  |
| dist_coef_q48 | 2147484 (all) |  |  |  |  |  |
| dist_min_q15 | 16384 (all) |  |  |  |  |  |
| ang_coef_q48 | 258726 (all) |  |  |  |  |  |
| ang_min_q15 | 29491 (all) |  |  |  |  |  |
| cov_band | 3686400 (all) |  |  |  |  |  |



Kernels of the 8 m profile:
- Kernel set 0: 41 x 41, centre 100, corner 2, sum 57892, row through the centre: [14, 16, 20, 24, 28, 32, 38, 43, 49, 55, 61, 67, 73, 78, 84, 88, 92, 96, 98, 100, 100, 100, 98, 96, 92, 88, 84, 78, 73, 67, 61, 55, 49, 43, 38, 32, 28, 24, 20, 16, 14]
- Kernel set 1: 3 x 3, centre 100, corner 6, sum 224, row through the centre: [25, 100, 25]

Kernel values (8 m set 0, 41 × 41, C layout `kernel[(i+20) + 41·(j+20)]`): the
first row (j = −20) starts `2 2 3 3 4 4 5 6 7 7 8 9 10 11 11 12 12 13 13 13 14`
and is symmetric. Kernel values are 0 to 100 (`cell_max`, 7-bit cells).

## 3. Results of the drive and profile matches

Level-1 events per match (`drive_8m`: the first 5 normal matches and the first 2
loop matches of the 8 m drive; profiles: the first normal and first loop match).

| Test | Level-1 results |
|---|---|
| drive_match1_seq_refs1_pen1_ref1 | GRID hash=a453ff733689bf3b<br>PASS n_ang=21 best=30686638 mx=-65536 my=-65536 mth=0011a940 ties=1<br>MOMENTS_POS norm=5751290 xx=25196975104 xy=582683648 yy=23649063936<br>PASS n_ang=11 best=30733228 mx=0 my=0 mth=0011a941 ties=1<br>MOMENTS_ANG norm=1292754 tt=4313546315457<br>RESULT x=25331 y=17503 th=0011a941 best=30733228 best_coarse=30686638 |
| drive_match2_seq_refs2_pen1_ref1 | GRID hash=86940e5671deeff7<br>PASS n_ang=21 best=31093910 mx=65536 my=-65536 mth=0026b8d3 ties=1<br>MOMENTS_POS norm=6396417 xx=37581958144 xy=-966907904 yy=23360931840<br>PASS n_ang=11 best=31140499 mx=0 my=0 mth=0026b8d4 ties=1<br>MOMENTS_ANG norm=1311456 tt=4379543167281<br>RESULT x=30626 y=17517 th=0026b8d4 best=31140499 best_coarse=31093910 |
| drive_match3_seq_refs3_pen1_ref1 | GRID hash=8004a9fd26a9b5da<br>PASS n_ang=21 best=31886181 mx=-65536 my=-65536 mth=0043ad56 ties=1<br>MOMENTS_POS norm=6700100 xx=40870460416 xy=-902172672 yy=22906085376<br>PASS n_ang=11 best=31974448 mx=-65536 my=0 mth=001f466c ties=1<br>MOMENTS_ANG norm=1345967 tt=4918331596887<br>RESULT x=35838 y=17546 th=001f466c best=31974448 best_coarse=31886181 |
| drive_match4_seq_refs4_pen1_ref1 | GRID hash=168930cc552473f8<br>PASS n_ang=21 best=32582459 mx=-65536 my=-65536 mth=002f847c ties=1<br>MOMENTS_POS norm=6978500 xx=47329581056 xy=-1599456256 yy=22645438464<br>PASS n_ang=11 best=32621340 mx=-65536 my=0 mth=000b1d92 ties=1<br>MOMENTS_ANG norm=1376584 tt=5049518246560<br>RESULT x=41060 y=17568 th=000b1d92 best=32621340 best_coarse=32582459 |
| drive_match5_seq_refs5_pen1_ref1 | GRID hash=956ab7d0be3b1e72<br>PASS n_ang=21 best=33001505 mx=65536 my=-65536 mth=0020a241 ties=1<br>MOMENTS_POS norm=7312284 xx=53071147008 xy=-1040800768 yy=24486098944<br>PASS n_ang=11 best=33032991 mx=0 my=0 mth=0020a242 ties=1<br>MOMENTS_ANG norm=1396199 tt=4674664580471<br>RESULT x=46344 y=17578 th=0020a242 best=33032991 best_coarse=33001505 |
| drive_match68_loop_refs10_pen0_ref0 | GRID hash=c3964c254a1812db<br>PASS n_ang=21 best=30337536 mx=0 my=0 mth=fed39195 ties=1<br>MOMENTS_POS norm=118506 xx=0 xy=0 yy=0<br>RESULT x=34684 y=19199 th=fed39195 best=30337536 best_coarse=30337536 |
| drive_match81_loop_refs10_pen0_ref0 | GRID hash=b3f9e43e1011ba3d<br>PASS n_ang=21 best=33831936 mx=0 my=0 mth=ff85473e ties=1<br>MOMENTS_POS norm=132156 xx=0 xy=0 yy=0<br>RESULT x=93051 y=18387 th=ff85473e best=33831936 best_coarse=33831936 |


Other profiles (GRID hash and RESULT):

#### drive_8m

    drive: laps 1.50 range 8.00 m, beams 1440, seq 0.0100 m / 0.50 m, loop 0.0500 m / 8.00 m
    set 0: roi 1651 kernel 41 width 1693 stride 1696 coarse n_xy 26 n_ang 21
    set 1: roi 481 kernel 3 width 485 stride 488 coarse n_xy 81 n_ang 21
- `drive_match1_seq_refs1_pen1_ref1`: `GRID hash=a453ff733689bf3b`; `RESULT x=25331 y=17503 th=0011a941 best=30733228 best_coarse=30686638`
- `drive_match2_seq_refs2_pen1_ref1`: `GRID hash=86940e5671deeff7`; `RESULT x=30626 y=17517 th=0026b8d4 best=31140499 best_coarse=31093910`
- `drive_match3_seq_refs3_pen1_ref1`: `GRID hash=8004a9fd26a9b5da`; `RESULT x=35838 y=17546 th=001f466c best=31974448 best_coarse=31886181`
- `drive_match4_seq_refs4_pen1_ref1`: `GRID hash=168930cc552473f8`; `RESULT x=41060 y=17568 th=000b1d92 best=32621340 best_coarse=32582459`
- `drive_match5_seq_refs5_pen1_ref1`: `GRID hash=956ab7d0be3b1e72`; `RESULT x=46344 y=17578 th=0020a242 best=33032991 best_coarse=33001505`
- `drive_match68_loop_refs10_pen0_ref0`: `GRID hash=c3964c254a1812db`; `RESULT x=34684 y=19199 th=fed39195 best=30337536 best_coarse=30337536`
- `drive_match81_loop_refs10_pen0_ref0`: `GRID hash=b3f9e43e1011ba3d`; `RESULT x=93051 y=18387 th=ff85473e best=33831936 best_coarse=33831936`

#### prof_10m

    drive: laps 1.50 range 10.00 m, beams 1440, seq 0.0125 m / 0.50 m, loop 0.0500 m / 8.00 m
    set 0: roi 1641 kernel 33 width 1675 stride 1680 coarse n_xy 21 n_ang 21
    set 1: roi 561 kernel 3 width 565 stride 568 coarse n_xy 81 n_ang 21
- `drive_match1_seq_refs1_pen1_ref1`: `GRID hash=51fd03ca9e7e633d`; `RESULT x=25331 y=17503 th=0011a941 best=33928960 best_coarse=33928960`
- `drive_match70_loop_refs10_pen0_ref0`: `GRID hash=9e4abab272cffa4c`; `RESULT x=45201 y=19097 th=ff5a613e best=31763200 best_coarse=31763200`

#### prof_12m

    drive: laps 1.50 range 12.00 m, beams 1440, seq 0.0150 m / 0.48 m, loop 0.0500 m / 8.00 m
    set 0: roi 1633 kernel 27 width 1661 stride 1664 coarse n_xy 17 n_ang 21
    set 1: roi 641 kernel 3 width 645 stride 648 coarse n_xy 81 n_ang 21
- `drive_match1_seq_refs1_pen1_ref1`: `GRID hash=dccd01be2f2b356e`; `RESULT x=25331 y=17503 th=0011a941 best=34014208 best_coarse=34014208`
- `drive_match70_loop_refs11_pen0_ref0`: `GRID hash=158b127a05067838`; `RESULT x=45068 y=19321 th=feed2c7e best=28285952 best_coarse=28285952`

#### prof_16m

    drive: laps 1.50 range 16.00 m, beams 1440, seq 0.0200 m / 0.48 m, loop 0.0500 m / 8.00 m
    set 0: roi 1625 kernel 21 width 1647 stride 1648 coarse n_xy 13 n_ang 21
    set 1: roi 801 kernel 3 width 805 stride 808 coarse n_xy 81 n_ang 21
- `drive_match1_seq_refs1_pen1_ref1`: `GRID hash=83ac32801dc1d6d5`; `RESULT x=25331 y=17503 th=0011a941 best=35708416 best_coarse=35708416`
- `drive_match69_loop_refs10_pen0_ref0`: `GRID hash=1ca36efd3051eefc`; `RESULT x=39747 y=19350 th=ff25b625 best=35236608 best_coarse=35236608`

#### prof_20m

    drive: laps 1.50 range 20.00 m, beams 1440, seq 0.0250 m / 0.50 m, loop 0.0500 m / 8.00 m
    set 0: roi 1621 kernel 17 width 1639 stride 1640 coarse n_xy 11 n_ang 21
    set 1: roi 961 kernel 3 width 965 stride 968 coarse n_xy 81 n_ang 21
- `drive_match1_seq_refs1_pen1_ref1`: `GRID hash=043dd28e80b3eeab`; `RESULT x=25331 y=17503 th=0011a941 best=35786496 best_coarse=35786496`
- `drive_match69_loop_refs10_pen0_ref0`: `GRID hash=00f784b016b54d29`; `RESULT x=40517 y=19091 th=ff25b625 best=36249600 best_coarse=36249600`

#### prof_25m

    drive: laps 1.50 range 25.00 m, beams 1440, seq 0.0312 m / 0.50 m, loop 0.0500 m / 8.00 m
    set 0: roi 1617 kernel 13 width 1631 stride 1632 coarse n_xy 9 n_ang 21
    set 1: roi 1161 kernel 3 width 1165 stride 1168 coarse n_xy 81 n_ang 21
- `drive_match1_seq_refs1_pen1_ref1`: `GRID hash=0d5218ba4ec79fac`; `RESULT x=25331 y=17503 th=0011a941 best=35781888 best_coarse=35781888`
- `drive_match69_loop_refs10_pen0_ref0`: `GRID hash=95737c17d90d8dd2`; `RESULT x=40441 y=19169 th=ff25b625 best=36480000 best_coarse=36480000`


## 4. Operation counters (drive_8m, reset before each match)

| Match | points in / kept | pending max | cells set | rows RMW | rows cleared | offsets | groups | lanes used | wide reads | angular reads |
|---|---|---|---|---|---|---|---|---|---|---|
| match 1 (normal, 1 ref) | 1223 / 1205 | 21 | 969 | 39,729 | 794 | 61,920 | 1,125 | 14,295 | 1,387,125 | 13,563 |
| match 2 (2 refs) | 2456 / 2434 | 22 | 1459 | 59,819 | 793 | 61,920 | 1,125 | 14,295 | 1,401,750 | 13,706 |
| match 3 (3 refs) | 3702 / 3653 | 22 | 1844 | 75,604 | 794 | 61,920 | 1,125 | 14,295 | 1,422,000 | 13,904 |
| match 4 (4 refs) | 4966 / 4779 | 22 | 2083 | 85,403 | 835 | 61,920 | 1,125 | 14,295 | 1,444,500 | 14,124 |
| match 5 (5 refs) | 6250 / 6013 | 22 | 2300 | 94,300 | 835 | 61,920 | 1,125 | 14,295 | 1,461,375 | 14,289 |
| match 68 (loop, 10 refs) | 12832 / 12697 | 22 | 993 | 2,979 | 157 | 30,240 | 10,206 | 137,781 | 12,828,942 | 0 |
| match 81 (loop, 10 refs) | 13084 / 12895 | 29 | 1221 | 3,663 | 178 | 30,240 | 10,206 | 137,781 | 13,584,186 | 0 |

Checks by hand:
- lanes used, normal = 26·26·21 + 3·3·11 = 14,295;
- lanes used, loop = 81·81·21 = 137,781;
- offsets, normal = (21 + 11 + 11) · 1440 = 61,920 (coarse, fine, angular);
- rows RMW = 41 · cells set (8 m set 0, 41 kernel rows).

## 5. Corner cases (`assets/golden/corners.gvec.gz`, from `scripts/gen_corners.c`)

| Case | What it pins down | Key expected values |
|---|---|---|
| tie_mean_neg_half | `div_round` half away from zero, negative | coarse ties at rel −3, −2 → mth = cth − 3 (`0ffffffd`); fine ties at −5, −4 → −5 (`0ffffff8`) |
| tie_mean_pos_half | positive half; fine mean −0.5 → −1 | `mth=10000003`, then `10000002`, ties = 4 |
| side_collinear | side filter `ss == 0` keeps (`>=`) | `KEPT n=355`, `KEPT n=315` |
| ang_pen_round_neg / _pos | `rsr(rel, 8)` at a ...80 half in the angle penalty | best = 2464067 / 1692317 (coarse) |
| cov_band_edge | a score exactly at best − cov_band is kept (`<` drops) | `MOMENTS_POS norm=60937 xx=0 xy=0 yy=29277184` |
| expand_all | 4 expansions; FLAGS = 0x41 | five PASS lines with n_ang 5, 3, 4, 5, 2 |
| no_refine | no fine pass; FLAGS = 0 | `RESULT ... best=9126912 best_coarse=9126912` |

The keyframe and pose-guess vectors (`kf_guess.gvec.gz`) have 24 configurations,
including the SLAM Toolbox pair (§2 of driver-and-config.md). Each has 300
odometry samples on 50 ms / 5 mm / 2²⁴ grids, so every `>=` boundary is
hit, plus 25 pose guesses per configuration (600 in total). In total there are
7,200 keyframe decisions, 1,491 of them accepts.

## 6. Host finish: a worked example (drive_8m match 1)

Inputs: res = 0.01 m, full = 1440·100·2⁸ = 36,864,000, best = 30,733,228,
best_coarse = 30,686,638, pos_norm = 5,751,290, xx = 25,196,975,104,
xy = 582,683,648, yy = 23,649,063,936, ang_norm = 1,292,754,
tt = 4,313,546,315,457, generics 8 / 4 / 12.

| Output | Value |
|---|---|
| response | 0.8336921657986112 |
| cov xx, xy, yy (m²) | 2.055873e-03, 4.754236e-05, 1.929576e-03 |
| cov θθ (rad²) | 1.198060e-04 |

These come from evaluating the §6 formulas of `driver-and-config.md` in
double precision. The RTL does not produce them; they check a reproduced
driver.

## 7. Whole-drive regressions

`./ip_equiv` (restructured model against the previous flat model
`tb/s2dip_v1.c`, 110 matches per configuration), about 45 s:

    proposed, 16 lanes                     0 of 110 matches differ
    proposed, 1 lane                       0 of 110 matches differ
    proposed, 7 lanes                      0 of 110 matches differ
    fine formats, 32 lanes                 0 of 110 matches differ
    4-bit cells, no blur skip, 16 lanes    0 of 110 matches differ
    PASS: bit-identical on every match

`./ip_eval --only PROPOSED --only B0` (shadow test against the golden model,
25 m laser, 1.5 laps), about 10 s. This is the regression for the whole chain:
golden model, simulator, driver, IP model and host finish. The numbers must
match exactly, except the CPU time.

```
Shadow run: 1.50 laps, 101 nodes, 5 loops closed, golden RMS 0.021 m (10 s CPU)

normal match: 100 matches. Difference from the golden result.
  variant          diff max pos mm mean pos mm max th mrad  max resp    cov xx    cov yy    cov th   ties
  B0                  1      9.997      0.104      0.000  4.21e-05  1.39e-02  2.56e-02  1.50e-03      0
  PROPOSED            7     10.049      0.639      3.490  1.99e-04  9.86e-02  6.91e-02  9.92e-02      0

loop coarse: 5 matches. Difference from the golden result.
  variant          diff max pos mm mean pos mm max th mrad  max resp    cov xx    cov yy    cov th   ties
  B0                  0      0.005      0.003      0.000  0.00e+00  0.00e+00  0.00e+00  0.00e+00      0
  PROPOSED            0      0.044      0.033      0.000  2.47e-03  2.65e-03  2.65e-03  0.00e+00      0

loop fine: 5 matches. Difference from the golden result.
  variant          diff max pos mm mean pos mm max th mrad  max resp    cov xx    cov yy    cov th   ties
  B0                  0      0.005      0.003      0.000  1.39e-05  4.80e-02  1.47e-02  3.00e-05      0
  PROPOSED            0      0.044      0.033      0.000  6.25e-05  4.81e-02  1.48e-02  5.48e-05      0

Keyframe test and pose guess of the IP
  variant          kf mismatch   guess max mm guess max mrad
  B0                  0 of 1167         0.0188         0.0000
  PROPOSED            0 of 1167         0.1761         0.0000

Largest values seen, and the bits they need
  variant         off x,y raw sum   score   point    cand  pos acc  ang acc  ties
  B0                   12      18      34      28      24       61       67     1
  PROPOSED             12      18      26      28      24       37       43     1

On-chip memory estimate, Mb (1 Mb = 1024 x 1024 bits)
  variant             grid offsets new pts ref pts   table   store  ranges  kernel    trig    total
  B0                198.09   0.037   0.080   0.170   0.213   0.000   1.365   0.013   7.750   207.72
  PROPOSED          173.34   0.037   0.080   0.170   0.163   0.000   0.684   0.011   0.484   174.97

Operations per match, normal and loop together (to size the RTL)
  variant           pts in pts kept  pend max blur rows rows clr wide reads  lane use   ang rd
  B0                 13938    13123        29    157964      979    2179025     80.9%    14840
  PROPOSED           13938    13125        29    158106      979    2179025     80.9%    14840

Longest list of reference scans per kind of match:  normal match 10  near-chain match 0  loop coarse 14  loop fine 14

real	0m10.395s
user	0m10.361s
sys	0m0.028s
```

IP_MODEL.md §6.1 reports the same headline: B0 differs on 1 of 100 normal
matches (a near-tie), PROPOSED on 7. Keyframe decisions are identical on all
1,167 scans.
