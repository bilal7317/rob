# CSM IP on Agilex 5E 065B: memory, beams and window size, step by step

Date: 2026-12-15. IP version: run-29 RTL (299.04 MHz post-fit, seed 2), bit-exact to the C IP model.
Device: A5ED065BB32AE6S (Agilex 5E 065B, speed grade −6).

## Contents

1. [Why on-chip memory is at 79 %, how to reduce it, and the trade-offs](#1-why-on-chip-memory-is-at-79--how-to-reduce-it-and-the-trade-offs)
2. [Beams: memory, throughput and the minimum clock](#2-beams-memory-throughput-and-the-minimum-clock)
3. [Window size: memory, throughput and the minimum clock](#3-window-size-memory-throughput-and-the-minimum-clock)
4. [The skill documents](#4-the-skill-documents)
5. [Where the numbers come from](#5-where-the-numbers-come-from)

## Symbols used throughout

| Symbol | Meaning | Value in run 29 |
|---|---|---|
| N | beams (bins) per scan sent to the IP | 1,440 tested; 2,048 maximum |
| N_max | beams the IP is built for (generic) | 2,048 |
| D | maximum range gate | 8 m |
| r | cell size, normal match | 1 cm |
| S | search window, normal match (total xy width) | 0.5 m |
| σ | blur (smear) deviation | 10 cm |
| h, K | kernel half-width h = round(2σ/r), kernel rows K = 2h + 1 | 20, 41 |
| b | bits per grid cell | 7 (values 0 to 100) |
| W, P | grid width (cells), row stride P = 8⌈W/8⌉ | 1,693, 1,696 |
| B | grid banks | 8 |
| n_xy | candidate positions per axis (2 cells apart) | 26 normal, 81 loop |
| n_θ, n_f | coarse and fine orientations | 21, 11 |
| L, E | scorer lanes, scorer engines (grid read channels) | 16, 1 |
| R, R_l | reference scans per normal / loop match | 10, 20 (worst case) |
| ρ | share of beams with a return | 1 (worst case) |
| a, β | grid-build cost per point: a + β·K clocks | 20, 0.975 (fit to run 29) |
| f | clock | 299.04 MHz |
| C_n, C_l | clocks per normal / loop match | — |

One M20K block holds 20,480 bits (512 × 40, or 1,024 × 20, or 2,048 × 10).

---

## 1. Why on-chip memory is at 79 %, how to reduce it, and the trade-offs

```
Total block memory bits : 22,795,248 / 32,993,280 ( 69 % )
Total RAM Blocks        : 1,277 / 1,611 ( 79 % )
```

### Step 1: where the 1,277 blocks go (from the run-29 fitter RAM summary)

| Memory (RTL instance) | Shape (depth × width) | M20K | Share | Bits used |
|---|---|---:|---:|---:|
| Matching grid, 8 banks (`u_gm g_bank[0..7]`) | 8 × (71,786 × 35) | **1,128** | **88.3 %** | 20,100,080 |
| Trig ROM, cos + sin (`u_trig`) | 2 × (16,384 × 31) | 50 | 3.9 % | 1,015,808 |
| Scan store (`u_scan u_store`) | 63,488 × 16 (31 slots × 2,048) | 62 | 4.9 % | 1,015,808 |
| Position table (`u_sr u_table`) | 8,192 × 26 | 12 | 0.9 % | 212,992 |
| Row tags, 2 copies (`u_tag_a`, `u_tag_b`) | 2 × (2,048 × 32) | 8 | 0.6 % | 131,072 |
| New-scan points (`u_og u_local`) | 2,048 × 69 | 7 | 0.5 % | 141,312 |
| Offset table (`u_og u_table`) | 2,048 × 48 | 5 | 0.4 % | 98,304 |
| Side-filter buffer (`u_sf u_buf`) | 2,048 × 23 | 3 | 0.2 % | 47,104 |
| Kernel RAM (`u_gw u_kram`) | 4,096 × 8 | 2 | 0.2 % | 32,768 |
| **Total** | | **1,277** | | **22,795,248** |

164 MLABs (small FIFOs, the 41 kernel columns) are not part of these counts.

**The grid is 88 % of the block RAM. Everything else together is 149 blocks.**

### Step 2: why the grid is that large

The normal match searches a window of only 0.5 m. But the grid must also hold every
**reference-scan point** that a beam of the new scan can land on, and those points lie
up to D = 8 m away in every direction. The C model (and SLAM Toolbox) size the
correlation grid as window + 2 × range gate + 2 × kernel border:

| Step | Formula | Value |
|---|---|---|
| Window positions | n_S = round(S/r) + 1 = round(0.5/0.01) + 1 | 51 |
| Range margin, each side | m = ⌈D/r⌉ = ⌈8/0.01⌉ | 800 |
| Kernel border, each side | h + 1 = round(2 × 0.10/0.01) + 1 | 21 |
| Grid width | W = n_S + 2m + 2(h + 1) = 51 + 1,600 + 42 | **1,693** |
| Row stride | P = 8⌈W/8⌉ | 1,696 |
| Cells | W × P = 1,693 × 1,696 | 2,871,328 |
| Bits | cells × b = 2,871,328 × 7 | 20.1 Mbit |
| Cells per 40-bit M20K word | c_w = ⌊40/b⌋ = ⌊40/7⌋ | 5 (35 of 40 bits used) |
| Words | ⌈cells / c_w⌉ | 574,266 |
| Words per bank | 574,266 / 8 = 71,783.25, rounded up in the RTL | 71,786 (report) |
| Blocks per bank | ⌈71,786 / 512⌉ | 141 |
| **Grid M20K** | **M_grid = B · ⌈⌈W·P/c_w⌉ / (512·B)⌉ = 8 × 141** | **1,128** |

So the grid grows with the **square of D/r**: M_grid ≈ (2D/r)² · b / (40 · 512 · packing).
95 % of the grid width is the range margin 2m = 1,600; the 0.5 m window is only 51 cells of it.

### Step 3: why "bits" says 69 % but "blocks" says 79 %

| Quantity | Formula | Value |
|---|---|---|
| Capacity of the blocks used | 1,277 × 20,480 | 26,152,960 bits |
| Bits actually stored | from the report | 22,795,248 bits |
| Packing efficiency | 22,795,248 / 26,152,960 | 87 % |

The loss comes from widths that do not fill 40 bits: grid words use 35 of 40 bits (5 × 7);
the trig ROM is 31 bits wide; the scan store is 16 bits in a 20-bit mode; and every memory
rounds its depth up to whole blocks. The device limit is the block count, so **79 % is the
number that matters**. The CSM budget in the envelope is 1,369 blocks: 92 blocks are left.

### Step 4: ways to reduce it, with numbers and trade-offs

Grid figures are computed with the formula of step 2 (it reproduces the envelope table exactly).
The total assumes the other 149 blocks stay as they are.

| # | Change | Grid M20K | Total M20K | Saving | Effect on speed | Trade-off |
|---|---|---:|---:|---:|---|---|
| 0 | Run 29 (D 8 m, r 1 cm, 7-bit cells) | 1,128 | 1,277 | — | — | — |
| A | Range gate D = 6 m | 656 | 805 | −37 % | none | Points beyond 6 m are dropped. IP_MODEL.md §6.2: the 8 m gate was already 3 mm RMS worse than the golden model in a 16 m × 10 m room, while 12 m lost nothing. In larger spaces, accuracy drops. |
| A2 | Range gate D = 5 m | 472 | 621 | −51 % | none | Same, stronger. Only for small indoor areas. |
| B | Cell r = 1.25 cm (D 8 m) | 720 | 869 | −32 % | 16 % less time per match (n_xy 26 → 21) | Pose resolution per step 2.5 cm instead of 2 cm; kernel 33 × 33. Needs an accuracy check against the golden model (ip_eval). |
| B2 | Cell r = 1.5 cm | 504 | 653 | −49 % | 27 % less time | Coarser again; window 0.48 m keeps an even coarse step. |
| B3 | Cell r = 2 cm | 288 | 437 | −66 % | 56 % less time | 4 cm coarse step; accuracy must be re-proven. |
| C | 6-bit cells (0 to 63) | 936 | 1,085 | −15 % | none | 6 cells per 36-bit word. Kernel values are quantized to 63 levels; C-model reference and golden vectors change. |
| C2 | **4-bit cells** (0 to 15) | **568** | **717** | **−44 %** | none | 10 cells per 40-bit word, full width. IP_MODEL.md §6.2: in closed-loop drives 4-bit cells gave **17.7 mm RMS against 25.8 mm** for 8-bit (better in 10 of 11 drives), but covariances change by 30–50 % and the reason is not understood. Needs real-data validation, a new C-model configuration (`cell_bits = 4`), new golden vectors and an RTL change to the word packing. |
| D | 4-bit cells and r = 1.5 cm | 256 | 405 | −68 % | 27 % less time | Both trade-offs above. |
| E | One trig ROM read twice per clock | 1,128 | 1,252 | −25 blocks | none | Dual-read M20K limits Fmax to about 280 MHz. Fine at the recommended 225 MHz clock, not at 300 MHz. |
| F | Scan slots 31 → 21 (1 new + 20 references) | 1,128 | 1,257 | −20 blocks | none | Fewer scans kept on chip; the host re-sends scans for long loop chains. |
| G | N_max 2,048 → 1,600 beams | 1,128 | ~1,264 | −13 blocks | none | Drops the envelope's 2,048-bin mode; every listed sensor still fits (S2 after ÷2 is 1,600). |
| H | Grid in external DDR4 | 0 | 149 | −88 % | **5.6× slower search** | Each wide read becomes a 64-byte burst: 64 B × 225 MHz = 14.4 GB/s needed, against 8.53 GB/s × ~30 % efficiency for random reads. The 2,048-beam normal match grows from 16 ms to about 66 ms and misses the 20 ms target. Needs a tile cache to work. |
| I | Sparse or tiled grid (store only tiles that hold points) | data-dependent | — | large | none if tiles fit | Major redesign; capacity depends on the scene, so worst-case scenes still need the full grid or a fallback. |

**Recommendation.**
- **No reduction is needed for the CSM alone.** 1,277 blocks fit the 1,369 budget.
- **To make room for other logic on the device:** E + F together give back 45 blocks with no accuracy risk (run at 225 MHz).
- **Biggest reduction worth evaluating:** 4-bit cells (C2). It halves the grid and, on the simulated drives, was not less accurate. Its 568-block grid would even allow a **second scorer engine** (2 × 568 = 1,136 grid blocks), which doubles search throughput. It must be validated on recorded data first.
- **Changing D or r** is a profile decision: it trades range or resolution for memory. The envelope's profiles already use that trade to extend range (10–25 m) inside the same ~1,100 blocks.

---

## 2. Beams: memory, throughput and the minimum clock

### Step 1: memory against beams

Only the per-beam memories depend on N_max; **the grid does not depend on the beams at all**.

| Memory | Formula | At N_max = 2,048 (run 29) | At 1,440 | At 1,024 | At 360 |
|---|---|---:|---:|---:|---:|
| Scan store | 31 slots × N_max × 16 bits | 62 | 44 | 31 | 11 |
| New-scan points, offset table, side-filter buffer | N_max × (69 + 48 + 23) bits | 15 | 15 | 9 | 5 |
| Grid, trig ROM, tags, position table, kernel | independent of N | 1,200 | 1,200 | 1,200 | 1,200 |
| **Total** | | **1,277** (measured) | 1,259 | 1,240 | 1,216 |

Blocks come in depths of 512, 1,024 or 2,048 words, so the per-beam memories only shrink at those steps
(1,440 beams still uses 2,048-deep blocks). Going from 2,048 to 360 beams saves only 61 blocks (5 %). **Beams are a compute question, not a memory question.**

### Step 2: clocks per match as a function of N

Every term of the matcher's cost is proportional to N (the RTL issues every beam in every sweep):

```
C_n(N) = N · [ R·ρ·(a + β·K)                 grid build       10 × 1 × (20 + 0.975 × 41) =   599.75
             + n_θ · n_xy · ⌈n_xy/L⌉          coarse sweeps    21 × 26 × ⌈26/16⌉          = 1,092
             + n_θ                            offset tables                                  21
             + 3·n_f·⌈3/L⌉ + n_f              fine pass        33 + 11                    =    44
             + 2·n_f                          angular moments                                22
             + 1 ]                            local points                                    1
         + 200 + n_xy²                         fixed                                        876

C_n(N) = 1,779.75 · N + 876          (16 lanes, 8 m / 1 cm, 10 references, ρ = 1)

C_l(N) = N · [ R_l·ρ·(a + 3β) + 21 · 81 · ⌈81/16⌉ + 21 + 1 ] + 200 + 81²
       = N · [ 458.5 + 10,206 + 22 ] + 6,761
       = 10,686.5 · N + 6,761        (loop: 8 m window, 5 cm cells, 20 references)
```

Check against the model: N = 2,048 gives C_n = 3,645,804 and C_l = 21,892,713 (identical), and
the same formula at the measured drive (N = 1,440, ρ = 0.85, ~10 references) gives 2.43 M clocks
against 2,455,111 measured in RTL simulation (−0.9 %).

**Throughput** T = f / C. Doubling the beams halves the throughput (elasticity −1.0).

### Step 3: the SLAM requirement, and the minimum clock

The minimum clock is the clock that finishes the work inside the time target:

```
f_min = C / t_target
```

Three requirement levels, from loosest to strictest:

| Level | Source | Time target | Formula |
|---|---|---|---|
| Keyframe SLAM | SLAM Toolbox defaults: a new keyframe at most every 0.5 s (0.5 m travel, 0.5 s time gate) | normal match + 1 in 20 loop attempts within 0.5 s | f = (C_n + 0.05·(C_l + C_n)) / 0.5 s |
| **CSM envelope** (the specification) | CSM_Agilex5E_Operating_Envelope.md | normal ≤ 20 ms, loop ≤ 150 ms (without retries) | f = max(C_n / 20 ms, C_l / 150 ms) |
| Scan-rate tracking | matching every scan at the sensor rate | normal + loop share within one scan period | f = (C_n + 0.05·(C_l + C_n)) · f_scan |

For the envelope level, the normal match is always the binding one:
f_min = max(89.0 kHz · N + 44 kHz, 71.2 kHz · N + 45 kHz) ≈ **89 kHz × N**.

| Beams N | Example sensor | C_n | C_l | Keyframe SLAM | **Envelope** | Envelope + 20 % margin | Envelope, 8 lanes | Tracking at 10 Hz |
|---:|---|---:|---:|---:|---:|---:|---:|---:|
| 360 | 1° LiDAR | 0.64 M | 3.85 M | 1.7 MHz | **32 MHz** | 39 MHz | 52 MHz | 9 MHz |
| 720 | 0.5° LiDAR | 1.28 M | 7.70 M | 3.5 MHz | **64 MHz** | 77 MHz | 103 MHz | 17 MHz |
| 800 | RPLIDAR A2M8 | 1.42 M | 8.56 M | 3.8 MHz | **71 MHz** | 85 MHz | 115 MHz | 19 MHz |
| 1,081 | Hokuyo UST (40 Hz) | 1.92 M | 11.56 M | 5.2 MHz | **96 MHz** | 115 MHz | 155 MHz | 104 MHz at 40 Hz |
| 1,440 | reference drive | 2.56 M | 15.40 M | 6.9 MHz | **128 MHz** | 154 MHz | 207 MHz | 35 MHz |
| 1,600 | RPLIDAR A2M7, S2 (÷2) | 2.85 M | 17.11 M | 7.7 MHz | **142 MHz** | 171 MHz | 230 MHz | 39 MHz |
| 2,048 | envelope maximum | 3.65 M | 21.89 M | 9.9 MHz | **182 MHz** | **219 MHz** | 294 MHz | 49 MHz |

### Step 4: the answer for beams

- **Minimum clock for the specification:** **182 MHz** at the worst case (2,048 beams, 16 lanes). Add 20 % margin and it becomes **219 MHz**, so a **225 MHz** target covers every sensor and profile. 300 MHz is headroom, not a requirement.
- **Real SLAM operation (keyframes) needs far less:** under 10 MHz even at 2,048 beams. The 20 ms target, not the keyframe rate, decides the clock.
- **With 8 lanes,** 2,048 beams need 294 MHz: only a 2 % margin at 300 MHz. 8 lanes are enough only up to about 1,600 beams (230 MHz).
- **At 225 MHz and 2,048 beams:** 61.7 normal matches/s (16.2 ms each) and 10.3 loop matches/s (97 ms each).

---

## 3. Window size: memory, throughput and the minimum clock

The window S is the total xy width searched around the pose guess (±S/2).

### Step 1: memory against window

The window adds round(S/r) cells to a grid width that is dominated by the range margin:

```
W(S) = round(S/r) + 1 + 2⌈D/r⌉ + 2(h + 1)          M_grid = 8 · ⌈⌈W·P/5⌉ / 4,096⌉
```

| Window S | n_S | W | Grid M20K | Total (model) |
|---:|---:|---:|---:|---:|
| 0.2 m | 21 | 1,663 | 1,088 | 1,257 |
| 0.3 m | 31 | 1,673 | 1,104 | 1,273 |
| 0.4 m | 41 | 1,683 | 1,112 | 1,281 |
| **0.5 m (run 29)** | 51 | **1,693** | **1,128** | 1,297 |
| 0.62 m | 63 | 1,705 | 1,144 | 1,313 |
| 0.8 m | 81 | 1,723 | 1,168 | 1,337 |
| 1.0 m | 101 | 1,743 | 1,192 | 1,361 |

**The window has little effect on memory:** 0.2 m to 1.0 m changes the grid by only 104 blocks (9 %).
Important limit: the current RTL is built for **W ≤ 1,693**, so at 8 m / 1 cm **any window above 0.5 m needs a
larger MAX_GRID_SIDE generic** (and the extra blocks above). The position table also limits n_xy ≤ 81, so
S ≤ 2r × 80 = 1.6 m at 1 cm.

### Step 2: clocks against window

The window sets the positions per axis, and positions are scored in groups of L lanes:

```
n_S  = round(S/r) + 1
n_xy = round((n_S − 1)/2) + 1                       (positions are 2 cells apart)
C_n(S) = N · [ 687.75 + n_θ · n_xy · ⌈n_xy/L⌉ ] + 200 + n_xy²
         ↑ build, fine, angular, tables (fixed)    ↑ coarse sweeps (grow with S)
```

The term n_xy · ⌈n_xy/L⌉ grows in **steps**: lanes are wasted when n_xy is just above a multiple of L.

| Window S | n_xy | Groups per row ⌈n_xy/16⌉ | Lane use | Poses | C_n at 2,048 beams | Time at 225 MHz | **f_min (20 ms)** | f_min, 1,440 beams | f_min, 8 lanes, 2,048 |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 0.2 m | 11 | 1 | 69 % | 2,640 | 1.88 M | 8.4 ms | **94 MHz** | 66 MHz | 118 MHz |
| **0.3 m** | **16** | **1** | **100 %** | 5,475 | 2.10 M | 9.3 ms | **105 MHz** | 74 MHz | 139 MHz |
| 0.32 m | 17 | 2 | 53 % | 6,168 | 2.87 M | 12.8 ms | **144 MHz** | 101 MHz | 180 MHz |
| 0.4 m | 21 | 2 | 66 % | 9,360 | 3.22 M | 14.3 ms | **161 MHz** | 113 MHz | 206 MHz |
| **0.5 m (run 29)** | 26 | 2 | 81 % | 14,295 | 3.65 M | 16.2 ms | **182 MHz** | 128 MHz | 294 MHz |
| **0.62 m** | **32** | **2** | **100 %** | 21,603 | 4.16 M | 18.5 ms | **208 MHz** | 146 MHz | 346 MHz |
| 0.64 m | 33 | 3 | 69 % | 22,968 | 5.67 M | 25.2 ms | **283 MHz** | 199 MHz | 425 MHz |
| 0.8 m | 41 | 3 | 85 % | 35,400 | 6.70 M | 29.8 ms | **335 MHz** | 236 MHz | 600 MHz |
| 1.0 m | 51 | 4 | 80 % | 54,720 | 10.18 M | 45.3 ms | **509 MHz** | 358 MHz | 838 MHz |

(16 lanes, 8 m / 1 cm, 10 references, ρ = 1. The loop match does not depend on S, because the loop window is separate: 8 m at 5 cm.)

### Step 3: what the window must cover (the SLAM requirement)

The window must contain the error of the **pose guess**, not the distance travelled: the pose guess already
applies the odometry. The rule of thumb (and SLAM Toolbox's design) is:

```
S/2 ≥ 3σ,     σ = e · d          e = odometry error per metre travelled, d = distance between matches
```

| Odometry quality e | d = 0.9 m (keyframe spacing below 1 m/s) | 3σ | Smallest window S |
|---|---|---:|---:|
| 1 % (good wheel odometry) | 0.9 m | 2.7 cm | 0.06 m |
| 2 % | 0.9 m | 5.4 cm | 0.11 m |
| 5 % (wheel slip, rough floors) | 0.9 m | 13.5 cm | 0.27 m |
| 10 % (bumps, carpet edges) | 0.9 m | 27 cm | 0.54 m |

SLAM Toolbox's default 0.5 m (±25 cm) covers about 9 % odometry error between keyframes. The robot's real
odometry error has not been measured yet; measure it before choosing a smaller window.

### Step 4: the answer for window size

- **Choose n_xy as a multiple of the lane count:** S = 2r · (k·L − 1). At 1 cm and 16 lanes that is **0.30 m, 0.62 m, 0.94 m**. Windows just above these values (0.32 m, 0.64 m) leave 31–47 % of the lanes idle and cost about 37 % more clocks for 3–7 % more range.
- **0.30 m (±15 cm):** 1.74× faster than 0.5 m. 105 MHz meets 20 ms at 2,048 beams, and 8 lanes become enough at 139 MHz. Covers about 5 % odometry error. Choose it if the measured odometry is good.
- **0.5 m (±25 cm, run 29):** the SLAM Toolbox default, covers about 9 % odometry error, 182 MHz at 2,048 beams. Keep it as the default.
- **0.62 m (±31 cm):** 24 % more range for 14 % more clocks (100 % lane use), 208 MHz at 2,048 beams, but it needs the grid generic raised above 1,693 (+16 blocks).
- **Above 0.62 m:** the clock target cannot be met at 2,048 beams with 16 lanes (283 MHz and up, 509 MHz at 1 m). It would need 32 lanes, fewer beams, or a coarser cell.
- **Memory hardly changes** across these windows (1,088 to 1,192 grid blocks). The window is a throughput decision.

---

## 4. The skill documents

Two agent skills are in `C:\work\robotics\csm\skills\`. Give one to an AI coding agent (Claude Code or similar) with the
task; it loads the skill and follows it. Each is a folder, and also a single `.skill` file (a zip) for sharing.

### 4.1 `csm-ip-rtl`: build the CSM RTL with the same or better performance

`skills/csm-ip-rtl/` and `skills/csm-ip-rtl.skill` (29 KB).

| Feature | What it gives the agent |
|---|---|
| Baseline to beat | Bit-exact on about 590 tests; 299.0 MHz post-fit; about 23 k ALM, 1,277 RAM blocks, 67 DSP; 8.21 ms normal / 50.5 ms loop; 2.5× / 3.1× faster than the C model |
| Specification order | C IP model (bit-exact, never modified) > envelope > IP_RTL / IP_MODEL > the two SVG diagrams > driver; disagreements go to caveats.md as [architect] |
| Phased workflow 0–5 with gates | environment → reference model and vectors before any RTL → RTL written timing-ready → verification with an independent review → Quartus with two seeds and frozen backups → performance study |
| 11 design rules for 300 MHz from day one | everything the first implementation learned in 29 Quartus runs: DSP stages, ROM copies, forced RAM style, retiming settings, no arithmetic in control loops, registered handshakes, the controller's state away from wide logic and readback |
| Traps | about 35, each with symptom, cause and fix (FNV seed, RAM inference, START races, readback race, Quartus seed bug, out-of-memory builds) |
| Required documents | `progress.md`, `caveats.md`, `run.md`, `guide.md`, `performance.md`, with templates |
| References | `architecture.md` (interfaces, register map, validator, modules, latencies, memory budget), `verification.md`, `timing-closure.md`, `traps.md`, `performance.md`, `docs-templates.md` |

### 4.2 `csm-cmodel`: reproduce the C reference model bit for bit

`skills/csm-cmodel/` and `skills/csm-cmodel.skill` (680 KB, mostly golden vectors).

| Feature | What it gives the agent |
|---|---|
| Complete specification | every module of the integer model (rounding helpers, trig table, grid builder, side filter, scorer, penalty, reducer, moments, keyframe test, pose guess), trace format and hashes, with the exact code |
| Driver and configuration | how SLAM Toolbox parameters become every register value; generics for the reference, the proposed formats and the RTL; wire format; register map; host-side covariance; the six range profiles (8–25 m) |
| Golden values | trig-table checksum, every register value for every profile, match results and counters, corner cases, the expected `ip_equiv` / `ip_eval` output |
| **Automatic acceptance test** | `scripts/check_all.sh <model_dir>`: in about 2 s it replays 11 golden vector files (88 matches, 7,200 keyframe decisions, 600 pose guesses) and checks 13,337 values bit for bit. It needs neither the SLAM model nor the simulator. |
| Proven tests | each deliberately broken rounding or comparison rule was caught by at least one file; directed corner cases were added for the rules the drive data never hits |
| Proven sufficient | an agent that never saw the reference code rebuilt the model (about 1,000 lines) from the skill alone, and it passed every file on the first run |
| Traps | about 45 ways a copy drifts silently (rounding, int32 wraps, side-filter rules, lane row crossing, driver floating point, stale names in IP_MODEL.md) |
| Required documents | `progress.md`, `caveats.md`, `run.md` |

### 4.3 Related interactive pages

- **CSM FPGA sizing** (change any specification, see the FPGA requirements; formulas F1–F49 with live values): https://claude.ai/artifact/EMMfEVoM8h1Hf2NkxR33kK (local copy: `fpga_explorer/index.html`)
- **CSM sizing: best and worst cases** (all sensors × profiles, design space, recommendation): https://claude.ai/artifact/Qqp1DGxxtssLbYmTczLina (local copy: `fpga_explorer/report.html`)

---

## 5. Where the numbers come from

| Number | Source | Confidence |
|---|---|---|
| RAM blocks, bits, per-memory shapes | run-29 Quartus fitter report (`csm_rtl/build/quartus/csm_top.fit.rpt`, Fitter RAM Summary) | measured |
| Grid sizes for other D, r, b, S | step-2 formula; reproduces the envelope's grid table for all six profiles and the RTL's 1,128 exactly | exact |
| Clocks per match | `fpga_explorer/model.js`, the RTL's per-phase costs; within 1 % of the measured 2,455,111 and 15,110,510 clocks | calibrated |
| Non-grid block totals for other N_max | width/depth estimate; 20 blocks above the measured 149 at run 29 | estimate |
| Accuracy of 4-bit cells, range gates | IP_MODEL.md §6.2, simulated 16 m × 10 m room, 3–5 drives each | simulation only |
| DDR slowdown | 64-byte burst per wide read, 8.53 GB/s DDR4 x32 (envelope), 30 % efficiency assumed for random reads | assumption |
| Odometry error levels | illustrative; the robot's odometry has not been measured | to be measured |

Worst-case assumptions throughout: every beam returns (ρ = 1), 10 references per normal match, 20 per loop match,
no angle-range retries (the envelope excludes them from the 20 / 150 ms targets).
