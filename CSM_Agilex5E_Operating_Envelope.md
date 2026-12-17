# 2D CSM IP — Operating envelope and hardware specification
Revision 0.2 | Target: Agilex 5E 065B Premium Development Kit (assumed), 300 MHz | Proposed architecture, not synthesized

## Scope
CSM only: scan filtering/storage, reference point generation, same-side filtering, correlation grid construction, coarse/fine/expanded candidate scoring, penalties, reduction and covariance moments. Host supplies initial sensor pose and reference slots; host owns keyframes, odometry, graph optimization and global mapping. CModel reference: `ip/s2dip.h`, `ip/s2dip_search.c`, `ip/s2dip_build.c`, `ip/s2dip_top.c`, `tb/ip_drv.c`, `docs/IP_RTL.md`.

## Sensor evidence
| Sensor | Range | FOV | Scan frequency | Nominal samples/scan |
|---|---|---:|---:|---:|
| RPLIDAR A1 | 0.15–12 m | 360° | 5.5 Hz | ~1455 (8000/5.5) |
| RPLIDAR A2M8 | 0.2–12 m | 360° | 10 Hz | 800 |
| RPLIDAR A2M7 | 0.2–16 m | 360° | 10 Hz | 1600 |
| Hokuyo UST-10/20LX | up to 10/20 m | 270° | 40 Hz | 1081 (0.25° incl. endpoints) |
| SICK TiM571 | up to 25 m | 270° | 15 Hz | ~811–819 (0.33° nominal) |
| RPLIDAR S2 | 0.05–30 m (90% reflectivity) | 360° | 10 Hz | 3200 |

2048 input bins cover representative nominal modes, not all native modes. The host shall resample nonuniform data into an evenly spaced angular array, and downsample modes exceeding 2048. Invalid bins remain in place (0xFFFF); no compaction without preserving angle indices. Reflectivity and sensor accuracy limit useful range independently of hardware.

## Proposed design requirements
| Parameter | Minimum | Nominal | Maximum |
|---|---:|---:|---:|
| Configured beams | 1 (legal), 180 (qualification floor) | 720–1600 | 2048 |
| Qualified FOV | 180° | 270° / 360° | 360° |
| Angular increment | 0.17578125° for 2048 full-circle bins | 0.25–0.5° | 1° qualified |
| Minimum range gate | 0.05 m | 0.1 m | sensor-dependent, less than max gate |
| Maximum range gate | 1 m | 8–20 m by profile | 25 m |
| Cell size | 1 cm | profile-dependent | 5 cm |
| Reference scans | 1 | 10 sequential | 20 loop |
| Scan slots | — | 31 | 31 |
| Grid width | profile-dependent | — | 1693 cells, stride 1696 |
| Cell precision | — | 7 bits, 0–100 | 7 bits |
| XY positions per axis | 1 | 26 sequential / 81 loop | 81 |
| XY step | 1 cell | coarse 2, fine 1 | 2 cells |
| Coarse orientations/pass | 1 | 21 | 81 (default expansion maximum) |
| Fine orientations | 1 | 11 | 11 baseline |
| Expansion retries | 0 | 3 | 3 qualified (model generic 4) |
| Kernel size | 1×1 | profile-dependent | 41×41 |
| Scoring lanes | — | 16 | 16 baseline |
| Clock | — | 300 MHz | 300 MHz target |

Minimum valid points for reliable localization is not defined by hardware; host quality policy requires validation. The angular increment lower limit quoted is for full-circle scans, not a universal partial-FOV minimum. All legal profile combinations must satisfy beam, grid and candidate limits; the full Cartesian product of settings is not guaranteed. Baseline performance applies to at most 26×26×21 sequential and 81×81×21 loop candidates. One active match; host schedules commands. Default 0.5 m sequential / 8 m loop total window, ±20° coarse yaw, 2° coarse yaw increment, ±1° fine yaw, 0.2° fine increment. Limits on angular counts prevent unbounded execution.

## Dense grid sizing and qualified candidate profiles
W = round(S/r)+1+2ceil(D/r)+2(h+1); stride=8ceil(W/8); h=round(2sigma/r); storage = 7 W stride bits. Here S is total search width, D range gate, r cell size. Eight banks, five cells/40-bit word, 512 words/M20K; block count = 8ceil(ceil(W*stride/5)/(8*512)).

| Mode | Range D | Cell r | Window S | Kernel | W | Mibit | M20K |
|---|---:|---:|---:|---:|---:|---:|---:|
| Sequential | 8 m | 1 cm | 0.50 m | 41 | 1693 | 19.17 | 1128 |
| Sequential | 10 m | 1.25 cm | 0.50 m | 33 | 1675 | 18.79 | 1104 |
| Sequential | 12 m | 1.5 cm | 0.48 m | 27 | 1661 | 18.45 | 1080 |
| Sequential | 16 m | 2 cm | 0.48 m | 21 | 1647 | 18.12 | 1064 |
| Sequential | 20 m | 2.5 cm | 0.50 m | 17 | 1639 | 17.94 | 1056 |
| Sequential | 25 m | 3.125 cm | 0.50 m | 13 | 1631 | 17.77 | 1040 |
| Loop | 25 m | 5 cm | 8 m | 3 | 1165 | 9.08 | 536 |

These profiles are proposed, not localization-qualified. Choose 0.48 m for 1.5/2 cm to preserve even coarse step coverage. The 25 m profile uses a nonstandard resolution to preserve range; alternative 5 cm fits. At 1 cm and 25 m, 173.26 Mibit / 10144 M20K are needed, incompatible with dense on-chip storage. Full 25 m/1 cm is an extension requiring a different memory architecture. A single 1693×1696 allocation is reused across modes; the smaller per-profile block counts are not independent physical allocations.

## PPA and memory contract
065B: 222400 ALMs, 1611 M20K (31.46 Mibit), 11120 MLAB (6.79 Mibit), 846 DSP blocks / 1692 18×19 multipliers. CSM budget: ≤111200 ALM, ≤1369 M20K, ≤169 DSP blocks, 300 MHz post-fit; power TBD. Dense grid = 1128 M20K estimated, leaving 241 within CSM budget for non-grid memory. No claim of fit until synthesis. FPGA-side DDR4 x32 data at 2133 MT/s and LPDDR4 x32 at 2667 MT/s are available on assumed premium kit, theoretical 8.53/10.67 GB/s respectively; random accesses will deliver less. Do not directly substitute DDR for banked grid without cache/tiling and latency proof.

Grid interface: 22-bit unsigned flattened address, signed extended sum for out-of-range checks; read span at most 31 cells, 217 useful bits, eight bank words 320 bits, 12 GB/s physical peak. Packed word floor(A/5), bank word mod 8, bank index floor(word/8), cell A mod 5. RMW kernel row at most 41 cells, up to nine packed words, split transactions as required; handle overlaps, first-write row clears and epoch wrap. Maintain zero semantics. CModel flattened accesses can cross rows: freeze exact boundary semantics with architect before RTL; do not silently change results.

Scan storage 31×2048×16 + 31×96 = 1,018,784 bits. Slot ID 5 bits; beam index 11 bits and beam count 12 bits. Position table 81×81×26 = 170586 bits. Kernel RAM 2×41×41×7 = 23534 bits. Quarter-wave ROM 16385×31 = 507935 bits (unsigned magnitude, reconstruct sign). Local/point FIFO widths and worst-case covariance widths require analysis. Offset table one entry per beam: 22-bit signed flattened offset + valid is sufficient for listed profiles subject to exact rounding/bounds proof; 24-bit signed is a conservative proposed implementation. Range uint16 mm, invalid 0xFFFF; pose 2×int32 at 0.1 mm and uint32 binary angle; local coordinates Q16 cells; trig Q30, penalty Q15; raw accumulator 18 bits (204800 max), score 26 bits Q8 (52428800 max). Use full CModel intermediate precision until width proofs. Side filter pending FIFO must handle up to 2048 points or implement a provably lossless equivalent.

## Latency
At 300 MHz, C = N_beams N_theta N_y ceil(N_x/L) for all-valid beams, II=1, excluding pipeline stalls and other work. At 2048 beams and 16 lanes: sequential 7.455 ms, loop 69.673 ms. At 8 lanes: 14.909 ms / 127.734 ms. Baseline complete match targets 20 ms / 150 ms, including grid build, fine search if enabled and moment computation; excludes expansion and host transfer. 21+41+61+81=204 cumulative coarse orientations for three default retries: at 2048 beams and 16 lanes, scorer-only 72.42 / 676.82 ms. Host must schedule loop work accordingly or explicitly disable/cap retries; separate expanded latency target needed. 16 lanes is the proposed reference design, not validated timing.

## Logical hardware diagram (Mermaid source)
```mermaid
flowchart LR
  H[Host] -->|config / command| R[Register bank]
  R --> CT[Match controller]
  H -->|16-bit range / 96-bit pose / slot| F[Scan filter]
  F --> SS[Scan store: 31 x 2048 x 16]
  SS --> PG[Point generator]
  PG --> SF[Side filter]
  SF --> GW[Grid writer]
  GW <-->|RMW| GM[Grid SRAM: 8 banks x 40 bits]
  SS --> OG[Offset generator]
  T[Trig ROM] --> PG
  T --> OG
  OG --> OT[Offset table: 2048 entries]
  CG[Candidate generator] --> AG[Scorer AGU]
  OT --> AG
  AG -->|22-bit address| GM
  GM -->|31-cell span| SC[16 lane scorer]
  SC --> PE[Penalty]
  PE --> AR[Argmax / ties]
  AR --> PT[Position score table]
  PT --> MO[Moments / result]
  AR --> MO
  SC -.->|angular rescore| MO
  MO --> H
  CT -.-> GW
  CT -.-> OG
  CT -.-> CG
```

```mermaid
flowchart TD
 GW[Grid writer: 41-cell row] --> A[Memory arbiter / address decode]
 S[Scorer AGU: 22-bit address] --> A
 A --> V[Row epoch / valid control]
 V --> B[8 interleaved banks: 141 M20K per bank]
 B -->|320-bit physical read| E[Alignment and stride selection]
 E -->|16 x 7 bits| AC[16 x 18-bit accumulators]
 E -->|old cells| M[Kernel max / merge]
 M -->|writeback| A
```
Rendered companion diagrams: `CSM_Hardware_Block_Diagram.svg` and `CSM_Grid_Memory_Datapath.svg` (orthogonal wiring, editable vector).

## Acceptance and open issues
Post-fit 300 MHz timing across required corners; measured PPA and complete baseline latency; bit-exact CModel comparisons at 2048 beams for new profiles; verify angular geometry, row/tag boundaries, RMW hazards, empty scans, reset, counters, overflow and all configured maxima. Validate accuracy using representative indoor and industrial recorded datasets against original 1 cm profiles. No new CModel simulations or Quartus fit performed in this study. CModel's original `ip_drv_init` sets generics from the sensor configuration; a fixed maximum and profile validator are required for RTL-oriented testing. Scan geometry and filter settings are shared by scans in a command; changing geometry/gates requires invalidating/reloading incompatible stored scans. Power, physical HSB/Avalon interfaces, exact covariance widths, expanded deadline and full-resolution long-range extension remain open.

## Sources
- Altera E-Series device table: https://docs.altera.com/r/docs/762191/current/agilex-5-fpgas-and-socs-device-overview/agilex-5-fpgas-and-socs-e-series
- Altera embedded memory configuration: https://docs.altera.com/r/docs/813901/25.1.1/embedded-memory-user-guide-agilextm-5-fpgas-and-socs/agilextm-5-embedded-memory-configurations
- Altera premium kit external memory: https://docs.altera.com/r/docs/814550/current/agilex-5-fpga-e-series-065b-premium-development-kit-user-guide/memory-interfaces
- SLAMTEC A1: https://www.slamtec.com/en/lidar/a1spec
- SLAMTEC A2: https://www.slamtec.com/en/lidar/a2spec
- SLAMTEC S2: https://www.slamtec.com/en/s2
- Hokuyo UST-10/20LX: https://www.hokuyo-aut.jp/search/single.php?serial=167
- Hokuyo sample count: https://www.hokuyo-aut.jp/products/data.php?id=32
- SICK TiM family: https://www.sick.com/it/en/products/lidar-and-radar-sensors/lidar-sensors/tim/c/g570093?tab=selection
- SLAM Toolbox configuration: https://github.com/SteveMacenski/slam_toolbox/blob/ros2/config/mapper_params_online_async.yaml
