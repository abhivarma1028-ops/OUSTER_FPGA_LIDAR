# KR260 PS power sweeps (build 11, LOW_POWER 7), 2026-12-13

Board power = INA260 on the SOM input (whole module: PS + PL + DDR). 15 s averages.
Load = 640 real OS-1-128 packets (10 frames), paced by the FPGA (`--period`). Every record compared
with the C model: **0 mismatches in every run**.

**Clock labels are the REAL clock.** On this Kria image (kernel 6.8.0-1015-xilinx) the ACPU divider is one step
too high after the first clock change: ask 666 -> real 444, ask 1333 -> real 666, ask 333 -> real 266.
Linux `scaling_cur_freq` shows the request; `cpuinfo_cur_freq` and `tools/board/cpumhz` (timed add chain,
reads 1 % low) show the real clock. Rows from before this was found are relabelled here.

## A. CPU clock and PS blocks (C model inline: the check runs on the ARM in the timed loop)
| Real CPU | Cores | Off | Max wall pkt/s | Real time pkt/s | Idle W | Real-time W | pkt/J | 640/s |
|---|---|---|---|---|---|---|---|---|
| 1333 | 4 | - | 1,671 | 640.6 | 3.48 | 4.069 | 157 | PASS |
| 444 | 4 | - | 666 | 639.1 | 3.32 | 3.762 | 170 | PASS (marginal: FAILS in grid 1, 579 pkt/s) |
| 333 | 4 | - | 506 | 504.3 | 3.29 | 3.674 | 137 | FAIL |
| 266 | 4 | - | 406 | 403.0 | 3.28 | 3.566 | 113 | FAIL |
| 444 | 1 | - | 528 | 420.4 | 3.27 | 3.378 | 124 | FAIL |
| 444 | 4 | DP | 665 | 638.6 | 3.32 | 3.763 | 170 | PASS |
| 444 | 4 | DP+GPU | 665 | 638.4 | 3.32 | 3.748 | 171 | PASS |
| 444 | 4 | DP+GPU+USB1 | 664 | 637.9 | 3.35 | 3.764 | 170 | PASS |
1333 -> 444 MHz: -307 mW (-7.5 %), pkt/J +8 %. DP/GPU/USB1 off: no measurable change (already idle).
USB0 cannot go off (root file system on the SD card behind it). GPU re-bind crashes the mali driver.

## B. Lidar core clock gate (PL, LOW_POWER bit 2), real 1333 MHz
| Core clock | Board W |
|---|---|
| on, idle | 3.454 |
| off (BUFGCE, STATUS bit 2 = 1) | 3.435 |
| saving | **19 mW** (Vivado estimate for the block: 4 mW) |

## C. Packet rate, real 444 MHz, 4 cores, C model precomputed
| Target pkt/s | Reached | Real-time W | pkt/J | Result |
|---|---|---|---|---|
| 640 | 638.2 | 3.803 | 168 | PASS |
| 1,280 | 1,278.3 | 3.815 | 335 | PASS |
| 2,560 | 1,401 | 3.788 | 370 | FAIL (max ~1,420 at 444 MHz) |
| 5,120 | 1,405 | 3.724 | 377 | FAIL |

## D. Linux governors (choose the clock themselves), 4 cores, C model inline
| Governor | Clock seen | Real time pkt/s | Real-time W | pkt/J | Result |
|---|---|---|---|---|---|
| ondemand | 666 | 640.0 | 3.874 | 165 | PASS |
| schedutil | 666 | 638.7 | 3.886 | 164 | PASS |
| conservative | 266-666 (varies) | 639.9 | 3.889 | 165 | PASS |
| powersave | 266 | 351.1 | 3.524 | 100 | FAIL |
With the divider bug a governor's "1333" is a real 666, so they never reach 1333 after the first change.

## E. Grid 1: real CPU clock x cores, C model inline (cells: real-time pkt/s, board W, pkt/J)
| Real CPU | 4 cores | 3 cores | 2 cores | 1 core |
|---|---|---|---|---|
| 1333 | PASS 640.6, 4.151, 154 | PASS 640.6, 4.168, 154 | PASS 637.8, 4.031, 158 | FAIL 562, 3.934 |
| 666 | PASS* 640.0, 3.950, 162 | **PASS 639.9, 3.900, 164** | FAIL 618, 3.816 | FAIL 383, 3.468 |
| 444 | FAIL 579, 3.782 | FAIL 576, 3.723 | FAIL 529, 3.643 | FAIL 321, 3.383 |
| 333 | FAIL 439, 3.67 | FAIL 437, 3.61 | FAIL 411/383, 3.50 | FAIL 224, 3.33 |
\* one repeated run failed to START (DMA buffer: pagemap PFN 0); all runs that started passed.
Cores save almost nothing (idle cores sleep in WFI). Core HOTPLUG at a lowered clock caused a soft lockup
(grid 2, `cpu3 online -> 0` at real 444 MHz, kernel log saved): no hotplug in later runs; use `maxcpus=` at boot.

## F. Clock only, 4 cores, C model precomputed (product-like: no model on the ARM; every record still checked)
| Real CPU | Max wall pkt/s | Real time pkt/s | Idle W | Real-time W | pkt/J | 640/s |
|---|---|---|---|---|---|---|
| 1333 (baseline) | 2,844 | 640.6 | 3.495 | 4.029 | 159 | PASS |
| 1333 | 2,844 | 640.6 | 3.540 | 4.122 | 155 | PASS |
| 666 | 1,882 | 640.5 | 3.441 | 3.827 | 167 | PASS |
| 444 | 1,407 | 640.6 | 3.381 | 3.692 | 174 | PASS |
| 333 | 1,102 | 640.6 | 3.341 | 3.623 | 177 | PASS |
| **266** | **909** | **640.0** | **3.298** | **3.518** | **182** | **PASS (best)** |

## Normal vs best (board power, 640 packets/s, 0 mismatches)
| | Normal: 1333 MHz, 4 cores | Best: 266 MHz, 4 cores | Saving |
|---|---|---|---|
| Real-time W | 4.029-4.122 (mean 4.076) | 3.518 | -558 mW (-13.7 %) |
| Idle W | 3.495-3.540 | 3.298 | -0.2 W |
| pkt/J | 155-159 | 182 | +16 % |
| Headroom | 2,844 pkt/s max | 909 pkt/s max | 1.4x the sensor rate |
With the C model inline on the ARM the best is 666 MHz x 3 cores: 3.900 W, -251 mW (-6 %).
