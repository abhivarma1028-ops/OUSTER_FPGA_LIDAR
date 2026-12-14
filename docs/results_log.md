# Results log: lidar point-cloud processor on the KR260

Append-only record of every build and every measured result. Do not edit or delete an old
entry. If a number turns out wrong, add a new entry that corrects it and says why.

Each Vivado build keeps its original reports in `vivado/results/buildNN_<clock>/`.
Compare a new build against the table in "Build summary" first.

## Build summary

| Build | Date | Clock | WNS setup | WHS hold | Failing endpoints | LUT | FF | BRAM | DSP | Worst path | Change from the previous build |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 01 | 2026-12-09 | 100 MHz (10.000 ns) | +4.700 ns | +0.010 ns | 0 / 30,220 | 6,243 (5.33 %) | 8,172 (3.49 %) | 5.5 (3.82 %) | 16 (1.28 %) | xyz_engine stage 5 (DSP multiply-add), 5.055 ns | First build |

Utilization is for the whole design: Zynq interfaces, AXI DMA, 2 SmartConnects, reset block and
the lidar block. The lidar block alone is not yet split out (needs `report_utilization -hierarchical`).

---

## Build 01: first implementation, 100 MHz (2026-12-09)

**Reports:** `vivado/results/build01_100MHz/`

### Setup

| Item | Value |
|---|---|
| Tool | Vivado 2025.2 (SW build 6299465), GUI, run by the user |
| Project | `FPGA_LIDAR/FPGA_LIDAR.xpr` |
| Part / board | xck26-sfvc784-2LV-c, Kria KR260 board files |
| Top | `lidar_ps_wrapper` (block design `lidar_ps`) |
| Block design | Zynq UltraScale+ MPSoC, `lidar_axi_wrap` (module reference), AXI DMA (no scatter-gather, MM2S 32 bit, S2MM 64 bit, 26-bit length), SmartConnect for registers (1 in, 2 out), SmartConnect for memory (2 in, 1 out) to S_AXI_HP0_FPD (64 bit), proc_sys_reset, Concat for 3 interrupts |
| Clock | One clock: PS `pl_clk0`, requested 100 MHz. PL1 off |
| Address map | lidar registers `0xA000_0000` (4K), DMA registers `0xA001_0000` (64K), DMA masters to HP0 DDR LOW |
| Synthesis | Out-of-context per IP (6 IP runs), then top-level synthesis |
| Strategies | Vivado defaults (synthesis and implementation). No user constraints file |
| Jobs | `-jobs 8` |
| RTL version | `rtl/` as of 2026-12-09 13:20 (includes `lidar_axi_wrap.v` with interface attributes) |

### Timing (routed)

| Check | Value |
|---|---|
| WNS (setup) | +4.700 ns |
| TNS | 0.000 ns |
| WHS (hold) | +0.010 ns |
| THS | 0.000 ns |
| WPWS (pulse width) | +3.500 ns |
| Endpoints | 30,220 setup and hold, 0 failing |
| Message | "All user specified timing constraints are met." |

**Five worst setup paths** (all in `u_core/u_xyz`, stage 5, `my5 = rp4 * dy4 + oy4`):

| Slack | From | To | Data path | Logic levels |
|---|---|---|---|---|
| 4.700 ns | `my51` DSP A/B data | `my5_reg[49]` | 5.055 ns (logic 70.6 %, route 29.4 %) | 13: DSP x6 stages, CARRY8 x5, LUT2 x1 |
| 4.712 ns | `my51` DSP | `my5_reg[50]` | 5.043 ns | 13 |
| 4.729 ns | `my51` DSP | `my5_reg[48]` | 5.026 ns | 13 |
| 4.731 ns | `my51` DSP | `my5_reg[47]` | 5.026 ns | 12 |
| 4.742 ns | `my51` DSP | `my5_reg[45]` | 5.015 ns | 12 |

Reading: the 24 x 27-bit products and the 52-bit add do not fit one DSP48E2. Vivado cascades two
DSPs and finishes the add in CARRY8 chains. The path is 70 % logic, so routing is not the problem.
This is the first target for a higher clock.

Lowest hold slacks: 0.010 ns, 0.012 ns, 0.012 ns (normal: the router fixes hold to just above 0).

### Utilization (placed, whole design)

| Resource | Used | Available | % |
|---|---|---|---|
| CLB LUTs | 6,243 | 117,120 | 5.33 |
| CLB registers | 8,172 | 234,240 | 3.49 |
| CARRY8 | 180 | 14,640 | 1.23 |
| Block RAM tiles | 5.5 | 144 | 3.82 |
| URAM | 0 | 64 | 0 |
| DSP | 16 | 1,248 | 1.28 |
| Bonded IOB | 0 | 189 | 0 |

### Checks

| Report | Result |
|---|---|
| Synthesis, top | 0 errors, 0 critical warnings, 0 warnings |
| Synthesis, lidar block | 0 errors, 0 critical warnings, 14 warnings (all Synth 8-3936: unused bits of DSP partial-product registers trimmed) |
| `enc_rom.mem` | "$readmem data file ... is read successfully" (xyz_engine.sv:71) |
| Methodology DRC | 0 checks |
| DRC (routed) | 28 warnings, 0 errors: DPOP-3 x9 and DPOP-4 x15 (DSP PREG/MREG output pipelining not used), REQP-1934 x1 and REQP-1935 x2 (block RAM read/write collision advisory; the beam table is written only at setup), RTSTAT-10 x1 (no routable loads) |
| Power (vectorless estimate, confidence Medium) | 2.765 W total: 2.464 W dynamic, 0.301 W static. Junction 31.4 C. Most of it is the PS |

### Run times and memory

| Step | Elapsed | Peak memory |
|---|---|---|
| IP synthesis (6 runs in parallel) | 13:57 to 14:07, about 10 min | |
| Top-level synthesis | 14:07 to about 14:13 | 3.2 GB |
| link_design | 0:45 | 3.8 GB |
| opt_design | 0:18 | 4.4 GB |
| place_design | 1:54 | 5.1 GB |
| route_design | 0:49 | 5.1 GB |

### Problems on the way (fixed before this build)

1. Connection Automation did not connect DMA `M_AXI_S2MM` and `m_axi_s2mm_aclk`. Found by
   `validate_bd_design` (clock pin) and by reading the `write_bd_tcl` output (S2MM port).
   Fixed: memory SmartConnect to 2 inputs, S2MM connected, S2MM address space mapped.
2. Interrupt Concat was not wired. Fixed: lidar irq, mm2s_introut, s2mm_introut to `pl_ps_irq0`.
3. KR260 board preset turned on PL1. Turned off.
4. `aclk` of the module reference got `ASSOCIATED_BUSIF = m_axis` only. Fixed with
   X_INTERFACE attributes in `rtl/lidar_axi_wrap.v`.
5. The first synthesis ran with `lidar_axi_wrap` as the project top. Stopped. Fixed: block
   design wrapper created and set as top.

### Not done in this build

- Bitstream not yet written at the time of this entry.
- No board run.
- No out-of-context timing run at 200 MHz (`vivado/ooc_timing.tcl`).
- Lidar block utilization not split out.

### Optimization ideas from this build (not yet tried)

- Stage 5: use the DSP internal registers (MREG, PREG), as DPOP-3/4 suggest, and split the
  multiply-add over two clocks. Expected to raise the maximum clock. Costs pipeline latency.
- Narrower operands: the precision study (`tools/precision_sweep.py`) shows Q2.20 coefficients
  give 0.20 mm worst error. That may fit one DSP per product.
- First measure where the limit is: OOC run at 200 MHz, then at 250 MHz.

---

## Simulation baseline (for reference, 2026-12-09)

| Check | Result |
|---|---|
| C model against the Ouster SDK, 1,379,722 points | Fields exact, XYZ worst 0.049 mm, RMS 0.019 mm |
| cocotb, core | 9 of 9 pass |
| cocotb, AXI top level | 6 of 6 pass |
| Waveform testbench | 11 scenarios, 362 records, 23 assertions, 0 failures |
| UVM | 74 of 74 runs, 7,907 packets, 3,719,540 records, 372 of 372 bins, 13 of 13 assertions |
| Board software (mock) | 64 packets, 262,144 records, 0 mismatches |

Any RTL change for optimization must pass all of these again before a new build is logged.

---

## Note 2026-12-09 15:20: build 01, optimization screenshots

- QoR Suggestions (`report_qor_suggestions`) at 100 MHz listed nothing. Expected: it only looks at
  failing or near-failing paths, and the worst slack is +4.700 ns.
- DRC DPOP #1 confirmed in the GUI: DSP `mx51` output is not pipelined (PREG=0). The same applies
  to `my51` and `mz51`. These are stage 5 of `xyz_engine.sv`, the worst path.
- Screenshots and reading: `docs/optimization/build01_100MHz/`.

---

## OOC 01: lidar block alone, 200 MHz, synthesis only, baseline RTL (2026-12-09 15:26)

**Reports:** `vivado/results/ooc01_200MHz_base_synth/`. Script `vivado/ooc_timing.tcl`, `CLK_NS 5.0`,
`RUN_PLACE 0`, top `lidar_axi_top`, `PIPE_DSP 0` (same XYZ pipeline as build 01). Run by the user.

| Check | Value |
|---|---|
| WNS (setup) | +0.940 ns at 5.000 ns |
| WHS (hold) | +0.055 ns |
| Failing endpoints | 0 / 10,241 |
| Worst paths | All 20 in xyz_engine stage 5: `mx5` x9, `my5` x9, `mz5` x2 |
| Worst data path | 4.021 ns: logic 3.662 ns (91 %), route 0.359 ns (9 %), 13 levels (2 cascaded DSPs + 5 CARRY8) |

**Reading.** This is a synthesis-only estimate: the route delay is a guess (0.36 ns). In build 01,
after real routing, the same path had 1.485 ns of route. With that route delay the path would be
about 3.57 + 1.49 = 5.06 ns, which does NOT fit 5.000 ns. Stage 5 is therefore the limit for 200 MHz.
This confirms the DRC DPOP-3/4 suggestion from build 01.

**Lidar block alone (synthesis, first per-module split):**

| Module | LUT | FF | LUTRAM | SRL | BRAM36 | DSP |
|---|---|---|---|---|---|---|
| lidar_axi_top (total) | 2,324 | 2,233 | 384 | 99 | 3 | 16 |
| u_core/u_parser | 513 | 642 | 0 | 0 | 0 | 0 |
| u_core/u_seq | 329 | 227 | 0 | 0 | 0 | 0 |
| u_core/u_wd | 20 | 66 | 0 | 0 | 0 | 0 |
| u_core/u_xyz | 934 | 697 | 384 | 99 | 3 | 16 |
| u_csr | 363 | 340 | 0 | 0 | 0 | 0 |
| u_in | 82 | 65 | 0 | 0 | 0 | 0 |
| u_pack | 65 | 2 | 0 | 0 | 0 | 0 |

So the lidar block is about 2,300 of the 6,243 LUTs in build 01; the rest is the DMA, the
SmartConnects and the PS interface logic.

## RTL change 01: DSP-friendly XYZ pipeline, PIPE_DSP = 1 (2026-12-09)

- `rtl/xyz_engine.sv`: new parameter `PIPE_DSP` (default 0 = build 01 RTL, unchanged).
  `PIPE_DSP = 1` adds stage 3b (second register on the four direction products) and splits
  stage 5 into 5a (multiply, `use_dsp = "yes"`) and 5b (product + offset). Latency 6 -> 8 clocks.
- Passed through `lidar_core`, `lidar_axi_top`, `lidar_axi_wrap` (all default 0).
- Verification with `PIPE_DSP = 1`: cocotb core 9 of 9 pass, cocotb AXI 6 of 6 pass, bit-exact
  with the C model. UVM and the waveform testbench not yet rerun with `PIPE_DSP = 1`.

## Correction 2026-12-09 15:45: build 01 DRC

The build 01 entry says REQP-1934/1935 are about the beam table ("the beam table is written only
at setup"). That is wrong. The DRC detail text names the AXI DMA IP's internal data FIFOs
(`axi_dma_0/U0/I_PRMRY_DATAMOVER/.../I_DATA_FIFO/.../mem_reg`). RTSTAT-10 is 15 unused reset nets
inside the SmartConnect IP. Only DPOP-3 (9) and DPOP-4 (15) are in our RTL (`u_core/u_xyz`).
Decision: fix DPOP in RTL; waive the 4 IP warnings with a written reason. See
`docs/optimization/drc_process.html`.

## Verification of RTL change 01 (PIPE_DSP = 1), 2026-12-09 16:00

| Check | Result |
|---|---|
| cocotb core | 9 of 9 pass |
| cocotb AXI | 6 of 6 pass |
| UVM, `make -C uvm regress PIPE_DSP=1` | 74 of 74 pass, 0 UVM errors, 0 SVA failures, 7,907 packets, 3,716,341 records, 372 of 372 bins, statements 99.66 % |

The record count is 3,199 lower than with PIPE_DSP = 0 (3,719,540). Explained: the whole
difference is one run, `reset_test` crc seed 2 (83,103 vs 86,302). In that test a reset cuts a
packet in the middle, and the records already accepted before the reset are dropped. With two
more pipeline stages the reset falls at a different point of the stream, so a different number
of records is lost. The other three reset_test runs and all 70 other runs have the same count.
This is the expected effect of the latency change, not an error: every record that leaves the
DUT matches the C model.

## Note 2026-12-09 20:55: build 01 bitstream

`write_bitstream` finished at 15:08 (seen in the impl_1 log). File `lidar_ps_wrapper.bit`, 7,797,828 bytes.
Archived copy: `vivado/results/build01_100MHz/bitstream/` (the project run folder can be reset by
the next build). Not yet packaged for the board, not yet loaded.

## RTL change 02: hand-placed DSP48E2 for stage 5, PIPE_DSP = 2 (2026-12-09 22:30)

- New `rtl/dsp_mac_27x24.sv`: p = a * b + c with two instantiated DSP48E2. b split into 17 unsigned
  low bits and 7 signed high bits; low DSP: a*b_lo + c (C port); high DSP: a*b_hi + PCIN>>17;
  p = {P_hi[34:0], P_lo[16:0]}. Low: AREG/BREG/CREG/MREG/PREG = 1; high: AREG/BREG = 2, MREG/PREG = 1.
  Fabric: c delayed 1 clock, P_lo[16:0] delayed 1 clock. Latency 4.
- `xyz_engine.sv`: `PIPE_DSP` is now an int: 0 build 01, 1 change 01, 2 this change. PIPE_DSP = 2:
  stage 3 as change 01, stage 5 = three dsp_mac_27x24 (x, y, z), rounding constant folded into C
  (stage 6 is a shift only), latency 10.
- Unit test `sim_dsp/` (QuestaSim, Xilinx DSP48E2 model + glbl, 200,000 random inputs with stalls):
  180,236 checks, 0 errors. Two problems found on the way:
  1. `+define+XIL_XECLIB` skips the model's initial block; its multiplier masks stay X. Fixed by
     compiling the model normally with `glbl.v` as a second top.
  2. Real range limit: the low DSP's 48-bit P holds a*b_lo + c, so |c| near 2^47 wraps. The XYZ
     engine uses |c| < 2^45. Limit documented in the module and checked by an assertion (< 2^46).
- Verilator cannot run the vendor DSP model (it tests inputs for 'z'), so PIPE_DSP = 2 is verified
  in QuestaSim only. cocotb Makefiles stop with a clear message for PIPE_DSP = 2.
- Waveform testbench (`make -C tb PIPE_DSP=2`): PASS, 362 records, 23 assertions, 0 failures.
- One UVM run: the DSP48E2 instances are present (`g_prim/u_mx/u_lo` ...), 16,384 records match.
- Variants 0 and 1 rechecked after the change: cocotb 9/9 (both), AXI 6/6 (PIPE_DSP = 1).
- Full UVM regression with PIPE_DSP = 2: running.
- New timing script: `vivado/ooc_prim_200_pr.tcl` (200 MHz, place and route, PIPE_DSP = 2).

## Verification of RTL change 02 (PIPE_DSP = 2), 2026-12-09 22:35

| Check | Result |
|---|---|
| UVM, `make -C uvm regress PIPE_DSP=2` (QuestaSim, Xilinx DSP48E2 model + glbl) | 74 of 74 pass, 0 UVM errors, 0 SVA failures (16 assertions incl. the new |c| range check), 7,907 packets, 3,722,417 records, 372 of 372 bins, statements 99.67 % |

Record count vs PIPE_DSP = 0 (3,719,540): +2,877. All of the difference is in `reset_test`
(urban seed 1: 152,397 vs 149,742; single seed 1: 80,886 vs 80,664). As with change 01, the reset
cuts the stream at a different point when the pipeline is longer (latency 10). The other 71 runs
give the same count as PIPE_DSP = 1. Every record that leaves the DUT matches the C model.

---

## OOC 02-04: three versions at 200 MHz, placed and routed (2026-12-09 22:24-22:46)

Run by the user, one after the other, same script (`vivado/ooc_timing.tcl`, `CLK_NS 5.0`,
`RUN_PLACE 1`, top `lidar_axi_top`, part xck26-sfvc784-2LV-c, 1.0 ns I/O delay on all ports).
Reports: `vivado/results/ooc_200MHz_pr_{base,dsp,prim}/`. Logs with the DSP tables: `~/viv_{base,dsp,prim}/vivado.log`.

| | Base (PIPE_DSP 0) | A: registers in RTL (1) | B: DSP48E2 by hand (2) |
|---|---|---|---|
| Run time | 22:24-22:31 | 22:31-22:37 | 22:37-22:46 |
| WNS setup | +0.650 ns | **+1.306 ns** | +1.046 ns |
| WHS hold | +0.034 ns | +0.023 ns | +0.039 ns |
| Failing endpoints | 0 / 10,241 | 0 / 11,394 | 0 / 12,215 |
| Worst path | xyz stage 5: `mx51` DSP -> `mx5_reg[49]`, 4.311 ns, 83 % logic, 11 levels | `u_csr/cfg_profile_reg[1]` -> `u_parser/crc_reg[35]/CE`, 3.566 ns, 79 % route | port `s_axi_araddr[8]` -> `u_csr/s_axi_rdata_reg[3]`, 2.991 ns, 74 % route |
| 20 worst paths in | u_xyz (20) | u_parser (20) | u_csr (20) |
| DPOP-3 / DPOP-4 | 9 / 15 | 2 / 9 | 0 / 6 |
| Other DRC | RTSTAT-10 x1 | RTSTAT-10 x1 | RTSTAT-10 x1, AVAL-155 x6 (advisory: unused D port tied to ground) |
| LUT / FF / SRL / DSP | 2,325 / 2,233 / 99 / 16 | 2,377 / 2,327 / 151 / 16 | 2,280 / 2,367 / 183 / 16 |
| xyz_engine LUT / FF | 934 / 697 | 1,082 / 791 | 889 / 831 |
| XYZ latency | 6 clocks | 8 clocks | 10 clocks |

**Reading.**
1. Both A and B remove the XYZ engine from the critical paths at 200 MHz. In the base all 20 worst
   paths are in stage 5; in A and B none of the 20 is in u_xyz.
2. The WNS of A and B is therefore set by OTHER blocks (parser CRC enable, register read mux),
   which are mostly route delay. The A-vs-B WNS difference (0.26 ns) comes from where those
   unrelated paths were placed in each run, not from the XYZ change. Do not read it as "A is faster".
3. DSP warnings: A removed 13 of 24. For a product split over two DSPs, Vivado put the single new
   RTL register into the second DSP only; the first DSP of each pair kept MREG=0/PREG=0. B removes
   all stage 5 warnings (the hand-placed DSPs use MREG and PREG); the 6 left are the stage 3
   products, which are still inferred.
4. B uses the fewest LUTs (the rounding adders moved into the DSP C port) but more FFs/SRLs (side
   signals wait 4 clocks for the DSPs).
5. Correction to the OOC 01 note: the base was predicted to fail 200 MHz after routing, using
   build 01's 1.485 ns route delay. In the OOC run the route was 0.727 ns and the base passed
   (+0.650 ns). The full system build may differ again.

**Next targets** (now outside the XYZ engine):
- `u_csr` configuration -> parser CRC clock enable: high fan-out of a configuration bit. Candidate:
  one extra register (or a replicated copy) of `cfg_crc_en` / profile inside the parser.
- AXI-Lite read mux in `u_csr` (B's worst path): partly the modelled 1.0 ns input delay of the OOC
  run; check in the full design before changing it.
- To compare the XYZ engine alone between A and B: `report_timing -through [get_cells u_core/u_xyz/*]`
  on each checkpoint (`ooc_lidar_axi_top.dcp`).

## Per-block comparison of OOC 02-04 (vivado/xyz_compare.tcl, 2026-12-09 23:03)

`report_timing -through <block cells>` on each routed checkpoint. Reports:
`vivado/results/ooc_200MHz_pr_*/xyz_paths_*.rpt`, `worst_*.rpt`. Clock 5.000 ns.

| Worst path through | Base | A (PIPE_DSP 1) | B (PIPE_DSP 2) |
|---|---|---|---|
| **XYZ engine** | **0.650** (stage 5 DSP -> mx5_reg) | **1.427** (encoder ROM BRAM -> DSP q_ca B input) | **1.251** (port s_axi_wvalid -> DSP ox3 CEB2) |
| XYZ, 5 worst | 0.650 0.662 0.680 0.681 0.691 | 1.427 1.650 1.688 1.692 1.692 | 1.251 1.311 1.456 1.538 1.563 |
| Parser | 1.172 (m_axis_tready -> o_beat CE) | 1.306 (cfg_profile -> crc CE) | 1.062 (CSR read path) |
| Register block | 1.048 (s_axi_wvalid -> DSP CE) | 1.306 (cfg_profile -> crc CE) | 1.046 (s_axi_araddr -> s_axi_rdata) |
| Lost-packet monitor | 1.589 (cfg_col_shift -> cnt_gaps CE) | 1.631 (same) | 1.046 (CSR read path) |
| Input control | 1.407 (m_axis_tready -> s_axis_tready) | 1.689 (same) | 1.729 (timer -> o_beat CE) |
| Packer | 1.095 (m_axis_tready -> DSP CEP) | 1.408 (m_axis_tready -> crc CE) | 1.120 (m_axis_tready -> o_beat CE) |

Note: `-through <cells>` also matches paths that start or end on the block's pins, so a row can show
a path that only touches the block (for example the CSR read path in B's monitor row).

**Reading.**
1. The XYZ engine itself: base 0.650 ns -> A 1.427 ns (+0.777) -> B 1.251 ns (+0.601). Both fixes removed
   the arithmetic from the critical path. A's XYZ limit is now routing from the encoder ROM (BRAM) to a
   DSP input; B's is a clock-enable path from an input port.
2. A recurring pattern in ALL three versions: paths that end on CLOCK-ENABLE pins (CE, CEB2, CEP) of
   many registers and DSPs, starting at `m_axis_tready` (the output back-pressure) or at configuration
   registers (`cfg_profile`, `cfg_col_shift`). This is fan-out of the pipeline stall signal and of
   static configuration bits. It is the next common bottleneck, independent of the DSP change.
3. Paths that start at ports (`m_axis_tready`, `s_axi_*`) carry the OOC model's assumed 1.0 ns input
   delay. In the full system they start at DMA / SmartConnect registers. Confirm them in a full build
   before acting on them.

**Next RTL candidates (not done):**
- Register slice (skid buffer) on `m_axis` so that `m_axis_tready` drives one register, not the stall
  of the whole pipeline.
- Local copies of configuration bits in each block (parser, monitor), or a timing exception for
  configuration that only changes while the input is disabled.

---

## Strategy sweep and pblocks, version A (PIPE_DSP 1), 200 MHz (2026-12-09 23:07 - 2026-12-10 00:36)

Script `vivado/optimize_flow.tcl -tclargs VER=dsp CLK_NS=5.0` (GUI mode), run by the user, 88 min.
One synthesis, then 14 place-and-route runs from the same netlist. Table:
`vivado/results/optimize_flow_dsp_5p0ns.txt`; per run: `vivado/results/sweep_p1_5p0ns[_pb]/`.

| Strategy (place / phys_opt / route) | WNS, no pblocks | WNS, with pblocks | WHS (no pb) |
|---|---|---|---|
| S0_default (Default / Default / Default) | +1.306 | +1.061 | +0.023 |
| S1_explore (Explore x3) | +1.306 | +1.061 | +0.023 |
| S2_extratiming (ExtraTimingOpt / AggressiveExplore / AggressiveExplore) | +0.987 | +0.790 | +0.036 |
| S3_earlyblock (EarlyBlockPlacement / Explore / Explore) | +1.305 | +1.065 | +0.043 |
| S4_spread (AltSpreadLogic_high / Explore / Explore) | +0.987 | +0.790 | +0.036 |
| S5_netdelay (ExtraNetDelay_high / AggressiveExplore / Explore) | **+1.399** | +1.102 | +0.040 |
| S6_postplace (ExtraPostPlacementOpt / AggressiveFanoutOpt / Explore) | +1.306 | +1.061 | +0.023 |

All 14 runs: TNS 0, THS 0, same cell counts (2,087 LUT cells, 2,327 FF; "LUT cells" counts
cells, so it is lower than the report's 2,377 LUT sites).

**Reading.**
1. Pblocks made every strategy worse, by 0.25-0.30 ns. Floorplan report (`results/floorplan_dsp/`):
   all blocks already sit together in one region (slices X24-X37, Y105-Y202), and their bounding
   boxes overlap. The pblocks fence that same region per block and take freedom from the placer.
   At about 2 % device use, floorplanning does not help. Rejected on evidence.
2. The "stronger" directives S2 and S4 are 0.3 ns WORSE than Default (same lesson as the HFT project).
3. The best, S5_netdelay, is +0.093 ns over Default. That is within placement noise; not a clear win.
4. Best run's worst paths: from ports into the AXI-Lite register block (`s_axi_araddr` -> `s_axi_rdata`,
   `s_axi_wvalid` -> cfg CE). These carry the OOC model's assumed 1.0 ns input delay.
5. Conclusion: placement strategies and pblocks give no real gain on this design. The gain came from
   the RTL change (XYZ engine +0.650 -> +1.427 ns). Further gains need RTL changes (register slice on
   m_axis, local configuration copies, a registered AXI-Lite read path) or a real system build.

**Flow notes.**
- Run time: about 4.3 min per run, of which about 1.4 min is `open_checkpoint` in GUI mode.
  Batch mode avoids most of that.
- Memory: Vivado peak 16.2 GB on the 17 GB VM. One run (S1 with pblocks) took 16 min instead of 4,
  likely swapping. Use batch mode for long sweeps.
- Script bug: `floorplan_view.tcl` counts DSP sub-cells (9 per DSP48E2), so it reports 144 DSP for
  the XYZ engine instead of 16. Correct value: 16 DSP48E2.

---

## Floorplan sweep: 6 pblock variants x 7 strategies, version A (PIPE_DSP 1), 250 MHz (2026-12-10 17:57-23:01)

Script `vivado/floorplan_sweep.tcl -tclargs PIPE_DSP=1 CLK_NS=4.0`, batch, run by the user (started from the Vivado
Tcl console, so it ran as a child of the GUI). One synthesis, reused by all 42 runs. 294 min wall time, of which
about 2 h the VM was paused (host asleep). Pblock files: `vivado/pblocks/`. Per run: `vivado/results/sweep_p1_4p0ns[_<variant>]/`.

WNS in ns at 4.000 ns (250 MHz). All 42 runs: timing met, TNS 0, THS 0, lowest WHS +0.035 ns.

| Strategy | none | pb1 per block | pb2 one region | pb3 XYZ only | pb4 parser compact | pb5 parser + XYZ |
|---|---|---|---|---|---|---|
| S0_default | 0.403 | 0.514 | 0.468 | 0.516 | 0.569 | 0.509 |
| S1_explore | 0.403 | 0.514 | 0.468 | 0.516 | 0.569 | 0.509 |
| S2_extratiming | 0.453 | **0.612** | 0.557 | 0.373 | 0.330 | 0.539 |
| S3_earlyblock | 0.471 | 0.325 | 0.384 | 0.345 | 0.596 | 0.461 |
| S4_spread | 0.402 | **0.612** | 0.557 | 0.420 | 0.429 | 0.539 |
| S5_netdelay | 0.362 | 0.401 | 0.356 | 0.487 | 0.570 | 0.446 |
| S6_postplace | 0.498 | 0.427 | 0.456 | 0.501 | 0.569 | 0.535 |
| best | 0.498 | **0.612** | 0.557 | 0.516 | 0.596 | 0.539 |
| median of 7 | 0.403 | 0.514 | 0.468 | 0.487 | **0.569** | 0.509 |

**Reading.**
1. Version A meets 250 MHz with every variant and strategy (worst run +0.325 ns). Build 01 RTL was taken to 100 MHz;
   the OOC block now has margin at 250 MHz.
2. At 250 MHz every pblock variant beats "none" in its median (+0.07 to +0.17 ns). At 200 MHz the per-block pblocks
   were worse by 0.25-0.30 ns. The value of a floorplan depends on how hard the clock is: when timing is easy, pblocks
   only take freedom away; when it is tight, keeping blocks together starts to pay.
3. Best single run: pb1 per-block with S2 ExtraTimingOpt or S4 AltSpreadLogic_high, +0.612 ns. Its worst path:
   port `s_axi_wvalid` -> `u_csr/cfg_bx_q4_reg[14]/CE` (register block, modelled 1 ns port delay).
4. Most consistent: pb4 (parser pulled down next to the XYZ engine): median +0.569, 4 of 7 strategies >= +0.569.
   This supports the "stretched parser" hypothesis in the OOC setting. Its best run's worst path is a configuration
   fan-out (`cfg_col_shift` -> `u_seq/cnt_gaps` CE). Full-system check still pending.
5. Strategy spread inside one variant (up to 0.27 ns) is as large as the difference between variants. The ranking is
   therefore a tendency, not a precise result. The RTL change (XYZ engine +0.650 -> +1.427 ns at 200 MHz) remains the
   largest single gain.
6. Remaining worst paths are register-block and configuration enables from ports or config registers, and BRAM -> DSP
   in the XYZ engine. Next: register slice on m_axis (stall fan-out), registered AXI-Lite read path, local config copies.

**Script bug found and fixed:** the final table of `floorplan_sweep.tcl` printed the synthesis path instead of the
variant name (the sourced sweep overwrote the loop variable `v`). Numbers were not affected; the table above is built
from the per-variant folders. Fixed: loop variable renamed to `fs_v`.

## Note 2026-12-10 23:10: build 01 routed checkpoint is gone

`project_impl_sweep.tcl` ran `reset_run synth_1` on 2026-12-10 00:49. Resetting synth_1 also resets its child impl_1,
which deleted `FPGA_LIDAR.runs/impl_1/lidar_ps_wrapper_routed.dcp`. Build 01 can no longer be OPENED in Vivado.
Its reports, logs, block-design Tcl and bitstream are safe in `vivado/results/build01_100MHz/` (archived 2026-12-09).
To open it again it must be rebuilt (PIPE_DSP 0, PL0 100 MHz). Lesson: archive the routed .dcp together with the reports.

---

## RTL change 03: register slice on the output stream, OUT_SLICE = 1 (2026-12-11 04:00)

- New `rtl/axis_skid.sv`: 2-register skid buffer (main + spare), `s_ready = !skid_valid` (from a flip-flop),
  full throughput, latency 1 clock.
- `rtl/lidar_core.sv`: new parameter `OUT_SLICE` (default 0 = unchanged). With 1, the record + TLAST + fault
  flag (194 bits) pass through `axis_skid` between the XYZ engine and the output. `m_axis_tready` then drives
  only the slice; the XYZ engine's stall (`ce_pipe`) and the parser see a registered ready. Counters and the
  fault interrupt now use the slice's output side. Passed up through `lidar_axi_top` and `lidar_axi_wrap`.
- Target: the path `m_axis_tready` -> 1,106 clock-enable pins (82.7 % net delay) seen in the 200 and 250 MHz runs.
- Unit test `sim_skid/` (QuestaSim, random valid/ready, full-speed and long-stall phases): 95,391 words, none
  lost, none duplicated, order kept, 1,000 words in 1,000 clocks at full speed.
- Test gap found by a mutation check: the first testbench kept `s_data` unchanged after acceptance, so a slice
  that read `s_data` instead of its spare register still passed. Fixed: the testbench now presents the next
  word right after acceptance and random junk when idle; the broken slice now fails at once.
- System tests with PIPE_DSP = 1 and OUT_SLICE = 1: cocotb core 9/9, cocotb AXI 6/6, waveform testbench PASS
  (362 records, 23 assertions, 0 failures). Lint clean for all 4 PIPE_DSP x OUT_SLICE combinations (0/1).
- Vivado scripts take `OUT_SLICE` now (`ooc_timing.tcl`, `ooc_strategy_sweep.tcl`, `floorplan_sweep.tcl`;
  output folders get an "s", e.g. `sweep_p1s_4p0ns`). Not built yet.
- UVM full regression, PIPE_DSP = 1 + OUT_SLICE = 1 (uvm/regress_slice.out): 74/74 PASS, 0 UVM errors,
  0 SVA failures, 7,907 packets / 3,717,269 beats compared, covergroup bins 372/372, total 99.14 %.
  Same coverage as every earlier run (the "10 uncovered" line counts ZERO rows, same in all old logs).
- Overnight Vivado (user started `vivado/night_slice_sweeps.sh`, 2026-12-10 23:30): 250 MHz none+pb4,
  250 MHz pb1/pb2/pb3/pb5, 300 MHz none+pb4, all OUT_SLICE = 1. Results pending.

## Build 07: 250 MHz floorplan sweep WITH the register slice (OUT_SLICE = 1), 2026-12-11 overnight

42 runs (6 floorplan variants x 7 strategies), PIPE_DSP = 1, OOC, 4.0 ns. All 42 met timing.
Folders: `vivado/results/sweep_p1s_4p0ns*`. Compared with build 06 (same sweep, no slice).

| Variant | median old | best old | median slice | best slice |
|---|---|---|---|---|
| none | 0.403 | 0.498 | 0.341 | 0.381 |
| pb1 per block | 0.514 | **0.612** | 0.402 | 0.544 |
| pb2 one region | 0.468 | 0.557 | 0.267 | 0.535 |
| pb3 XYZ only | 0.487 | 0.516 | 0.499 | 0.566 |
| pb4 parser compact | **0.569** | 0.596 | 0.323 | 0.437 |
| pb5 parser + XYZ | 0.509 | 0.539 | 0.468 | **0.641** |

- Cost: LUT 2,087 -> 2,271 (+184), FF 2,327 -> 2,693 (+366 = the slice, 2 x 194 bits minus constants). DSP same.
- **The fan-out path is gone:** `m_axis_tready -> parser` was a worst path in 3 old runs, in 0 new runs.
  The worst paths moved to the XYZ engine (`g_dsp.vld -> ox4`, 6 runs; encoder ROM -> DSP B input),
  the parser CRC input, and the CSR write path.
- **But the slack did not grow.** Best single run is a little better (0.641 vs 0.612 ns), the medians
  are mostly worse (e.g. none 0.403 -> 0.341, pb4 0.569 -> 0.323). Reading: the ready net was the worst
  path only in a few runs; the slice adds 366 FFs and moves the limit to the next paths, which are
  about as long. The run-to-run spread (placer noise) is larger than the gain. pb4 was tuned for the
  old netlist and no longer helps.
- Lesson for the interview: removing the worst path does not raise WNS when the next paths are
  within ~0.1 ns of it. Look at the path histogram, not the single worst path.

## Build 08: 300 MHz probe with the slice (3.333 ns), none + pb4

- none: all 7 strategies MET, 0.090 to 0.275 ns (best S5 NetDelay).
- pb4: 5 of 7 met (best S0/S1 +0.344, S6 +0.269, S3 +0.223, S5 +0.211); S2 and S4 FAIL at -0.206 ns.
- The failing path is inside one DSP: `g_dsp.mym0` A/B input -> `mym_reg` ALU output (the multiplier with
  no M register between them). At 300 MHz the DSP48E2 needs MREG on this multiply too: next fix for 300 MHz.
- Worst paths at 300 MHz (none): mostly encoder ROM (BRAM) -> DSP A/B input in the XYZ engine.
- No 300 MHz run without the slice exists, so this does not show the slice is what makes 300 MHz work.
- Checked in the GUI (slice_view.tcl on run pb5 + S3): `m_axis_tready` drives **7 loads** now (was 1,106).
  The slice = 557 cells: 182 FF main register + 182 FF skid register + the select LUTs.
  Screenshot: ~/Pictures/Screenshots/Screenshot from 2026-12-11 12-15-02.png
- GUI screenshots in docs/optimization/slice_250MHz/ (00-06). Readings:
  - tready_paths: `m_axis_tready` -> 1 LUT -> slice main register CE (182 loads), slack **+1.350 ns**,
    1.565 ns, 85.5 % wire. Before the slice the same port reached the parser/XYZ in 5 LUT levels, +0.510 ns.
    (7 = direct loads of the port net; one of those LUTs is the main-register enable that fans to 182 FF.)
  - High fan-out nets: top is `u_core/u_xyz/CEA1`, 1,014 loads, driven by a **BUFGCE** (most likely the
    XYZ stall enable, now from a flip-flop, promoted to a global buffer). Then core_rst_n 745, tbl_addr 433 x 6.
  - Worst path: s_axi_wvalid -> u_csr/cfg_cpp_reg CE, 2.274 ns, 69.5 % wire, 4 LUT levels, +0.641 ns.

## Build 09: full system for the board, 100 MHz, PIPE_DSP = 1, OUT_SLICE = 1 (2026-12-11 22:30)

GUI project FPGA_LIDAR, impl_1 (default strategy), PL0 = 100 MHz (99.999), bitstream written.
- Setup WNS **+5.582 ns** (build 01: +4.700), hold WHS +0.010 ns, 0 failing endpoints, 32,105 endpoints. All met.
- Power 2.766 W total: PS 2.417 W (95 % of dynamic), PL logic+signals+clocks about 0.05 W, static 0.301 W, 31.4 C.
- Placement: all PL logic sits in the bottom-left clock regions (X0Y1/X1Y1) next to the PS-PL AXI ports.
- Screenshots: docs/optimization/board_100MHz/.

## Board 01: build 09 loaded on the KR260 (2026-12-11 23:52)
- `xmutil loadapp lidar`: "lidar: Loaded with slot_handle 0"; listapps shows lidar 0->0 (k26-starter-kits unloaded).
- PL clock check: pl0_ref = 99,999,999 Hz, owner axi:clocking0 (the overlay enabled it).
- DMA memory finding (read-only checks): 0x70000000 is inside System RAM, in the 800 MiB CMA area
  (reserved 0x44600000-0x765FFFFF, kernel option cma=800M). Kernel has CONFIG_STRICT_DEVMEM=y, so /dev/mem
  will refuse to map it. The kernel options come from /boot/firmware/boot.scr.uimg (U-Boot script), not from
  /etc/default/flash-kernel (empty). /dev/dma_heap/reserved (CMA) and /dev/dma_heap/system exist.
- App change (user chose "change the app", not the boot): new `sw/dma_buf.hpp` (DevMemBuf / HeapBuf).
  Default buffer now from /dev/dma_heap/reserved (CMA): 64 MiB, physical address from /proc/self/pagemap,
  every page checked contiguous, below 4 GiB (32-bit DMA). HP0 is not coherent: TX cleaned (dc cvac), RX
  invalidated (dc civac) by virtual address. `--buf-phys` keeps the old /dev/mem path; `--heap NAME` added.
  PC mock test: make test all passed. Board has no g++ and no internet -> new `make cross` (static arm64,
  needs g++-aarch64-linux-gnu on the PC). Not yet run on the board.
- Board try 1 (2026-12-12): AFI_FS 0xa00 -> 0x800 OK; then "ERROR: buffer page not present": the CMA dma-heap
  mapping is VM_PFNMAP, so /proc/self/pagemap cannot show it. DMA in the design: c_addr_width 32, no SG (hwh).
  Fix: HugeBuf (default, --heap huge): one 2 MiB hugetlb page below 4 GiB. Board RAM: zone DMA 0-2 GiB, zone Normal
  at 32 GiB (Normal free 312,097 pages). App maps Normal-free/512+64 surplus hugepages (nr_overcommit raised then
  restored at once), keeps the first page below 4 GiB, unmaps the rest. App sends one packet per DMA, so 1 MiB TX +
  1 MiB RX is enough (rx_max ~98 KB). make test passed; arm64 rebuilt and copied.
- Board try 2: hugepage at phys 0x03400000 (page 574/651), ID 0x4C494441 OK, DMA both ways no error, PKT_OK 1,
  CRC_ERR 0, but 4096/4096 records wrong and POINTS/LOST_COLS/GAPS/REORDER differ. Cause found: AFIFM2 (HP0,
  0xFD380000) RDCTRL/WRCTRL = 0x3b0, width bits 0 = 128-bit; design HP0 = 64-bit (PSU__SAXIGP2__DATA_WIDTH 64).
  App now sets bits [1:0]=01 before the DMA. Rebuilt and copied; try 3 pending.
- Board try 3 (HP0 fixed to 64-bit): 1 packet, 4096 records, 0 record mismatches, 0 count mismatches, all 13
  counters equal the model (POINTS 1555), RESULT: PASS. First bit-exact result on the real KR260.
- Board FULL RUN (2026-12-12 00:12): 640 packets (10 frames of real OS-1-128 urban_drive data), 2,621,440 records
  compared, 0 record mismatches, 0 count mismatches, 0 DMA failures. PKT_OK 640, POINTS 1,379,722, FRAMES 9,
  all errors 0 -- every counter equals the model. Throughput 5,330.9 packets/s (DMA+wait 0.120 s, total 0.638 s);
  the sensor sends 640 packets/s (10 Hz x 64), so 8.3x real time, limited by one-packet-per-DMA software polling.
  RESULT: PASS. Screenshot docs/optimization/board_100MHz/04_board_full_run_PASS.png
- Board vs SDK (tools/board_view.py): frame 2214, board 123,345 points = SDK 123,345 points; pixel by pixel
  worst |board - SDK| 0.049 mm, mean 0.025 mm (fixed-point rounding, LSB 1/16 mm). PNG 06_topview_fpga_vs_sdk.png.
  3D viewer docs/board_view/index.html (arrow keys turn 360°, orbit mode, 3 colour modes), artifact
  https://claude.ai/artifact/7FSz8TWNvLMmjG5TfzpzvD
- PROOF RUN (hardware-only program, 2026-12-12 01:15): sw/hw_only.cpp built WITHOUT the C model (`make hwonly`;
  aarch64 nm: no lm_* symbols; full app has lm_crc64/lm_packet/lm_xyz/...). On the board: 640 packets,
  2,621,440 records, 1,379,722 points, 0 DMA failures, 0.382 s; FPGA counters identical to the full run.
  points_hw.bin byte-identical to the full app's points.bin (sha256 dc627d7f...). Against the Ouster SDK on the PC:
  all 10 frames, first return, 1,233,430 points, point count equal in 10/10 frames, worst 0.050 mm.
  (The other 146,292 points are second returns of the dual-return profile; the SDK check uses RANGE only.)

## RTL change 04: 3D zone monitor (Stage C), 2026-12-12
- `rtl/zone_monitor.sv`: 8 axis-aligned boxes (signed 1/16 mm, sensor frame), per-frame point counts, alarm
  when count >= threshold (threshold 0 = never), frame end = first record of a new frame id or ZONE_FLUSH.
  Passive tap on the record stream (pt_tvalid && pt_tready): never stalls the data path. 3 pipeline stages.
  Registers 0x100-0x2FF; IRQ source bit 5; VERSION 0x00020000. Zone config on the bus reset, results on core reset.
- Verilator lint clean (only the 2 old xyz_engine width warnings). sim_axi: 8/8 PASS (new: zone_registers,
  zone_alarm_real_data: counts/alarms/frame id/IRQ/flush/inclusive edges vs a Python reference), and 8/8 with
  PIPE_DSP=1 OUT_SLICE=1. Files added to build_lidar_kr260.tcl, ooc_timing.tcl, ooc_strategy_sweep.tcl,
  project_impl_sweep.tcl. App: --zones FILE (sw/zone.hpp), per-frame FPGA report vs a software reference.
- Scene: tools/e57_scene.py turns the brother's workshop scan (~/scan.e57, 2 ReCap scans, 13.98 M points;
  public use confirmed) into 25 frames of OS-1-128 DUAL packets (1,600 packets) from a virtual sensor at the
  scan-0 position (1.70 m), with a walking person (about 1,400-2,700 pixels). Ouster SDK decodes all 25 frames;
  RANGE equals the C model with 0 differences. Expected alarms: sensor_1m frames 5-10, machine_A frames 10-22.
  data/workshop/: workshop.pcap, workshop_pack.bin, workshop_zones.txt, sdk_check.png.
- Board (old bitstream, VERSION 1): workshop_pack.bin, 1,600 packets, 6,553,600 records, 0 mismatches, all
  counters equal (POINTS 3,260,536, FRAMES 24), 5,370 packets/s: RESULT PASS. --zones correctly refused
  ("no zone monitor, VERSION 0x00010000"). Zone run waits for the new bitstream.
- Workshop 3D viewer (tools/workshop_view.py -> docs/workshop_view/index.html, artifact
  https://claude.ai/artifact/TJZMv1SFCyLdgAmdHdxmRM): 25 frames of the board's points, zone boxes, alarm timeline.
  Zone counts from board points with the zone-file boxes: machine_A alarm frames 10-22, sensor_1m frames 5-10
  (these, not the e57_scene printout, are the numbers to expect from the hardware run: e.g. machine_B 266).
- Build 10 (GUI project FPGA_LIDAR, zone monitor + slice + PIPE_DSP=1, PL0 100 MHz), 2026-12-12 02:02:
  WNS +4.756 ns (build 09: +5.582), WHS +0.010, 0 failing, 38,974 endpoints. Worst path is now the AXI-Lite
  read: axi_smc payload register -> u_csr/s_axi_rdata_reg (the zone read mux adds levels). Whole design
  8,084 LUT (6.9 %), 11,001 FF (4.7 %), 5.5 BRAM, 16 DSP. Lidar block after synthesis: 4,191 LUT, 5,061 FF.
  Power 2.769 W (build 09: 2.766 W).
- Board 02 (build 10, VERSION 0x00020000), 2026-12-12 02:06: workshop_pack.bin + workshop_zones.txt:
  zone monitor 25 frames, 18 with an alarm, 0 report mismatches vs the software reference, ALARMED register 18.
  machine_A alarm frames 10-22 (2,673 pts in frame 14), sensor_1m frames 5-10, machine_B 266 (static, below 289).
  Data path: 1,600 packets, 6,553,600 records, 0 mismatches, all counters equal, 5,411.5 packets/s. RESULT PASS.
  Screenshot docs/optimization/board_100MHz/08_board_zone_monitor_PASS.png.

## RTL change 05: low power (LOW_POWER parameter), 2026-12-13
- `LOW_POWER` (3 bits, default 0 = build 10 logic): bit 0 data gating (per-stage enables in `xyz_engine.sv`;
  the 97-bit meta delay line keeps one enable so it stays in SRLs), bit 1 BRAM read enable, bit 2 core clock
  gate (`rtl/lidar_clk_gate.sv`: two SIBLING BUFGCEs, free + gated, one CLOCK_DELAY_GROUP; CTRL[2] clk_off,
  STATUS[2] clk_gated, gates only when idle; soft reset forces the clock on). `power_opt_design` = 4th method.
  New output `fclk` (free clock); wrapper input renamed `aclk` -> `clk_in` (Vivado ties buses to a pin NAMED aclk).
- Verified: cocotb 9/9 (LP 0/3/4/7), sim_axi new test `clock_gate`, mutation caught, QuestaSim tb PASS,
  UVM LP3 74/74, 3,717,269 beats identical, 372/372 bins. App: `--sleep`, `--precompute`, REPLAY_PERIOD always
  written, PFN-0 hugepage skipped.
- Failures fixed on the way: per-stage meta enables cost 1,105 FF (SRLs lost); a BUFGCE cascaded after the BUFG
  failed hold (WHS -0.927 / -1.918); XDC cannot contain `if`; Vivado power ignores activity on clock nets, only
  `set_case_analysis 0` on the BUFGCE CE models a stopped clock.
- OOC block (100 MHz, vectorless): stopped dynamic 12 -> 5 mW (-58 %); running numbers not comparable (SAIF).
- Build 11 (GUI FPGA_LIDAR, LOW_POWER 7, fclk drives the whole AXI system), 2026-12-13 14:33: WNS +2.177,
  WHS +0.010, 0 failing / 38,906. Vivado chip power (vivado/power_fullsystem.tcl): run 2.776 W (build 10 2.769),
  stopped 2.753 W (2.756); lidar core running 17 -> 11 mW, block stopped 9 -> 5 mW. PS 2.417 W both.
- Board 03 (build 11): 640 packets, 0 mismatches, 5,399.8 pkt/s, PASS. Clock gate measured with the INA260:
  3.454 -> 3.435 W = -19 mW.
- PS power sweeps (tools/board/power_sweep.sh, run_all_sweeps.sh, live_view.sh, cpumhz): results in
  docs/optimization/ps_power/results.md. Real-time load 640 pkt/s, 0 mismatches in every run.
  Clock only, 4 cores, C model precomputed: 1333 MHz 4.076 W (157 pkt/J), 666 3.827, 444 3.692 (174),
  333 3.623, 266 3.518 W (182 pkt/J, max 909 pkt/s). Normal vs best: -558 mW (-13.7 %); choice 444 MHz -384 mW.
  C model inline: best 666 MHz x 3 cores 3.900 W (-251 mW). Cores, DP/GPU/USB1 off, governors: no gain.
- Board/kernel findings (6.8.0-1015-xilinx): (1) after the first cpufreq change the ACPU divider is one step too
  high (ask 666 -> real 444); real clock from cpuinfo_cur_freq / cpumhz; (2) re-binding the mali GPU driver =
  kernel Oops -> soft lockup; (3) CPU hotplug at a lowered clock -> soft lockup (journal: `cpu3 online -> 0`).
  Root fs is on USB0 (SD card): USB0 must stay on.

## Build 12 / Board 04: ILA debug build (build 11 + one ILA), 2026-12-13 17:34
- mark_debug on 33 nets (AXIS in/out, cfg/status, parser state with fsm_encoding none, ev_*, XYZ vld, clock-gate idle_cnt/ce).
  ILA u_ila_lidar: 18 probes, 35 bits, 4096 deep, on PS pl_clk0 (free clock). Inserted by vivado/ila_setup.tcl into
  FPGA_LIDAR/debug.xdc (remove the file for a clean build). Cost: ILA 4,035 LUT + 3.5 BRAM36, dbg_hub 432 LUT.
  Timing: WNS +3.795, WHS +0.011, 0 failing. App dir FPGA_LIDAR/app/lidar_ila; full run 640 pkts, 0 mismatches, PASS.
- Captures (vivado/ila_capture.tcl EX=1..4, CSV/VCD in vivado/results/ila/; all app runs 0 mismatches):
  EX1 trigger S_COL: first beat -> first point 24 clocks; header 8 beats, column header 3.
  EX2 pt_tvalid & !pt_tready: pt_tready 001 (192-bit record = 3 x 64-bit beats), in_tready 4 of 6, 768 clocks/column
      -> core limit ~8,100 pkt/s; board 5,400 (DMA-limited). Busy time at 640 pkt/s ~8 % (slide 30 corrected from 5 %).
  EX3 ce falling: CTRL write at t0, idle_cnt 1..8, ce falls t0+9, STATUS clk_gated t0+10.
  EX4 storage qualification pt_tvalid&pt_tready: 4096 samples = 4096 records = one packet (vs 1,260 unqualified).
- JTAG hung Linux twice (hw_server scans the ARM DAP; cores in deep cpuidle lock up). Fix for debug sessions:
  echo 1 > /sys/devices/system/cpu/cpu*/cpuidle/state*/disable (or cpuidle.off=1). VM: udev rule
  /etc/udev/rules.d/52-kr260-jtag.rules (0666 + unbind ftdi_sio from interface 0 only; console ttyUSB1 kept).
