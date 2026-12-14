# Optimization record

One folder per build. Each holds the screenshots and notes used to decide the next change.
The numbers are in `docs/results_log.md`. The original Vivado reports are in `vivado/results/`.

## build01_100MHz (2026-12-09)

| File | Content |
|---|---|
| `01_drc_dpop_mx51_not_pipelined.png` | DRC window, DPOP #1: DSP `mx51` output `mx51.P` is not pipelined (PREG=0). Vivado suggests an extra register stage after the multiply, or PREG=1. Device view shows the cell |
| `02_schematic_mx51_dsp48e2.png` | Schematic of `mx51`, a DSP48E2 inside `lidar_axi_wrap_0/inst/u_top/u_core/u_xyz` |

What the screenshots show:

- `mx51` and `mx51__0` are the two DSP48E2 blocks that Vivado made for `mx5 <= rp4 * dx4 + ox4`
  in stage 5 of `rtl/xyz_engine.sv`. The product is too wide for one DSP, so it is split in two.
- PREG=0: the DSP output register is not used. The result leaves the DSP and goes straight into
  the CARRY8 add chain and then into `mx5_reg`. The same is true for `my51` (the worst path,
  slack +4.700 ns) and `mz51`.
- Vivado's hint: add one more register stage after the multiply. Then synthesis can place it
  inside the DSP (PREG=1), and the long path is cut in two.

Decision: no RTL change at 100 MHz (the path has 4.7 ns to spare). Measure at 200 MHz first,
then apply this change if stage 5 limits the clock.

## Correction (2026-12-09 15:45)

The REQP-1934/1935 warnings are NOT in our beam table. The DRC detail names
`axi_dma_0/.../I_DATA_FIFO/.../mem_reg`: they are in the AXI DMA IP's internal FIFOs.
RTSTAT-10 names 15 reset-pipeline nets inside the SmartConnect IP. Only the 24 DPOP
warnings are in our RTL. Full process: `drc_process.html`.
| `03_locate_mx51_in_rtl.png` | Step 3 (locate): DRC DPOP #1 on cell `mx51`, and `xyz_engine.sv` searched for `mx5`: line 164 `mx5 <= rp4 * dx4 + ox4;` (stage 5, PIPE_DSP = 0 branch). Taken in the Synthesized design |

## Method 2 (synthesis DSP report), build 01

Source: `vivado/results/build01_100MHz/synth_lidar_block.log` (copy; Vivado reset the live IP run
`lidar_ps_lidar_axi_wrap_0_0_synth_1` after the RTL changed).

- Line 248+: `DSP Report: Generating DSP u_xyz/<cell>, operation Mode is: ...` names each DSP and
  the RTL registers it absorbed (for example `rp4_reg`, `dx4_reg` for `mx51` = `rp4 * dx4`).
- Line 523: `DSP Final Report`, one row per DSP (16 rows). Columns AREG/BREG/MREG/PREG = how many
  register stages of each kind are used inside the DSP.
- Build 01: MREG = 0 in all 16 rows (cause of DPOP-4). PREG = 1 in 6 rows (stage 3 products,
  `p_*_reg`), 0 in the others (cause of DPOP-3). `PCIN>>17` rows are the second DSP of a pair:
  it adds the first DSP's result, shifted by 17 bits, through the cascade (product too wide for one DSP).
- Expected after PIPE_DSP = 1 (to be checked in the OOC DSP run log): MREG = 1 and PREG = 1.
| `04_method2_dsp_report_generating.png` | Step 3, method 2: `synth_lidar_block.log` searched for `DSP Report: Generating` (16 matches = 16 DSPs). Visible: `ox3_reg` (A2*B)', `p_sb0` A''*B2 and `p_sb_reg` (PCIN>>17)+A''*B2 (one 26x26 product split over two DSPs), `p_ca0` A2*B2 |
| `05_method2_dsp_final_report_table.png` | Step 3, method 2: `DSP Final Report` table (log lines 525-542), 16 DSPs. MREG = 0 in all 16 rows; PREG = 1 in 6 rows (stage 3 products and ox3/oy3), 0 in 10 rows |

## ooc_200MHz (2026-12-10)

Checkpoint `vivado/results/ooc_200MHz_pr_prim/ooc_lidar_axi_top.dcp` = version B (PIPE_DSP 2, DSP48E2 by hand),
200 MHz, default strategy. (The window title and the worst slack 1.046 ns both show version B.)

| File | Content |
|---|---|
| `ooc_200MHz/01_device_versionB_uncoloured.png` | Device view before colouring: all cells default cyan, clock regions X1Y2 / X2Y2 |
| `ooc_200MHz/02_device_versionB_coloured_worst_paths.png` | After `floorplan_view.tcl`: parser red, XYZ blue, monitor yellow, watchdog purple, register block green, input control pink, packer cyan. Timing panel: 20 worst setup paths |

Read from screenshot 02:
- Blue (XYZ engine) sits low, next to the DSP column; red (parser) spreads upward, above the others.
- Worst paths 1-4: port `s_axi_araddr[8]` -> `u_csr/s_axi_rdata_reg` (slack 1.046-1.107 ns, net delay 73-77 %, fan-out 35).
- Path 5: port `m_axis_tready` -> parser CE, **High Fanout 1106**, net delay 82.7 %: the stall signal reaches
  1,106 loads. This confirms the stall fan-out found in the per-block comparison.
| `ooc_200MHz/03_netlist_coloured_blocks_and_device.png` | Netlist panel with coloured block icons (the hierarchical cells were highlighted too: parser red, monitor yellow, watchdog purple, XYZ blue, register block green, input control pink, packer cyan), `u_parser` selected (1,268 leaf cells, 1,478 nets), Device view zoomed on the design |
| `ooc_200MHz/04_pblocks_all_on_coloured_device.png` | Floorplanning layout: the 7 pblocks of the version B proposal (`results/floorplan_view_ooc_200MHz_prim/pblock_proposal.xdc`) drawn over the coloured cells. Physical Constraints shows pb_csr and pb_parser holding the smaller pblocks that lie fully inside them, plus pb_xyz |
| `ooc_200MHz/05_pblock_parser_selected.png` | pb_parser selected (white box): the tallest pblock; it covers most of the other blocks' area. The XYZ engine's pblock has several rectangles because it holds slices, DSP sites and block-RAM sites |

Reading: the pblocks overlap almost completely, because all blocks share one small region. This is the picture
behind the sweep result (pblocks cost 0.25-0.30 ns in all 7 strategies): they fence each block inside the same
crowded area and take freedom from the placer.

## floorplan_250MHz (2026-12-10)

| File | Content |
|---|---|
| `floorplan_250MHz/01_best_run_pb1_extratiming_250MHz.png` | Best run of the 250 MHz floorplan sweep: pb1 (one pblock per block) + S2 ExtraTimingOpt, WNS +0.612 ns. Coloured blocks inside the pblock outlines (pb_xyz, pb_csr, ...). Lines on the left converge on one point outside the design area |
