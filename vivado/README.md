# vivado/ (KR260 build and analysis scripts)

- `ooc_timing.tcl` + `ooc_timing.xdc`: out-of-context synthesis of `lidar_axi_top`, K26 part, clock from `CLK_NS` (default 5.0 ns). Reports go to `vivado/reports/`.
- `build_lidar_kr260.tcl`: creates the project and block design (PS, SmartConnects, AXI DMA, `lidar_axi_top`). Variables at the top: `PROJ_ROOT`, `CLK_MHZ`, `USE_ILA`, `RUN_SYNTH`. Source it in the Vivado Tcl Console.
- No `lidar_kr260.xdc`: the block design has no user pins and the PS creates the clock.
- Steps and board run: `docs/kr260_runbook.md`. Lines marked `# CHECK:` were not confirmed for Vivado 2025.2.
