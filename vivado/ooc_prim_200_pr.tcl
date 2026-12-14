# OOC run of the lidar block at 200 MHz with place and route. PIPE_DSP = 2 (DSP48E2 placed by hand).
# Linux terminal:  vivado -mode batch -source vivado/ooc_prim_200_pr.tcl
set CLK_NS 5.0
set RUN_PLACE 1
set PIPE_DSP 2
set TAG ooc_200MHz_pr_prim
source [file join [file dirname [file normalize [info script]]] ooc_timing.tcl]
