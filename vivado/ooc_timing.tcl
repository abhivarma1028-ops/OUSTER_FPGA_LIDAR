# =============================================================================
# ooc_timing.tcl -- out-of-context synthesis of lidar_axi_top alone, K26 part.
# NOT RUN YET. Cheap first timing check; no PS, no DMA, no place and route.
#   vivado -mode batch -source vivado/ooc_timing.tcl            (or `source` in the GUI Tcl Console)
#   set CLK_NS 4.0  before sourcing to change the clock (default 5.0 ns = 200 MHz)
# Reports: vivado/reports/ (utilization, timing summary, 20 worst paths, checkpoint)
# Synthesis-only timing has no routing delay: it is an early warning, not sign-off.
# Set RUN_PLACE 1 to also run opt/place/route out of context (more accurate, slower).
# =============================================================================
# Guard: this script is NON-PROJECT. Inside an open project, read_verilog/read_xdc/synth_design
# change the project itself (top module, constraints). That happened once (2026-12-09). Stop here.
if {![catch {current_project} _p] && $_p ne "" && [file exists [file join [get_property DIRECTORY [current_project]] "$_p.xpr"]]} {
    error "This script is non-project. Run it in a terminal (vivado -mode batch -source ...), not inside the open project $_p."
}

if {![info exists CLK_NS]}    { set CLK_NS 5.0 }
if {![info exists RUN_PLACE]} { set RUN_PLACE 0 }
if {![info exists PIPE_DSP]}  { set PIPE_DSP 0 }     ;# 0: build 01, 1: DSP registers by RTL, 2: DSP48E2 by hand
if {![info exists OUT_SLICE]} { set OUT_SLICE 0 }    ;# 1: register slice on the output stream
if {![info exists TAG]}       { set TAG "" }          ;# non-empty: reports go to vivado/results/<TAG>/
set PART xck26-sfvc784-2LV-c
set here [file dirname [file normalize [info script]]]
set LIDAR_DIR [file dirname $here]
if {![file exists "$LIDAR_DIR/rtl/lidar_axi_top.sv"]} { set LIDAR_DIR "~/lidar-fpga" }
set RTL "$LIDAR_DIR/rtl"
set OUT [expr {$TAG eq "" ? "$LIDAR_DIR/vivado/reports" : "$LIDAR_DIR/vivado/results/$TAG"}]
file mkdir $OUT
puts "ooc_timing: clock $CLK_NS ns, PIPE_DSP $PIPE_DSP, place+route $RUN_PLACE, reports in $OUT"

foreach f {crc64_w32 lidar_pkt_parser lidar_seq_mon lidar_link_wd xyz_engine dsp_mac_27x24 axis_skid lidar_core lidar_csr
           lidar_in_ctrl pt_axis_pack zone_monitor lidar_clk_gate lidar_axi_top} {
    read_verilog -sv "$RTL/$f.sv"
}
# Clock constraint from the variable: fill the template
set fh [open "$here/ooc_timing.xdc"]; set x [read $fh]; close $fh
set fh [open "$OUT/ooc_timing_used.xdc" w]; puts $fh [string map [list @CLK_PERIOD@ $CLK_NS] $x]; close $fh
read_xdc "$OUT/ooc_timing_used.xdc"

# CHECK: quoting of a string generic on the synth_design command line; the path makes $readmemh work
synth_design -top lidar_axi_top -part $PART -mode out_of_context \
    -generic ENC_ROM=\"$RTL/enc_rom.mem\" -generic PIPE_DSP=$PIPE_DSP -generic OUT_SLICE=$OUT_SLICE

report_utilization    -file "$OUT/ooc_utilization.rpt"
report_utilization -hierarchical -file "$OUT/ooc_utilization_hier.rpt"
if {$RUN_PLACE} {
    opt_design; place_design; route_design
}
report_drc -file "$OUT/ooc_drc.rpt"
report_timing_summary -delay_type min_max -report_unconstrained -max_paths 10 -file "$OUT/ooc_timing_summary.rpt"
report_timing -max_paths 20 -nworst 1 -sort_by slack -path_type full -file "$OUT/ooc_worst_paths.rpt"
write_checkpoint -force "$OUT/ooc_lidar_axi_top.dcp"
puts "ooc_timing: done. Read $OUT/ooc_timing_summary.rpt (WNS line) and ooc_worst_paths.rpt"
