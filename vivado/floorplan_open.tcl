# \
echo ">>> floorplan_open.tcl is a VIVADO Tcl script. Type the source command in the Vivado window, in the Tcl Console box at the bottom (\"Type a Tcl command here\"), NOT in bash."; return 2>/dev/null || exit 1
# floorplan_open.tcl -- open one 200 MHz checkpoint, colour its blocks, measure placement,
# write the pblock proposal, and switch to the floorplanning view.
#
# Linux terminal (opens the Vivado window; close other Vivado sessions first):
#   cd ~/lidar-fpga/vivado
#   ~/Xilinx/2025.2/Vivado/bin/vivado -mode gui -source floorplan_open.tcl -tclargs dsp
#
# Argument: base | dsp | prim   (default dsp = version A, the best XYZ result)
# Output:   results/floorplan_<version>/floorplan_report.txt and pblock_proposal.xdc
set v [expr {[llength $argv] ? [lindex $argv 0] : "dsp"}]
set here [file dirname [file normalize [info script]]]
set dcp "$here/results/ooc_200MHz_pr_$v/ooc_lidar_axi_top.dcp"
if {![file exists $dcp]} { error "floorplan_open: $dcp not found (use base, dsp or prim)" }
puts "floorplan_open: opening $dcp"
open_checkpoint $dcp

set FP_OUT "$here/results/floorplan_$v"
set FP_MARGIN 2
set FP_APPLY 0
source "$here/floorplan_view.tcl"

# panels for this work: device, netlist, timing
catch {report_timing_summary -name timing_$v}
catch {report_timing -max_paths 20 -nworst 1 -name worst20_$v}
catch {report_utilization -hierarchical -name util_$v}
puts "floorplan_open: done. Device window = coloured blocks. Report: $FP_OUT/floorplan_report.txt"
