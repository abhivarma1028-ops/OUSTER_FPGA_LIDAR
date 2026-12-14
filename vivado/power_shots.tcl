# \
echo ">>> power_shots.tcl is a VIVADO Tcl script. Start it with: ~/Xilinx/2025.2/Vivado/bin/vivado -mode gui -source ~/lidar-fpga/vivado/power_shots.tcl -tclargs ROW=lp7"; return 2>/dev/null || exit 1
# power_shots.tcl - opens one power_compare row in the GUI and prepares the views for screenshots:
#   Device window (you choose the congestion metric), and report tabs: timing, hold_paths,
#   congestion, clocks, power.
# Start from bash (ROW = lp0, lp0_popt, lp3, lp7, lp7_popt; default lp7):
#   ~/Xilinx/2025.2/Vivado/bin/vivado -mode gui -source ~/lidar-fpga/vivado/power_shots.tcl -tclargs ROW=lp7
# Uses routed.dcp; if the route did not finish (run stopped), it opens placed.dcp.
set ROW lp7
foreach a $argv { if {[regexp {^ROW=(.*)$} $a -> v]} { set ROW $v } }
set D ~/lidar-fpga/vivado/results/power_compare/$ROW
if {[file exists $D/routed.dcp]} { set dcp $D/routed.dcp } elseif {[file exists $D/placed.dcp]} { set dcp $D/placed.dcp } else {
    error "power_shots: no routed.dcp or placed.dcp in $D (run power_compare.tcl for $ROW first)" }
open_checkpoint $dcp
puts "power_shots: opened $dcp"
# our two clock buffers, coloured (lp7 only)
set cg [get_cells -hier -quiet -filter {NAME =~ *u_cg/u_bufg*}]
if {[llength $cg]} { highlight_objects -rgb {255 107 0} $cg }
highlight_objects -rgb {75 46 248} [get_cells -hier -quiet -filter {NAME =~ u_core && IS_PRIMITIVE == 0}]
report_timing_summary -name timing
report_timing -hold -max_paths 20 -nworst 1 -name hold_paths
report_design_analysis -congestion -name congestion
report_clock_utilization -name clocks
report_power -name power
puts ""
puts "================ READY FOR SCREENSHOTS ($ROW) ================"
puts "  1  Device window: right-click > Metric > 'Vertical and Horizontal Routing Congestion per CLB'"
puts "     (blue = u_core, orange = the clock-gate buffers)"
puts "  2  congestion tab: the congestion table (Router/Placer windows, level, %)"
puts "  3  timing tab: WNS / WHS / THS"
puts "  4  hold_paths tab: double-click path 1: clock skew line (source vs destination clock)"
puts "  5  clocks tab: the BUFGCE rows and their loads"
puts "  6  power tab: Hierarchy view, u_core"
puts "Save the pictures to ~/lidar-fpga/docs/optimization/power_100MHz/ (01_..png, 02_..png ...)"
