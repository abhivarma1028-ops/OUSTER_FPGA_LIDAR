# \
echo ">>> slice_shots.tcl is a VIVADO Tcl script. Start it from bash with: ~/Xilinx/2025.2/Vivado/bin/vivado -mode gui -source ~/lidar-fpga/vivado/slice_shots.tcl"; return 2>/dev/null || exit 1
# slice_shots.tcl - opens the best 250 MHz slice run and prepares every view for the screenshots:
#   Device (slice coloured), Schematic (slice), and report tabs:
#   tready_paths, worst_paths, hfn (high fan-out nets), util_hier (hierarchical utilization)
# Start from bash:
#   ~/Xilinx/2025.2/Vivado/bin/vivado -mode gui -source ~/lidar-fpga/vivado/slice_shots.tcl
set HERE ~/lidar-fpga/vivado
source $HERE/slice_view.tcl
report_timing -from [get_ports m_axis_tready] -max_paths 10 -nworst 1 -name tready_paths
report_timing -max_paths 20 -nworst 1 -name worst_paths
report_high_fanout_nets -max_nets 10 -name hfn
report_utilization -name util_hier   ;# the GUI report has a Hierarchy view (-hierarchical cannot go with -name)
puts ""
puts "================ READY FOR SCREENSHOTS ================"
puts "  1  Device window: orange/magenta = slice registers (zoom in)"
puts "  2  Schematic tab: the slice"
puts "  3  hfn tab: high fan-out nets (m_axis_tready no longer on top)"
puts "  4  worst_paths tab: double-click path 1, show the delay table"
puts "  5  util_hier tab: click Hierarchy on its left, open u_core, row g_slice.u_out_slice (366 FF)"
puts "  6  tready_paths tab: the ready path now"
