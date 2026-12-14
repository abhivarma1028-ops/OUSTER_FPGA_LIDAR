# \
echo ">>> congestion_shots.tcl is a VIVADO Tcl script: open FPGA_LIDAR, Open Implemented Design, then in the Tcl Console: source ~/lidar-fpga/vivado/congestion_shots.tcl"; return 2>/dev/null || exit 1
# congestion_shots.tcl -- congestion of build 11 (full system, LOW_POWER 7), for screenshots.
# Needs the implemented design open in the GUI (Flow Navigator > Open Implemented Design).
# Writes reports to docs/optimization/congestion/ and opens tabs; prints what to capture.
set OUT ~/lidar-fpga/docs/optimization/congestion
file mkdir $OUT
if {[catch {current_design} d]} { error "congestion_shots: open the implemented design first" }
puts "congestion_shots: design $d"

# colours: lidar core blue, clock-gate buffers orange, DMA green, SmartConnects yellow
unhighlight_objects
set core [get_cells -quiet -hier -filter {NAME =~ *u_top/u_core && IS_PRIMITIVE == 0}]
set cg   [get_cells -quiet -hier -filter {NAME =~ *u_cg/u_bufg*}]
set dma  [get_cells -quiet -hier -filter {NAME =~ *axi_dma_0 && IS_PRIMITIVE == 0}]
set smc  [get_cells -quiet -hier -filter {(NAME =~ *axi_smc || NAME =~ *axi_smc_1) && IS_PRIMITIVE == 0}]
if {[llength $core]} { highlight_objects -color blue   $core }
if {[llength $cg]}   { highlight_objects -color orange $cg }
if {[llength $dma]}  { highlight_objects -color green  $dma }
if {[llength $smc]}  { highlight_objects -color yellow $smc }
puts "congestion_shots: highlighted core [llength $core], clock gate [llength $cg], dma [llength $dma], smartconnect [llength $smc]"

# reports: files + GUI tabs
report_design_analysis -congestion -file $OUT/build11_congestion.rpt
report_design_analysis -congestion -name congestion_build11
report_design_analysis -complexity -hierarchical_depth 4 -file $OUT/build11_complexity.rpt
report_utilization -hierarchical -hierarchical_depth 4 -file $OUT/build11_utilization_hier.rpt
report_timing_summary -name timing_build11
puts ""
puts "================ READY: congestion screenshots (build 11) ================"
puts "  1  Device window: right-click > Metric > 'Vertical and Horizontal Routing Congestion per CLB'"
puts "     (blue = lidar core, orange = clock-gate BUFGCEs, green = DMA, yellow = SmartConnects)"
puts "  2  Same, metric 'Placer Congestion' (no highlight needed): shows where the placer saw pressure"
puts "  3  Tab 'congestion_build11': the table (Router/Placer, North/South/East/West, max level)"
puts "  4  Tab 'timing_build11': WNS +2.177, WHS +0.010, 0 failing (proof that it still closes)"
puts "Save the pictures to $OUT (01_router_congestion.png, 02_placer_congestion.png, 03_table.png, 04_timing.png)"
puts "Reports written: $OUT/build11_congestion.rpt, build11_complexity.rpt, build11_utilization_hier.rpt"
