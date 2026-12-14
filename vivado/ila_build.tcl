# \
echo ">>> ila_build.tcl is a VIVADO Tcl script (batch): vivado -mode batch -source ila_build.tcl"; return 2>/dev/null || exit 1
# ila_build.tcl -- steps 3-6 of the ILA lesson in batch: open synth_1, insert the ILA (ila_setup.tcl),
# save it to FPGA_LIDAR/debug.xdc, implement to bitstream. Expects synth_1 done (with the mark_debug RTL).
set P ~/lidar-fpga
open_project $P/FPGA_LIDAR/FPGA_LIDAR.xpr
if {[get_property PROGRESS [get_runs synth_1]] ne "100%"} { error "ila_build: synth_1 is not complete" }
open_run synth_1 -name synth_1
source $P/vivado/ila_setup.tcl
set X $P/FPGA_LIDAR/debug.xdc
if {![file exists $X]} { close [open $X w] }
if {![llength [get_files -quiet $X]]} { add_files -fileset constrs_1 $X }
set_property target_constrs_file $X [current_fileset -constrset]
save_constraints -force
puts "ila_build: debug.xdc lines: [llength [split [read [set f [open $X]]] \n]]"; close $f
reset_run impl_1
launch_runs impl_1 -to_step write_bitstream -jobs 4
wait_on_run impl_1
puts "ila_build: impl_1 [get_property STATUS [get_runs impl_1]]"
open_run impl_1
report_timing_summary -file $P/vivado/results/ila_build_timing.rpt
report_utilization -hierarchical -hierarchical_depth 3 -file $P/vivado/results/ila_build_util.rpt
puts "ila_build: WNS [get_property SLACK [get_timing_paths -max_paths 1 -setup]] WHS [get_property SLACK [get_timing_paths -max_paths 1 -hold]]"
