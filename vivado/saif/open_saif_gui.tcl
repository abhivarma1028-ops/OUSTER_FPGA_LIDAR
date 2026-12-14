# Open a routed lidar block with its SAIF activity in the Vivado GUI.
# vivado -mode gui -source open_saif_gui.tcl -tclargs lp7   (lp0 | lp0_popt | lp3 | lp7 | lp7_popt)
set row [expr {[llength $argv] ? [lindex $argv 0] : "lp7"}]
set here [file dirname [file normalize [info script]]]
regexp {lp(\d)} $row -> lp
open_checkpoint "$here/../results/power_saif/$row/routed.dcp"
read_saif -strip_path tb_top "$here/core_lp$lp.saif"
report_power -name "SAIF power $row (real Urban Drive data, full load)"
puts "Opened $row with core_lp$lp.saif. Power window: Reports > Report Power results."
