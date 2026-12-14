# \
echo ">>> power_fullsystem.tcl is a VIVADO Tcl script. Open the project in Vivado (vivado ~/lidar-fpga/FPGA_LIDAR/FPGA_LIDAR.xpr), then type in its Tcl Console: source ~/lidar-fpga/vivado/power_fullsystem.tcl"; return 2>/dev/null || exit 1
# power_fullsystem.tcl -- full-chip power of a routed KR260 build, two cases, same method for every build:
#   run      Vivado defaults (vectorless), data flows
#   stopped  CTRL.enable = 0: the lidar core logic does not toggle; with the clock gate (LOW_POWER bit 2)
#            its BUFGCE CE is held at 0 (set_case_analysis: the only way Vivado's power model stops a clock)
# Batch:  vivado -mode batch -source power_fullsystem.tcl -tclargs DCP=<routed.dcp> TAG=<name>
# GUI (implemented design open): set TAG build11; source power_fullsystem.tcl
# Output: vivado/results/power_fullsystem/<TAG>/ power_run.rpt, power_stopped.rpt, summary.txt
set A(DCP) ""; set A(TAG) ""
foreach a $argv { if {[regexp {^(\w+)=(.*)$} $a -> k v]} { set A($k) $v } }
if {[info exists TAG]} { set A(TAG) $TAG }
if {$A(DCP) ne ""} { open_checkpoint $A(DCP) }
if {$A(TAG) eq ""} { error "power_fullsystem: give TAG" }
set OUT ~/lidar-fpga/vivado/results/power_fullsystem/$A(TAG)
file mkdir $OUT

proc grabnums {s} {
    set tot ""; set dyn ""; set sta ""; set ps ""; set lid ""; set core ""
    regexp {Total On-Chip Power \(W\)\s*\|\s*([0-9.<]+)} $s -> tot
    regexp {Dynamic \(W\)\s*\|\s*([0-9.<]+)}             $s -> dyn
    regexp {Device Static \(W\)\s*\|\s*([0-9.<]+)}       $s -> sta
    regexp {\|\s*PS8\s*\|\s*([0-9.<]+)}                  $s -> ps
    foreach line [split $s "\n"] {
        if {[regexp {^\|\s+lidar_axi_wrap_0\s+\|\s+([0-9.<]+)} $line -> w]} { set lid $w }
        if {[regexp {^\|\s+u_core\s+\|\s+([0-9.<]+)} $line -> w]} { set core $w }
    }
    return [list $tot $dyn $sta $ps $lid $core]
}
set lines {}
set s [report_power -hierarchical_depth 6 -return_string]
report_power -hierarchical_depth 6 -file $OUT/power_run.rpt
lappend lines "run     [grabnums $s]"

set core_nets [get_nets -hier -quiet -filter {NAME =~ *u_top/u_core/* && TYPE != GLOBAL_CLOCK}]
puts "power_fullsystem: [llength $core_nets] core nets set to 0 activity"
set_switching_activity -toggle_rate 0 -static_probability 0 $core_nets
set ce [get_pins -hier -quiet -filter {NAME =~ *u_cg/u_bufgce/CE}]
if {[llength $ce]} { set_case_analysis 0 $ce; puts "power_fullsystem: clock gate CE held at 0" }
set s [report_power -hierarchical_depth 6 -return_string]
report_power -hierarchical_depth 6 -file $OUT/power_stopped.rpt
lappend lines "stopped [grabnums $s]"

set fh [open $OUT/summary.txt w]
puts $fh "$A(TAG): case   {total_W dynamic_W static_W PS8_W lidar_block_W lidar_core_W}"
foreach l $lines { puts $fh $l; puts "POWERFS $A(TAG) $l" }
close $fh
puts "power_fullsystem: done -> $OUT/summary.txt"
