# Power of the already-routed versions with the 100 MHz SAIF files (no rebuild).
# vivado -mode batch -source power_from_saif.tcl
set here [file dirname [file normalize [info script]]]
set R "$here/../results/power_saif"
set out [open "$here/v100/power_summary.csv" w]
puts $out "case,row,total_W,dynamic_W,static_W,u_core_W,matched,confidence"
foreach row {lp0 lp3 lp7} {
    regexp {lp(\d)} $row -> lp
    open_checkpoint "$R/$row/routed.dcp"
    foreach case {fl rt} {
        reset_switching_activity -all
        read_saif -strip_path tb_top "$here/v100/${case}_lp$lp.saif"
        set f "$here/v100/power_${case}_$row.rpt"
        report_power -hierarchical_depth 3 -file $f
        set fh [open $f]; set t [read $fh]; close $fh
        regexp {Total On-Chip Power \(W\)\s*\|\s*([0-9.]+)} $t -> tot
        regexp {\| Dynamic \(W\)\s*\|\s*([0-9.]+)} $t -> dyn
        regexp {Device Static \(W\)\s*\|\s*([0-9.]+)} $t -> sta
        set core ""; regexp {\n\|\s+u_core\s+\|\s*([0-9.<]+)} $t -> core
        set m ""; regexp {Design Nets Matched\s*\|\s*([^|]+)\|} $t -> m
        set c ""; regexp {Confidence Level\s*\|\s*(\w+)} $t -> c
        puts $out "$case,$row,$tot,$dyn,$sta,$core,[string trim $m],$c"; flush $out
    }
    close_design
}
close $out
puts "power_from_saif: done -> $here/v100/power_summary.csv"
