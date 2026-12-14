# \
echo ">>> designs.tcl is a VIVADO Tcl script. Type the source command in the Vivado window, in the Tcl Console box at the bottom (\"Type a Tcl command here\"), NOT in bash."; return 2>/dev/null || exit 1
# =============================================================================
# designs.tcl -- list and open every implemented (routed) design of the lidar project.
#
# NOT RUN YET by the author. Run it yourself and report any Tcl error.
#
# Use in the Vivado Tcl Console (any mode):
#   source ~/lidar-fpga/vivado/designs.tcl
#   ld_list                 numbered list of all routed designs, with their stored WNS
#   ld_list p1s             only the register-slice runs (p1s_4p0ns = 250 MHz, p1s_3p333ns = 300 MHz)
#   ld_open 5               close the open design, open number 5, colour the blocks, open timing panels
#   ld_open 5 nocolour      the same without colours
#   ld_table                write results/all_designs.txt (the list as a table file)
#
# Or start Vivado with the list printed:
#   ~/Xilinx/2025.2/Vivado/bin/vivado -mode gui -source ~/lidar-fpga/vivado/designs.tcl
#
# Only ONE design is open at a time: each checkpoint needs 2-4 GB, and Vivado peaked at
# 16.2 GB on this 17 GB machine during the sweep.
# =============================================================================
set LD_HERE [file dirname [file normalize [info script]]]
set LD_RES  "$LD_HERE/results"
set LD_PROJ "[file dirname $LD_HERE]/FPGA_LIDAR/FPGA_LIDAR.runs/impl_1"

proc ld_wns_from_rpt {rpt} {
    # WNS from the "Design Timing Summary" table of a report_timing_summary file
    if {![file exists $rpt]} { return "-" }
    set fh [open $rpt]; set t [read $fh]; close $fh
    # (Tcl regexp: a non-greedy first quantifier makes the whole pattern non-greedy, so use [^\n]*)
    if {[regexp {WNS\(ns\)[^\n]*\n[ \t-]+\n\s+(-?[0-9]+\.[0-9]+)} $t -> w]} { return $w }
    return "-"
}

proc ld_collect {} {
    # returns a list of {name dcp wns description}
    global LD_RES LD_PROJ
    set out {}
    # build 01: the full system at 100 MHz, from the GUI project
    set d "$LD_PROJ/lidar_ps_wrapper_routed.dcp"
    if {[file exists $d]} {
        lappend out [list build01_system_100MHz $d [ld_wns_from_rpt "$LD_PROJ/lidar_ps_wrapper_timing_summary_routed.rpt"] \
            "full system (PS + DMA + lidar), PIPE_DSP 0, 100 MHz"]
    }
    # the three OOC versions at 200 MHz
    foreach {v txt} {base "PIPE_DSP 0 (build 01 RTL)" dsp "PIPE_DSP 1 (A: registers in RTL)" prim "PIPE_DSP 2 (B: DSP48E2 by hand)"} {
        set d "$LD_RES/ooc_200MHz_pr_$v/ooc_lidar_axi_top.dcp"
        if {[file exists $d]} {
            lappend out [list ooc_200MHz_$v $d [ld_wns_from_rpt "$LD_RES/ooc_200MHz_pr_$v/ooc_timing_summary.rpt"] \
                "lidar block alone, $txt, 200 MHz, default strategy"]
        }
    }
    # every strategy-sweep run (sweep_p<PIPE_DSP>_<clk>ns[_pb])
    foreach dir [lsort [glob -nocomplain -type d "$LD_RES/sweep_*"]] {
        set csv "$dir/summary.csv"
        set wns [dict create]
        if {[file exists $csv]} {
            set fh [open $csv]; gets $fh
            while {[gets $fh row] >= 0} {
                set c [split $row ,]
                dict set wns [lindex $c 0] [list [lindex $c 5] [lindex $c 2]]
            }
            close $fh
        }
        foreach d [lsort [glob -nocomplain "$dir/*_routed.dcp"]] {
            set s [string map {_routed.dcp ""} [file tail $d]]
            set w "-"; set place ""
            if {[dict exists $wns $s]} { lassign [dict get $wns $s] w place }
            lappend out [list "[file tail $dir]:$s" $d $w "place_design -directive $place"]
        }
    }
    return $out
}

proc ld_list {{filter ""}} {
    # ld_list p1s  -> only names that contain "p1s" (the numbers stay the ld_open numbers)
    set i 0
    puts [format "\n %3s  %-44s %8s  %s" # design "WNS ns" description]
    foreach e [ld_collect] {
        incr i
        lassign $e name dcp wns txt
        if {$filter ne "" && [string first $filter $name] < 0} { continue }
        puts [format " %3d  %-44s %8s  %s" $i $name $wns $txt]
    }
    puts " Open one with: ld_open <number>\n"
}

proc ld_table {} {
    global LD_RES
    set f "$LD_RES/all_designs.txt"
    set fh [open $f w]
    set i 0
    puts $fh [format "%3s  %-34s %8s  %-60s %s" # design "WNS ns" description checkpoint]
    foreach e [ld_collect] {
        incr i
        lassign $e name dcp wns txt
        puts $fh [format "%3d  %-34s %8s  %-60s %s" $i $name $wns $txt $dcp]
    }
    close $fh
    puts "ld_table: written $f"
}

proc ld_open {n {mode colour}} {
    global LD_HERE
    set all [ld_collect]
    if {$n < 1 || $n > [llength $all]} { error "ld_open: number 1..[llength $all]" }
    lassign [lindex $all [expr {$n - 1}]] name dcp wns txt
    # one design at a time (memory)
    foreach d [get_designs -quiet] { close_design -quiet }
    puts "ld_open: $name  ($txt)"
    open_checkpoint $dcp
    if {$mode eq "colour"} {
        set ::FP_OUT "$LD_HERE/results/floorplan_view_[string map {: _} $name]"
        set ::FP_APPLY 0
        uplevel #0 [list source "$LD_HERE/floorplan_view.tcl"]
    }
    catch {report_timing_summary -name "timing_$n"}
    catch {report_timing -max_paths 20 -nworst 1 -name "worst20_$n"}
    catch {report_utilization -hierarchical -name "util_$n"}
    puts "ld_open: open. Stored WNS $wns ns. Panels: timing_$n, worst20_$n, util_$n"
}

ld_list
