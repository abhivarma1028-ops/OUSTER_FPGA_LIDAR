# =============================================================================
# floorplan_sweep.tcl -- floorplanning (pblock) variants x implementation strategies, unattended.
#
# NOT RUN YET by the author. Run it yourself and report any Tcl error.
#
# For each pblock variant below, all 7 implementation strategies of ooc_strategy_sweep.tcl run on
# the SAME synthesized netlist (synthesis runs once, then is reused). At the end one table compares
# every variant and strategy.
#
#   none                  no pblocks (reference)
#   pb1_per_block.xdc     one pblock per block (the earlier proposal)
#   pb2_one_region.xdc    one pblock around the whole lidar block
#   pb3_xyz_only.xdc      only the XYZ engine fenced next to its DSPs
#   pb4_parser_compact    only the parser pulled down next to the XYZ engine
#   pb5_parser_xyz        pb3 + pb4
#
# Linux terminal, NO other Vivado open (batch mode, no window):
#   cd ~/lidar-fpga/vivado
#   ~/Xilinx/2025.2/Vivado/bin/vivado -mode batch -source floorplan_sweep.tcl \
#       -log floorplan_sweep.log -journal floorplan_sweep.jou -tclargs PIPE_DSP=1 CLK_NS=4.0
#
# Arguments: PIPE_DSP (default 1), CLK_NS (default 4.0 = 250 MHz), ONLY (strategies, default all), OUT_SLICE (0/1),
#            VARIANTS (comma list of variant names, default all six)
# Time: 6 variants x 7 strategies = 42 place-and-route runs, about 2.5-3 min each in batch mode:
#       roughly 2 to 2.5 hours. Progress: tail -f floorplan_sweep.log | grep -E "sweep:|floorplan_sweep:"
# Output: results/floorplan_sweep_p<P>_<clk>ns.txt, and one folder per variant: results/sweep_p<P>_<clk>ns_<variant>/
# =============================================================================
array set FS {PIPE_DSP 1 CLK_NS 4.0 ONLY all VARIANTS all OUT_SLICE 0}
foreach arg $argv { if {[regexp {^([A-Z_]+)=(.*)$} $arg -> k v]} { set FS($k) $v } }
set FS_HERE [file dirname [file normalize [info script]]]
set FS_T0 [clock seconds]
set FS_ALL {none pb1_per_block pb2_one_region pb3_xyz_only pb4_parser_compact pb5_parser_xyz}
set FS_VARS [expr {$FS(VARIANTS) eq "all" ? $FS_ALL : [split $FS(VARIANTS) ,]}]
proc fs_msg {m} { puts "\n######## floorplan_sweep: $m  ([clock format [clock seconds] -format %H:%M:%S])" }

set FS_SYNTH none
set FS_DIRS {}
foreach fs_v $FS_VARS {
    set pb [expr {$fs_v eq "none" ? "none" : "$FS_HERE/pblocks/$fs_v.xdc"}]
    if {$pb ne "none" && ![file exists $pb]} { puts "floorplan_sweep: skip $fs_v (no file $pb)"; continue }
    fs_msg "variant $fs_v (pblock $pb)"
    set argv [list PIPE_DSP=$FS(PIPE_DSP) CLK_NS=$FS(CLK_NS) PBLOCK=$pb ONLY=$FS(ONLY) SYNTH=$FS_SYNTH OUT_SLICE=$FS(OUT_SLICE)]
    if {[catch {source "$FS_HERE/ooc_strategy_sweep.tcl"} err]} {
        puts "floorplan_sweep: variant $fs_v FAILED: $err"
        catch {close_design}
        continue
    }
    lappend FS_DIRS [list $fs_v $OUT]   ;# (the sourced sweep overwrites $v, so use fs_v)
    if {$FS_SYNTH eq "none" && [file exists "$OUT/synth.dcp"]} { set FS_SYNTH "$OUT/synth.dcp" }
}

# ---------------------------------------------------------------- one table for everything
set tag "p$FS(PIPE_DSP)[expr {$FS(OUT_SLICE) ? "s" : ""}]_[string map {. p} $FS(CLK_NS)]ns"
set tf "$FS_HERE/results/floorplan_sweep_$tag.txt"
set fh [open $tf w]
set hdr [format "%-20s %-14s %-22s %8s %10s %8s  %s" variant strategy place WNS TNS WHS status]
puts $hdr; puts $fh $hdr
set best_w -1e9; set best ""
foreach e $FS_DIRS {
    lassign $e v d
    if {![file exists "$d/summary.csv"]} { continue }
    set c [open "$d/summary.csv"]; gets $c
    while {[gets $c row] >= 0} {
        lassign [split $row ,] name o p ph r wns tns whs ths from to lut ff dsp rt st
        set line [format "%-20s %-14s %-22s %8s %10s %8s  %s" $v $name $p $wns $tns $whs $st]
        puts $line; puts $fh $line
        if {[string is double -strict $wns] && $wns > $best_w} { set best_w $wns; set best "$v / $name" }
    }
    close $c
    puts $fh ""
}
puts $fh "best: $best  WNS $best_w ns"
close $fh
fs_msg "done in [expr {([clock seconds] - $FS_T0) / 60}] min. best: $best (WNS $best_w). Table: $tf"
