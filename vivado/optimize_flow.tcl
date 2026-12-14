# =============================================================================
# optimize_flow.tcl -- the whole placement-optimization flow in ONE Vivado session.
#
# NOT RUN YET by the author. Run it yourself and report any Tcl error.
#
#   1. open the 200 MHz checkpoint of one version, colour its blocks, measure placement,
#      write the pblock proposal                                  (floorplan_view.tcl)
#   2. strategy sweep WITHOUT pblocks: 7 directive sets             (ooc_strategy_sweep.tcl)
#   3. strategy sweep WITH the pblocks from step 1
#   4. print one comparison table, pick the best run (highest WNS)
#   5. open the best routed design, colour it again, open the timing panels
#
# Linux terminal (close other Vivado windows first; one session peaked at 12.5 GB):
#   cd ~/lidar-fpga/vivado
#   ~/Xilinx/2025.2/Vivado/bin/vivado -mode gui -source optimize_flow.tcl -tclargs VER=dsp CLK_NS=5.0
#
# Arguments (optional, name=value):
#   VER      base | dsp | prim       RTL version: PIPE_DSP 0 | 1 | 2   (default dsp)
#   CLK_NS   clock period for the sweeps, ns (default 5.0; 4.0 = 250 MHz, a harder test)
#   ONLY     comma list of strategies, e.g. S0_default,S3_earlyblock (default all 7)
#   PB       1 = also run step 3 with pblocks (default 1)
#
# Time: about 14 place-and-route runs. Expect 1 to 2.5 hours. The window does not respond
# while a run is going; progress is printed in the Tcl Console and in vivado.log.
# =============================================================================
array set F {VER dsp CLK_NS 5.0 ONLY all PB 1}
foreach arg $argv { if {[regexp {^([A-Z_]+)=(.*)$} $arg -> k v]} { set F($k) $v } }
set FLOW_HERE [file dirname [file normalize [info script]]]
set FLOW_PIPE [dict get {base 0 dsp 1 prim 2} $F(VER)]
set FLOW_T0 [clock seconds]
proc flow_msg {m} { puts "\n================ optimize_flow: $m  ([clock format [clock seconds] -format %H:%M:%S])" }

# ---------------------------------------------------------------- 1. colour + floorplan
flow_msg "1/5 floorplan of version $F(VER)"
open_checkpoint "$FLOW_HERE/results/ooc_200MHz_pr_$F(VER)/ooc_lidar_axi_top.dcp"
set FP_OUT "$FLOW_HERE/results/floorplan_$F(VER)"
set FP_MARGIN 2
set FP_APPLY 0
source "$FLOW_HERE/floorplan_view.tcl"
set FLOW_PB "$FP_OUT/pblock_proposal.xdc"
close_design

# ---------------------------------------------------------------- 2. sweep without pblocks
flow_msg "2/5 strategy sweep without pblocks"
set argv [list PIPE_DSP=$FLOW_PIPE CLK_NS=$F(CLK_NS) PBLOCK=none ONLY=$F(ONLY)]
source "$FLOW_HERE/ooc_strategy_sweep.tcl"
set FLOW_DIRS [list $OUT]

# ---------------------------------------------------------------- 3. sweep with pblocks
if {$F(PB)} {
    flow_msg "3/5 strategy sweep with pblocks ($FLOW_PB)"
    set argv [list PIPE_DSP=$FLOW_PIPE CLK_NS=$F(CLK_NS) PBLOCK=$FLOW_PB ONLY=$F(ONLY)]
    source "$FLOW_HERE/ooc_strategy_sweep.tcl"
    lappend FLOW_DIRS $OUT
}

# ---------------------------------------------------------------- 4. comparison table
flow_msg "4/5 comparison"
set best_wns -1e9; set best_dcp ""; set best_name ""
set tab [open "$FLOW_HERE/results/optimize_flow_$F(VER)_[string map {. p} $F(CLK_NS)]ns.txt" w]
set line [format "%-24s %-20s %8s %8s %8s %6s %6s  %s" run place WNS TNS WHS LUT FF status]
puts $line; puts $tab $line
foreach d $FLOW_DIRS {
    set fh [open "$d/summary.csv"]; gets $fh
    while {[gets $fh row] >= 0} {
        set c [split $row ,]
        lassign $c name o p ph r wns tns whs ths from to lut ff dsp rt status
        set run "[file tail $d]:$name"
        set line [format "%-24s %-20s %8s %8s %8s %6s %6s  %s" [string range $run end-23 end] $p $wns $tns $whs $lut $ff $status]
        puts $line; puts $tab $line
        if {$status eq "ok" && [string is double -strict $wns] && $wns > $best_wns} {
            set best_wns $wns; set best_dcp "$d/${name}_routed.dcp"; set best_name $run
        }
    }
    close $fh
}
puts $tab "best: $best_name  WNS $best_wns"
close $tab
puts "best: $best_name  WNS $best_wns ns"

# ---------------------------------------------------------------- 5. open the best result
if {$best_dcp ne "" && [file exists $best_dcp]} {
    flow_msg "5/5 opening the best run: $best_name"
    open_checkpoint $best_dcp
    set FP_OUT "$FLOW_HERE/results/floorplan_best_$F(VER)"
    source "$FLOW_HERE/floorplan_view.tcl"
    catch {report_timing_summary -name timing_best}
    catch {report_timing -max_paths 20 -nworst 1 -name worst20_best}
    catch {report_utilization -hierarchical -name util_best}
}
flow_msg "done in [expr {([clock seconds] - $FLOW_T0) / 60}] min. Table: results/optimize_flow_$F(VER)_[string map {. p} $F(CLK_NS)]ns.txt"
