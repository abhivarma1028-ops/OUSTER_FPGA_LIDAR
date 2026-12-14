# =============================================================================
# ooc_strategy_sweep.tcl -- implementation strategy sweep for the lidar block (out of context).
#
# NOT RUN YET by the author. Run it yourself and report any Tcl error.
#
# Synthesizes ONE RTL version once, then places and routes it with several directive sets,
# each from the same synthesized checkpoint, and writes one table row per strategy.
# Optionally applies a pblock file (from floorplan_view.tcl) before placement.
#
# Linux terminal (close other Vivado sessions first: one session peaked at 12.5 GB):
#   cd ~/lidar-fpga/vivado
#   ~/Xilinx/2025.2/Vivado/bin/vivado -mode batch -source ooc_strategy_sweep.tcl \
#       -tclargs PIPE_DSP=1 CLK_NS=5.0 PBLOCK=none
#
# Arguments (all optional, name=value):
#   PIPE_DSP  0 | 1 | 2          RTL version (default 1)
#   CLK_NS    clock period, ns   (default 5.0 = 200 MHz; use 4.0 for 250 MHz)
#   PBLOCK    none | <file.xdc>  pblock constraints to apply before placement (default none)
#   SYNTH     none | <synth.dcp> reuse this synthesized checkpoint instead of synthesizing again
#   OUT_SLICE 0 | 1              register slice on the output stream (folder name gets an 's')
#   ONLY      comma list of strategy names to run (default: all)
#
# Output: results/sweep_p<PIPE_DSP>_<clk>ns[_pb]/
#   summary.csv                     one row per strategy
#   <strategy>_timing.rpt, <strategy>_worst.rpt, <strategy>_util.rpt, <strategy>_routed.dcp
#
# Note: at about 2 % device use, results move by a few tenths of a ns between runs just
# from placement. A strategy only "wins" if it is clearly better than S0_default.
# =============================================================================

# ---------------------------------------------------------------- arguments
# Guard: this script is NON-PROJECT. Inside an open project, read_verilog/read_xdc/synth_design
# change the project itself (top module, constraints). That happened once (2026-12-09). Stop here.
if {![catch {current_project} _p] && $_p ne "" && [file exists [file join [get_property DIRECTORY [current_project]] "$_p.xpr"]]} {
    error "This script is non-project. Run it in a terminal (vivado -mode batch -source ...), not inside the open project $_p."
}

array unset A
array set A {PIPE_DSP 1 CLK_NS 5.0 PBLOCK none ONLY all SYNTH none OUT_SLICE 0}
foreach arg $argv {
    if {[regexp {^([A-Z_]+)=(.*)$} $arg -> k v]} { set A($k) $v }
}
set PART xck26-sfvc784-2LV-c
set here [file dirname [file normalize [info script]]]
set LIDAR_DIR [file dirname $here]
set RTL "$LIDAR_DIR/rtl"
set tag "sweep_p$A(PIPE_DSP)[expr {$A(OUT_SLICE) ? "s" : ""}]_[string map {. p} $A(CLK_NS)]ns"
if {$A(PBLOCK) ne "none"} { append tag "_[file rootname [file tail $A(PBLOCK)]]" }
set OUT "$here/results/$tag"
file mkdir $OUT
puts "sweep: PIPE_DSP $A(PIPE_DSP), clock $A(CLK_NS) ns, pblock $A(PBLOCK), output $OUT"

# ---------------------------------------------------------------- strategies
# name  opt_design  place_design  phys_opt_design  route_design
set strategies {
    S0_default        Default  Default                Default             Default
    S1_explore        Explore  Explore                Explore             Explore
    S2_extratiming    Explore  ExtraTimingOpt         AggressiveExplore   AggressiveExplore
    S3_earlyblock     Explore  EarlyBlockPlacement    Explore             Explore
    S4_spread         Explore  AltSpreadLogic_high    Explore             Explore
    S5_netdelay       Explore  ExtraNetDelay_high     AggressiveExplore   Explore
    S6_postplace      Explore  ExtraPostPlacementOpt  AggressiveFanoutOpt Explore
}

# ---------------------------------------------------------------- synthesize once
foreach f {crc64_w32 lidar_pkt_parser lidar_seq_mon lidar_link_wd xyz_engine dsp_mac_27x24 axis_skid lidar_core
           lidar_csr lidar_in_ctrl pt_axis_pack zone_monitor lidar_clk_gate lidar_axi_top} {
    read_verilog -sv "$RTL/$f.sv"
}
set fh [open "$here/ooc_timing.xdc"]; set x [read $fh]; close $fh
set fh [open "$OUT/clock.xdc" w]; puts $fh [string map [list @CLK_PERIOD@ $A(CLK_NS)] $x]; close $fh
read_xdc "$OUT/clock.xdc"
if {$A(SYNTH) ne "none" && [file exists $A(SYNTH)]} {
    # reuse a synthesized checkpoint (same RTL, same clock): saves about 3.5 min per sweep
    file copy -force $A(SYNTH) "$OUT/synth.dcp"
    puts "sweep: reusing synthesis $A(SYNTH)"
} else {
set t0 [clock seconds]
synth_design -top lidar_axi_top -part $PART -mode out_of_context \
    -generic ENC_ROM=\"$RTL/enc_rom.mem\" -generic PIPE_DSP=$A(PIPE_DSP) -generic OUT_SLICE=$A(OUT_SLICE)
write_checkpoint -force "$OUT/synth.dcp"
puts "sweep: synthesis done in [expr {[clock seconds] - $t0}] s"
close_design
}

# ---------------------------------------------------------------- one run per strategy
set csv [open "$OUT/summary.csv" w]
puts $csv "strategy,opt,place,phys_opt,route,wns_ns,tns_ns,whs_ns,ths_ns,worst_from,worst_to,lut,ff,dsp,runtime_s,status"
foreach {name o p ph r} $strategies {
    if {$A(ONLY) ne "all" && [lsearch [split $A(ONLY) ,] $name] < 0} { continue }
    puts "sweep: ---- $name (opt $o, place $p, phys_opt $ph, route $r)"
    set t0 [clock seconds]
    set status ok
    open_checkpoint "$OUT/synth.dcp"
    if {$A(PBLOCK) ne "none"} { read_xdc $A(PBLOCK) }
    if {[catch {
        opt_design      -directive $o
        place_design    -directive $p
        phys_opt_design -directive $ph
        route_design    -directive $r
    } err]} {
        set status "error: [string map {, ; \n " "} $err]"
        puts "sweep: $name FAILED: $err"
    }
    set wns NA; set tns NA; set whs NA; set ths NA; set from NA; set to NA
    if {$status eq "ok"} {
        set sp [lindex [get_timing_paths -setup -max_paths 1 -nworst 1] 0]
        set hp [lindex [get_timing_paths -hold  -max_paths 1 -nworst 1] 0]
        set wns [get_property SLACK $sp]
        set whs [get_property SLACK $hp]
        set from [get_property STARTPOINT_PIN $sp]
        set to   [get_property ENDPOINT_PIN $sp]
        set tns 0.0; set ths 0.0
        foreach q [get_timing_paths -setup -max_paths 10000 -nworst 1 -slack_lesser_than 0] { set tns [expr {$tns + [get_property SLACK $q]}] }
        foreach q [get_timing_paths -hold  -max_paths 10000 -nworst 1 -slack_lesser_than 0] { set ths [expr {$ths + [get_property SLACK $q]}] }
        report_timing_summary -max_paths 10 -file "$OUT/${name}_timing.rpt"
        report_timing -max_paths 20 -nworst 1 -sort_by slack -path_type summary -file "$OUT/${name}_worst.rpt"
        report_utilization -hierarchical -file "$OUT/${name}_util.rpt"
        write_checkpoint -force "$OUT/${name}_routed.dcp"
    }
    set lut [llength [get_cells -hier -quiet -filter {REF_NAME =~ LUT*}]]
    set ff  [llength [get_cells -hier -quiet -filter {REF_NAME =~ FD*}]]
    set dsp [llength [get_cells -hier -quiet -filter {REF_NAME =~ DSP*}]]
    set rt  [expr {[clock seconds] - $t0}]
    puts $csv "$name,$o,$p,$ph,$r,$wns,$tns,$whs,$ths,$from,$to,$lut,$ff,$dsp,$rt,$status"
    flush $csv
    puts "sweep: $name  WNS $wns  WHS $whs  ($rt s)"
    close_design
}
close $csv
puts "sweep: done. Table: $OUT/summary.csv"
