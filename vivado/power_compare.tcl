# =============================================================================
# power_compare.tcl -- LOW_POWER study: out-of-context build of lidar_axi_top for
# each low-power version, with the power report of each block.
#
# Run in a TERMINAL (non-project; it refuses to run inside an open project):
#   cd ~/Projects/lidar-fpga/vivado
#   systemd-run --user --scope -p MemoryHigh=12G -p MemoryMax=14G \
#     vivado -mode batch -source power_compare.tcl -log power_compare.log -journal power_compare.jou
#   optional: -tclargs CLK_NS=10.0 PIPE_DSP=1 OUT_SLICE=1 ONLY=lp0,lp7_popt SAIF=/path/core.saif
#
# Versions (rows):
#   lp0        LOW_POWER 0   build 10 logic                      no power_opt_design
#   lp0_popt   LOW_POWER 0                                       power_opt_design (Vivado's own gating)
#   lp3        LOW_POWER 3   data gating + BRAM read enable      no power_opt_design
#   lp7        LOW_POWER 7   + BUFGCE core clock gate            no power_opt_design
#   lp7_popt   LOW_POWER 7                                       power_opt_design
# Synthesis runs once per LOW_POWER value; the _popt rows reuse that synthesis.
#
# For each row, two power scenarios:
#   run    vectorless default activity (or the SAIF file, when given): data flows
#   sleep  CTRL.enable = 0: input valid held 0; with the clock gate, the BUFGCE CE held 0
# The numbers are Vivado ESTIMATES at the default toggle rates. The PL dynamic power of
# this block is tens of mW out of ~2.8 W for the whole board: expect mW differences.
#
# Output: results/power_compare/<row>/ (power_run.rpt, power_sleep.rpt, timing, utilization)
#         results/power_compare/summary.csv and summary.txt
# 100 MHz (the board clock) by default.
# =============================================================================
if {![catch {current_project} _p] && $_p ne "" && [file exists [file join [get_property DIRECTORY [current_project]] "$_p.xpr"]]} {
    error "power_compare.tcl is non-project. Run it in a terminal, not inside the open project $_p."
}

array set A {CLK_NS 10.0 PIPE_DSP 1 OUT_SLICE 1 ONLY all SAIF "" SAIF_STRIP tb_top JOBS 4}
foreach a $argv { if {[regexp {^(\w+)=(.*)$} $a -> k v]} { set A($k) $v } }

set PART xck26-sfvc784-2LV-c
set here [file dirname [file normalize [info script]]]
set LIDAR_DIR [file dirname $here]
set RTL "$LIDAR_DIR/rtl"
set OUT "$here/results/power_compare"
file mkdir $OUT
set_param general.maxThreads $A(JOBS)

#        row        LOW_POWER  power_opt_design
set ROWS {
    lp0        0  0
    lp0_popt   0  1
    lp3        3  0
    lp7        7  0
    lp7_popt   7  1
}

proc power_numbers {rpt_string} {
    # total on-chip, dynamic, static (W) from report_power -return_string
    set tot ""; set dyn ""; set sta ""
    regexp {Total On-Chip Power \(W\)\s*\|\s*([0-9.<]+)} $rpt_string -> tot
    regexp {Dynamic \(W\)\s*\|\s*([0-9.<]+)}             $rpt_string -> dyn
    regexp {Device Static \(W\)\s*\|\s*([0-9.<]+)}       $rpt_string -> sta
    return [list $tot $dyn $sta]
}

proc block_power {rpt_string inst} {
    # the "Dynamic Power" of one instance from the hierarchical table (by instance name)
    foreach line [split $rpt_string "\n"] {
        if {[regexp "^\\|\\s+${inst}\\s+\\|\\s+(\[0-9.<\]+)\\s+\\|" $line -> w]} { return $w }
    }
    return ""
}

set BLOCKS {u_core u_parser u_xyz u_csr u_zone}

proc reports {dir scen} {
    global BLOCKS
    report_power -hierarchical_depth 4 -file "$dir/power_$scen.rpt"
    set s [report_power -hierarchical_depth 4 -return_string]
    set r [power_numbers $s]
    foreach b $BLOCKS { lappend r [block_power $s $b] }
    return $r
}

set csv [open "$OUT/summary.csv" w]
puts $csv "row,LOW_POWER,power_opt,scenario,total_W,dynamic_W,static_W,[join $BLOCKS _W,]_W,WNS_ns,WHS_ns,LUT,FF,BRAM,DSP,BUFGCE"
set synth_done ""

foreach {row lp popt} $ROWS {
    if {$A(ONLY) ne "all" && [lsearch [split $A(ONLY) ,] $row] < 0} continue
    set dir "$OUT/$row"; file mkdir $dir
    puts "\n=== power_compare: $row (LOW_POWER $lp, power_opt_design $popt) ==="

    # ---- synthesis once per LOW_POWER value ----
    set sdcp "$OUT/synth_lp$lp.dcp"
    if {[lsearch $synth_done $lp] < 0} {
        close_project -quiet
        foreach f {crc64_w32 lidar_pkt_parser lidar_seq_mon lidar_link_wd xyz_engine dsp_mac_27x24 axis_skid lidar_core
                   lidar_csr lidar_in_ctrl pt_axis_pack zone_monitor lidar_clk_gate lidar_axi_top} {
            read_verilog -sv "$RTL/$f.sv"
        }
        set fh [open "$here/ooc_timing.xdc"]; set x [read $fh]; close $fh
        set fh [open "$OUT/clock.xdc" w]; puts $fh [string map [list @CLK_PERIOD@ $A(CLK_NS)] $x]; close $fh
        read_xdc "$OUT/clock.xdc"
        synth_design -top lidar_axi_top -part $PART -mode out_of_context \
            -generic ENC_ROM=\"$RTL/enc_rom.mem\" -generic PIPE_DSP=$A(PIPE_DSP) \
            -generic OUT_SLICE=$A(OUT_SLICE) -generic LOW_POWER=$lp
        write_checkpoint -force $sdcp
        lappend synth_done $lp
    }
    close_project -quiet
    open_checkpoint $sdcp

    # ---- implementation ----
    if {$lp & 4} {
        # 1. CLOCK_DELAY_GROUP of the two sibling BUFGCEs (free + gated)
        set cgo [get_pins -hier -filter {NAME =~ *u_cg/u_bufg_free/O || NAME =~ *u_cg/u_bufgce/O}]
        set_property CLOCK_DELAY_GROUP lidar_cg [get_nets -of $cgo]
        # 2. Model of the board build: the DMA and SmartConnect run on the same free clock tree (fclk).
        #    So the INPUT delays are referenced to a flip-flop clock pin on that tree (the leaf latency,
        #    ~2.8 ns, is then on both sides). Without this, every input path sees that latency as skew:
        #    3,272 false hold failures in the first lp7 run (WHS -1.918). The output delays stay as before:
        #    a reference pin there makes the output hold checks fail (tested on the lp7 checkpoint).
        set fpin [lindex [get_pins -of [get_cells -hier -filter {NAME =~ u_csr/* && REF_NAME =~ FD*}] -filter {REF_PIN_NAME == C}] 0]
        set ins  [filter [all_inputs] {NAME != aclk}]
        set_input_delay -clock aclk -reference_pin $fpin 1.0 $ins
        puts "power_compare: clock delay group + I/O delays referenced to $fpin"
    }
    opt_design
    if {$popt} { power_opt_design }
    place_design
    write_checkpoint -force "$dir/placed.dcp"
    report_design_analysis -congestion -file "$dir/congestion_placed.rpt"
    route_design
    write_checkpoint -force "$dir/routed.dcp"
    report_design_analysis -congestion -complexity -file "$dir/congestion_routed.rpt"
    report_timing -hold -max_paths 20 -nworst 1 -file "$dir/hold_paths.rpt"

    report_timing_summary -file "$dir/timing_summary.rpt"
    report_utilization -hierarchical -file "$dir/utilization_hier.rpt"
    if {$popt} { report_power_opt -file "$dir/power_opt.rpt" }
    report_clock_utilization -file "$dir/clock_utilization.rpt"
    set wns [get_property SLACK [get_timing_paths -max_paths 1 -setup]]
    set whs [get_property SLACK [get_timing_paths -max_paths 1 -hold]]
    set lut  [llength [get_cells -hier -filter {REF_NAME =~ LUT*}]]
    set ff   [llength [get_cells -hier -filter {REF_NAME =~ FD*}]]
    set bram [llength [get_cells -hier -filter {REF_NAME =~ RAMB*}]]
    set dsp  [llength [get_cells -hier -filter {REF_NAME == DSP48E2}]]
    # only OUR clock gate (Vivado also puts high fan-out enables on BUFGCEs: not counted)
    set bufg [get_cells -hier -quiet -filter {REF_NAME == BUFGCE && NAME =~ *u_cg/u_bufgce}]
    set nbufg [llength $bufg]
    set tail "$wns,$whs,$lut,$ff,$bram,$dsp,$nbufg"

    # ---- scenario "run": data flows ----
    if {$A(SAIF) ne ""} {
        # SAIF from uvm/ (tb_top/dut = lidar_core); instance renamed dut -> u_core in the SAIF, so strip tb_top
        read_saif -strip_path $A(SAIF_STRIP) $A(SAIF)
    }
    set r [reports $dir run]
    puts $csv "$row,$lp,$popt,run,[join $r ,],$tail"

    # ---- scenario "sleep": enable = 0, no packets. The core logic does not toggle.
    #      Without the clock gate the core clock still runs (clock tree + every flip-flop clock pin).
    #      With the clock gate, its BUFGCE CE is 0: the core clock tree stops too.
    reset_switching_activity -all
    set core_nets [get_nets -hier -quiet -filter {NAME =~ u_core/* && TYPE != GLOBAL_CLOCK}]
    set_switching_activity -toggle_rate 0 -static_probability 0 $core_nets
    set_switching_activity -toggle_rate 0 -static_probability 0 [get_ports s_axis_tvalid]
    if {$nbufg > 0} {
        # Vivado ignores switching activity on a clock net and on the BUFGCE CE net: only a timing
        # constant on CE stops the gated clock in the power model (tested on lp7, 2026-12-13).
        set_case_analysis 0 [get_pins -of $bufg -filter {REF_PIN_NAME == CE}]
    }
    set r [reports $dir sleep]
    puts $csv "$row,$lp,$popt,sleep,[join $r ,],$tail"
    reset_switching_activity -all
    flush $csv
    close_project -quiet
}
close $csv

# ---- text table ----
set fh [open "$OUT/summary.csv"]; set lines [split [string trim [read $fh]] "\n"]; close $fh
set t [open "$OUT/summary.txt" w]
puts $t [format "%-9s %-5s %-4s %-6s %-6s %-6s %-7s %-7s %-6s %-6s %-6s" row LP popt scen total dyn u_core u_xyz WNS LUT FF]
foreach l [lrange $lines 1 end] {
    set c [split $l ,]
    puts $t [format "%-9s %-5s %-4s %-6s %-6s %-6s %-7s %-7s %-6s %-6s %-6s" \
        [lindex $c 0] [lindex $c 1] [lindex $c 2] [lindex $c 3] [lindex $c 4] [lindex $c 5] \
        [lindex $c 7] [lindex $c 9] [lindex $c 12] [lindex $c 14] [lindex $c 15]]
}
close $t
puts "\npower_compare: done. Table: $OUT/summary.txt  (CSV: summary.csv)"
