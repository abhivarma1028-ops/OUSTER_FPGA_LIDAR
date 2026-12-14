# =============================================================================
# project_impl_sweep.tcl -- implementation strategy sweep INSIDE the GUI project,
# so every strategy appears as its own run in the Design Runs window (as in the HFT
# project's place_sweep.tcl, 2026-11-27).
#
# NOT RUN YET by the author. Run it yourself and report any Tcl error.
#
# Use: open the project FPGA_LIDAR in the Vivado GUI, then in the Tcl Console:
#     set SW_PIPE_DSP 1        ;# RTL version: 0 build 01, 1 A (registers in RTL), 2 B (DSP48E2 by hand)
#     set SW_CLK_MHZ  200      ;# PL clock of the full system for this sweep
#     source ~/lidar-fpga/vivado/project_impl_sweep.tcl
#
# What it does:
#   1. sets PIPE_DSP on the lidar block and the PL0 clock in the block design, saves it
#   0. repairs the project (top, constraints) if an out-of-context run changed it
#   2. creates runs impl_s1 .. impl_s7 under synth_1 (visible at once in Design Runs)
#   3. re-runs synthesis (synth_1) once with that RTL and clock
#   4. runs them to the end of routing (no bitstream), JOBS at a time
#   5. prints a table and writes vivado/results/project_sweep_p<PIPE>_<MHz>MHz.csv
#
# Warning: this CHANGES the project (block design parameters, synth_1, new runs).
# Build 01 (100 MHz, PIPE_DSP 0) is archived in vivado/results/build01_100MHz/ incl. the bitstream.
# Memory: one full implementation of this design peaked at about 5 GB; JOBS 2 fits the 17 GB VM.
# =============================================================================
if {![info exists SW_PIPE_DSP]} { set SW_PIPE_DSP 1 }
if {![info exists SW_CLK_MHZ]}  { set SW_CLK_MHZ 200 }
if {![info exists SW_JOBS]}     { set SW_JOBS 2 }
if {![info exists SW_SKIP_SYNTH]} { set SW_SKIP_SYNTH 0 }   ;# 1: keep the current synth_1

# name  description  place  phys_opt  route
set SW_RUNS {
    impl_s1 "Default"                 Default                Default             Default
    impl_s2 "Explore"                 Explore                Explore             Explore
    impl_s3 "ExtraTimingOpt"          ExtraTimingOpt         AggressiveExplore   AggressiveExplore
    impl_s4 "EarlyBlockPlacement"     EarlyBlockPlacement    Explore             Explore
    impl_s5 "AltSpreadLogic_high"     AltSpreadLogic_high    Explore             Explore
    impl_s6 "ExtraNetDelay_high"      ExtraNetDelay_high     AggressiveExplore   Explore
    impl_s7 "ExtraPostPlacementOpt"   ExtraPostPlacementOpt  AggressiveFanoutOpt Explore
}

# Make sure the FPGA_LIDAR project is the open project (not a checkpoint session).
set SW_XPR "~/lidar-fpga/FPGA_LIDAR/FPGA_LIDAR.xpr"
if {[llength [get_files -quiet -all lidar_ps.bd]] == 0} {
    puts "project_impl_sweep: lidar_ps.bd not in the open session; opening $SW_XPR"
    catch {close_design -quiet}
    catch {close_project -quiet}
    open_project $SW_XPR
}
# ---------------------------------------------------------------- 0. repair the project
# An earlier out-of-context run was sourced inside this project. In project mode its read_xdc,
# read_verilog and synth_design -top/-generic changed the project. Undo that here.
foreach f [get_files -quiet -of_objects [get_filesets constrs_1] *ooc_timing_used.xdc] {
    remove_files -fileset constrs_1 $f
    puts "  repair: removed constraint file $f"
}
if {[get_property generic [get_filesets sources_1]] ne ""} {
    set_property generic {} [get_filesets sources_1]
    puts "  repair: cleared the design generic (ENC_ROM is set on the block design cell instead)"
}
if {[get_property top [get_filesets sources_1]] ne "lidar_ps_wrapper"} {
    puts "  repair: top was [get_property top [get_filesets sources_1]], now lidar_ps_wrapper"
    set_property top lidar_ps_wrapper [get_filesets sources_1]
}
update_compile_order -fileset sources_1

set SW_RTL "~/lidar-fpga/rtl"
set SW_RES "~/lidar-fpga/vivado/results"
puts "project_impl_sweep: PIPE_DSP $SW_PIPE_DSP, PL0 $SW_CLK_MHZ MHz, jobs $SW_JOBS"

# ---------------------------------------------------------------- 1. block design settings
foreach f {dsp_mac_27x24.sv axis_skid.sv zone_monitor.sv lidar_clk_gate.sv} {
    if {[llength [get_files -quiet $f]] == 0} {
        add_files -norecurse "$SW_RTL/$f"
        set_property file_type SystemVerilog [get_files $f]
        puts "  added rtl/$f to the project"
    }
}
set bd [lindex [get_files -quiet -all lidar_ps.bd] 0]
if {$bd eq ""} { error "project_impl_sweep: lidar_ps.bd not found in [current_project]" }
puts "  block design: $bd"
open_bd_design $bd
# the lidar block was added before the PIPE_DSP parameter existed: refresh the module reference
catch {update_module_reference [get_ips -quiet *lidar_axi_wrap*]}
set cell [get_bd_cells -quiet lidar_axi_wrap_0]
if {$cell eq ""} { error "project_impl_sweep: block design cell lidar_axi_wrap_0 not found" }
set_property CONFIG.PIPE_DSP $SW_PIPE_DSP $cell
set_property CONFIG.ENC_ROM "$SW_RTL/enc_rom.mem" $cell
set_property CONFIG.PSU__CRL_APB__PL0_REF_CTRL__FREQMHZ $SW_CLK_MHZ [get_bd_cells zynq_ultra_ps_e_0]
validate_bd_design
save_bd_design
puts "  block design: PIPE_DSP [get_property CONFIG.PIPE_DSP $cell], PL0 [get_property CONFIG.FREQ_HZ [get_bd_pins zynq_ultra_ps_e_0/pl_clk0]] Hz"

# ---------------------------------------------------------------- 2. create all runs first (they show in Design Runs now)
if {!$SW_SKIP_SYNTH} { reset_run synth_1 }
set made {}
foreach {name desc place phys route} $SW_RUNS {
    if {[llength [get_runs -quiet $name]]} {
        reset_run $name
    } else {
        create_run $name -parent_run synth_1 -flow {Vivado Implementation 2025} -strategy {Vivado Implementation Defaults}
    }
    set R [get_runs $name]
    set_property STEPS.PLACE_DESIGN.ARGS.DIRECTIVE  $place $R
    set_property STEPS.PHYS_OPT_DESIGN.IS_ENABLED   true   $R
    set_property STEPS.PHYS_OPT_DESIGN.ARGS.DIRECTIVE $phys $R
    set_property STEPS.ROUTE_DESIGN.ARGS.DIRECTIVE  $route $R
    set_property DESCRIPTION "PIPE_DSP $SW_PIPE_DSP, $SW_CLK_MHZ MHz: place $place, phys_opt $phys, route $route" $R
    lappend made $name
    puts "  $name : place $place, phys_opt $phys, route $route"
}

# ---------------------------------------------------------------- 3. synthesis once
if {!$SW_SKIP_SYNTH} {
    generate_target all $bd
    launch_runs synth_1 -jobs $SW_JOBS
    wait_on_run synth_1
    if {[get_property PROGRESS [get_runs synth_1]] ne "100%"} { error "project_impl_sweep: synth_1 did not finish" }
    puts "  synth_1 done"
}

# ---------------------------------------------------------------- 4. run (no bitstream)
launch_runs $made -to_step route_design -jobs $SW_JOBS
foreach r $made { wait_on_run $r }

# ---------------------------------------------------------------- 5. table
set csv_path "$SW_RES/project_sweep_p${SW_PIPE_DSP}_${SW_CLK_MHZ}MHz.csv"
set csv [open $csv_path w]
puts $csv "run,place,phys_opt,route,status,WNS_ns,TNS_ns,WHS_ns,THS_ns"
puts [format "\n%-8s %-22s %-28s %8s %9s %8s %8s" run place status WNS TNS WHS THS]
foreach {name desc place phys route} $SW_RUNS {
    set R [get_runs $name]
    set row [list [get_property STATS.WNS $R] [get_property STATS.TNS $R] [get_property STATS.WHS $R] [get_property STATS.THS $R]]
    set st [get_property STATUS $R]
    puts [format "%-8s %-22s %-28s %8s %9s %8s %8s" $name $place [string range $st 0 27] {*}$row]
    puts $csv "$name,$place,$phys,$route,$st,[join $row ,]"
}
close $csv
puts "\nproject_impl_sweep: table saved to $csv_path"
puts "Screenshot the Design Runs window now (all impl_s* rows with WNS/TNS/WHS)."
