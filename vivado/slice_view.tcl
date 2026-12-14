# \
echo ">>> slice_view.tcl is a VIVADO Tcl script. Type the source command in the Vivado window, in the Tcl Console box at the bottom (\"Type a Tcl command here\"), NOT in bash."; return 2>/dev/null || exit 1
# slice_view.tcl - show the register slice (OUT_SLICE = 1) in the Vivado GUI.
# Use in the VIVADO Tcl console (not bash). Vivado started with no project:
#   source ~/lidar-fpga/vivado/slice_view.tcl
# Uses the slice design already open (ld_open), else opens the best 250 MHz slice run (pb5 + S3, WNS +0.641 ns), colours the slice,
# marks the m_axis_tready net, prints its fan-out, and opens a schematic.
set R ~/lidar-fpga/vivado/results
if {![info exists SV_DCP]} { set SV_DCP $R/sweep_p1s_4p0ns_pb5_parser_xyz/S3_earlyblock_routed.dcp }
if {[llength [get_projects -quiet]]} { puts "ERROR: close the project first (File > Close Project)"; return }
# a design already open (e.g. from ld_open)? use it. Else open the best 250 MHz slice run.
if {[llength [get_designs -quiet]] && [llength [get_cells -quiet u_core/g_slice.u_out_slice]]} {
    set SV_DCP "(the design already open)"
} else {
    foreach d [get_designs -quiet] { close_design -quiet }
    open_checkpoint $SV_DCP
}
catch {start_gui}

set slice [get_cells -quiet u_core/g_slice.u_out_slice]
if {![llength $slice]} { puts "ERROR: no slice in this design (OUT_SLICE = 0?)"; return }
set sl_leaf [get_cells -hier -filter "NAME =~ u_core/g_slice.u_out_slice/* && IS_PRIMITIVE"]
set ff_main [filter $sl_leaf {REF_NAME =~ FD* && NAME =~ *m_data*}]
set ff_skid [filter $sl_leaf {REF_NAME =~ FD* && NAME =~ *skid_data*}]

unhighlight_objects ; unmark_objects
highlight_objects -rgb {255 140 0}  $ff_main          ;# orange: main (output) register
highlight_objects -rgb {255 0 255}  $ff_skid          ;# magenta: spare (skid) register
highlight_objects -rgb {255 140 0}  $slice            ;# Netlist icon of the slice
highlight_objects -rgb {0 170 255}  [get_cells u_core/u_xyz]
highlight_objects -rgb {220 40 40}  [get_cells u_core/u_parser]

set rdy  [get_nets m_axis_tready]
set loads [get_pins -leaf -of $rdy -filter {DIRECTION == IN}]
highlight_objects -rgb {0 255 0} $rdy                 ;# green: the ready wire from the DMA
select_objects $rdy

# the ready the rest of the design sees now: s_ready of the slice (a flip-flop output)
set sr [get_nets -quiet -of [get_pins -quiet u_core/g_slice.u_out_slice/s_ready]]

puts ""
puts "================ REGISTER SLICE ================"
puts "  design              : $SV_DCP"
puts "  slice cells         : [llength $sl_leaf]  (main reg [llength $ff_main] FF, skid reg [llength $ff_skid] FF)"
puts "  m_axis_tready loads : [llength $loads]   (was 1,106 without the slice)"
if {[llength $sr]} { puts "  slice s_ready loads : [llength [get_pins -leaf -of $sr -filter {DIRECTION == IN}]]  (driven by a flip-flop now)" }
puts "  colours: orange main reg, magenta skid reg, green m_axis_tready, blue XYZ engine, red parser"
puts ""
puts "  worst path that starts at m_axis_tready:"
report_timing -from [get_ports m_axis_tready] -max_paths 1 -nworst 1 -name slice_tready
puts "  (Timing tab 'slice_tready' shows it; compare 82.7 % wire delay before)"
show_schematic $slice
puts "  Schematic opened. Device window: see the coloured cells."
