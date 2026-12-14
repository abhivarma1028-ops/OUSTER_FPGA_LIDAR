# \
echo ">>> bd_lowpower7.tcl is a VIVADO Tcl script. Open the project in Vivado (vivado ~/lidar-fpga/FPGA_LIDAR/FPGA_LIDAR.xpr), then type in its Tcl Console: source ~/lidar-fpga/vivado/bd_lowpower7.tcl"; return 2>/dev/null || exit 1
# bd_lowpower7.tcl -- switch the GUI project FPGA_LIDAR to LOW_POWER 7 (build 11).
# Run in the Vivado Tcl console with the project open (NOT in batch, NOT in another project):
#     source ~/lidar-fpga/vivado/bd_lowpower7.tcl
# What it does:
#   1. adds rtl/lidar_clk_gate.sv (sources) and vivado/lidar_clk_gate.xdc (constraints, CLOCK_DELAY_GROUP)
#   2. refreshes the lidar module reference (new ports: fclk; new parameter: LOW_POWER) and sets LOW_POWER 7
#   3. moves every AXI clock pin (PS AXI ports, DMA, both SmartConnects, reset block) from pl_clk0 to the
#      lidar block's fclk. pl_clk0 then drives only lidar clk_in (the wrapper's clock input). So the whole AXI system and the gated core
#      clock come from two matched sibling BUFGCEs.
#   4. validates and saves. Then: Generate Output Products (OOC per IP), Run Synthesis/Implementation/Bitstream.
# Build 10 (before) is archived in vivado/results/build10_100MHz/ (routed dcp, bit, reports).
set R ~/lidar-fpga
# Open FPGA_LIDAR if another design (e.g. a power_compare checkpoint) is open in this window
if {[catch {current_project} p] || $p ne "FPGA_LIDAR"} {
    if {![catch {current_project}]} { puts "bd_lowpower7: closing '$p' (read-only checkpoint view)"; close_project }
    open_project $R/FPGA_LIDAR/FPGA_LIDAR.xpr
}
if {[current_project] ne "FPGA_LIDAR"} { error "bd_lowpower7: could not open FPGA_LIDAR" }
puts "bd_lowpower7: project [current_project], top [get_property top [current_fileset]]"

if {![llength [get_files -quiet */lidar_clk_gate.sv]]} { add_files -norecurse $R/rtl/lidar_clk_gate.sv }
if {![llength [get_files -quiet */lidar_clk_gate.xdc]]} { add_files -fileset constrs_1 -norecurse $R/vivado/lidar_clk_gate.xdc }
update_compile_order -fileset sources_1

open_bd_design [get_files lidar_ps.bd]
set cell [get_bd_cells lidar_axi_wrap_0]
update_module_reference [get_ips -filter {NAME =~ *lidar_axi_wrap_0*}]
set cell [get_bd_cells lidar_axi_wrap_0]
set_property CONFIG.LOW_POWER 7 $cell
puts "bd_lowpower7: PIPE_DSP [get_property CONFIG.PIPE_DSP $cell]  OUT_SLICE [get_property CONFIG.OUT_SLICE $cell]  LOW_POWER [get_property CONFIG.LOW_POWER $cell]"
if {[llength [get_bd_pins -quiet lidar_axi_wrap_0/fclk]] == 0} { error "bd_lowpower7: no fclk pin: the module refresh did not pick up rtl/lidar_axi_wrap.v" }

if {[llength [get_bd_pins -quiet lidar_axi_wrap_0/clk_in]] == 0} { error "bd_lowpower7: no clk_in pin: the module refresh did not pick up rtl/lidar_axi_wrap.v" }

# Safe to run again: it works on the original design and on a half-changed one (an earlier run
# that stopped at validate). pl_clk0 must end up driving ONLY lidar clk_in; every other clock pin
# goes to lidar fclk.
set clknet [get_bd_nets -of [get_bd_pins zynq_ultra_ps_e_0/pl_clk0]]
set moved {}
foreach p [get_bd_pins -of $clknet] {
    set full [string trimleft [get_property PATH $p] /]
    if {$full eq "zynq_ultra_ps_e_0/pl_clk0" || $full eq "lidar_axi_wrap_0/clk_in"} continue
    disconnect_bd_net $clknet $p
    lappend moved $p
}
if {[llength [get_bd_nets -quiet -of [get_bd_pins lidar_axi_wrap_0/clk_in]]] == 0} {
    connect_bd_net -net $clknet [get_bd_pins lidar_axi_wrap_0/clk_in]
}
set fnet [get_bd_nets -quiet -of [get_bd_pins lidar_axi_wrap_0/fclk]]
if {[llength $moved]} {
    if {[llength $fnet]} { connect_bd_net -net $fnet {*}$moved } else { connect_bd_net [get_bd_pins lidar_axi_wrap_0/fclk] {*}$moved }
}
set fnet [get_bd_nets -quiet -of [get_bd_pins lidar_axi_wrap_0/fclk]]
puts "bd_lowpower7: pl_clk0 drives: [get_bd_pins -of $clknet]"
puts "bd_lowpower7: fclk drives:    [get_bd_pins -of $fnet]"
validate_bd_design
save_bd_design
puts "bd_lowpower7: done. Next: Generate Output Products, then Generate Bitstream (synth -jobs 2..4)."
