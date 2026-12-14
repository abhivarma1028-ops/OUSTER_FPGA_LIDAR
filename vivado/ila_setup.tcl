# =============================================================================
# ila_setup.tcl -- add one ILA to the KR260 lidar build (GUI project FPGA_LIDAR).
# NOT RUN YET. Lesson: docs/optimization/ila_debug.html
#
# Before: the probe signals carry (* mark_debug = "true" *) in the RTL (lesson step 2),
#         and synth_1 is done.
# Use:    Open Synthesized Design, then in the Tcl console:
#             source ~/lidar-fpga/vivado/ila_setup.tcl
#         File > Save Constraints (Vivado asks for a target XDC: make a NEW one, debug.xdc).
#         Run Implementation + Generate Bitstream. The .ltx (probes file) is written
#         next to the .bit.
#
# One ILA on pl_clk0 (aclk, 100 MHz). It is on the FREE clock on purpose: with LOW_POWER
# bit 2, the core clock stops; an ILA on the core clock would stop too and could not show
# the moment the clock goes off.
# Cost: 4096 samples x ~70 bits = about 8 BRAM36 (the K26 has 144), ~1.5k LUT.
# Every net is looked up with -quiet; a net that synthesis removed is reported as SKIPPED.
# =============================================================================
set lid [get_cells -quiet -hier -filter {NAME =~ *lidar_axi_wrap_0*/u_top && IS_PRIMITIVE == 0}]
if {![llength $lid]} { error "ila_setup: open the synthesized design of FPGA_LIDAR first (no lidar_axi_wrap_0/u_top)" }
set T [lindex $lid 0]
puts "ila_setup: lidar block = $T"
foreach c [get_debug_cores -quiet u_ila_lidar] { delete_debug_core $c }

# CHECK: the net name of the PS clock in the synthesized top (pl_clk0 after the BUFG_PS)
# the free 100 MHz clock: the PS output pl_clk0 (the lidar block's input pin is clk_in, not aclk)
set clk [get_nets -quiet -of [get_pins -quiet -hier -filter {NAME =~ */zynq_ultra_ps_e_0/pl_clk0}]]
if {[llength $clk] != 1} { error "ila_setup: pl_clk0 net not found (got: $clk)" }
puts "ila_setup: ILA clock = $clk"

create_debug_core u_ila_lidar ila
set c [get_debug_cores u_ila_lidar]
set_property C_DATA_DEPTH 4096 $c
set_property C_TRIGIN_EN false $c
set_property C_TRIGOUT_EN false $c
set_property C_INPUT_PIPE_STAGES 1 $c
set_property C_EN_STRG_QUAL true $c          ;# storage qualification: keep only the clocks you want
set_property C_ADV_TRIGGER true $c           ;# trigger state machine (lesson exercise 4)
set_property ALL_PROBE_SAME_MU_CNT 2 $c
set_property port_width 1 [get_debug_ports u_ila_lidar/clk]
connect_debug_port u_ila_lidar/clk $clk

proc probe {idx pat} {
    global T
    set nets [lsort -dictionary [get_nets -quiet "$T/$pat"]]
    if {![llength $nets]} { puts "ila_setup: SKIPPED $pat (not in the netlist: mark_debug missing?)"; return $idx }
    if {$idx > 0} { create_debug_port u_ila_lidar probe }
    set p [get_debug_ports u_ila_lidar/probe$idx]
    set_property port_width [llength $nets] $p
    connect_debug_port $p $nets
    puts [format "ila_setup: probe%-2d <- %-36s %3d bits" $idx $pat [llength $nets]]
    return [expr {$idx + 1}]
}

# probe list: (name in lidar_axi_top) -- what it shows
set i 0
foreach pat {
    in_tvalid in_tready in_tlast
    {u_core/u_parser/state[*]}
    u_core/u_parser/ev_pkt_ok u_core/u_parser/ev_crc_err u_core/u_parser/ev_len_err
    {u_core/u_xyz/vld[*]}
    pt_tvalid pt_tready pt_tlast
    cfg_enable cfg_clk_off core_idle st_clk_gated
    {g_cg.u_cg/idle_cnt[*]} g_cg.u_cg/ce
    irq
} { set i [probe $i $pat] }

# the debug hub needs a free-running clock too
set_property C_CLK_INPUT_FREQ_HZ 100000000 [get_debug_cores dbg_hub]
set_property C_ENABLE_CLK_DIVIDER false [get_debug_cores dbg_hub]
connect_debug_port dbg_hub/clk $clk
puts "ila_setup: $i probes. Now: File > Save Constraints (new file debug.xdc), then Run Implementation."
