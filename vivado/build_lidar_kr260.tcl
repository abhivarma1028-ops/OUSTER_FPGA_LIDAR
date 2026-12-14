# =============================================================================
# build_lidar_kr260.tcl -- lidar_axi_top + AXI DMA on the Kria KR260 (PS block design)
#
# Written 2026-12-09. The board builds used the GUI project instead (see docs/kr260_board_flow.md).
# Lines marked "# CHECK:" use a property or command that was not confirmed in 2025.2.
# RUN-BOOK: docs/kr260_runbook.md (you run every Vivado step in the GUI).
#
# From the Vivado GUI Tcl Console (like the HFT script):
#     set PROJ_ROOT /path/with/space      ;# optional, default below
#     set CLK_MHZ   100                   ;# optional
#     set USE_ILA   0                     ;# optional, 1 = system ILA on both streams
#     set RUN_SYNTH 0                     ;# optional, 1 = also synth+impl+bitstream
#     source ~/lidar-fpga/vivado/build_lidar_kr260.tcl
# Batch also works: vivado -mode batch -source build_lidar_kr260.tcl
#
# Design:
#   PS pl_clk0 -> proc_sys_reset -> lidar_axi_top (aclk / aresetn)
#   PS M_AXI_HPM0_FPD (32 bit) -> SmartConnect sc_ctl -> lidar s_axi  @ 0xA0000000 (4K)
#                                                     -> axi_dma S_AXI_LITE @ 0xA0010000 (64K)
#   axi_dma M_AXIS_MM2S (32 bit) -> lidar s_axis     lidar m_axis (64 bit) -> axi_dma S_AXIS_S2MM
#   axi_dma M_AXI_MM2S, M_AXI_S2MM -> SmartConnect sc_mem -> PS S_AXI_HP0_FPD (DDR)
#   irq: lidar irq, mm2s_introut, s2mm_introut -> xlconcat -> PS pl_ps_irq0
# =============================================================================

# ---------------------------------------------------------------- variables
if {![info exists PROJ_ROOT]} { set PROJ_ROOT "~/IPs/projects" }  ;# CHANGE if the disk is full
if {![info exists PROJ_NAME]} { set PROJ_NAME "lidar_kr260" }
if {![info exists CLK_MHZ]}   { set CLK_MHZ   100 }     ;# first bring-up: 100 MHz
if {![info exists USE_ILA]}   { set USE_ILA   0 }
if {![info exists RUN_SYNTH]} { set RUN_SYNTH 0 }
if {![info exists JOBS]}      { set JOBS      2 }       ;# 17 GB VM: keep 2 (HFT lesson)
if {![info exists DMA_ADDR_W]} { set DMA_ADDR_W 32 }    ;# 32 reaches 0x70000000; 40 also fine

set PROJ_DIR "$PROJ_ROOT/$PROJ_NAME"
set PART       xck26-sfvc784-2LV-c
set BOARD_PART xilinx.com:kr260_som:part0:1.1
set CARRIER    xilinx.com:kr260_carrier
set CARRIER_V  1.1
set BOARD_REPO "~/Xilinx/2025.2/data/xhub/boards/XilinxBoardStore/boards"
set BD         lidar_ps

# [info script] is the path of this file when sourced; fall back to the fixed path
set here [file dirname [file normalize [info script]]]
set LIDAR_DIR [file dirname $here]
if {![file exists "$LIDAR_DIR/rtl/lidar_axi_top.sv"]} { set LIDAR_DIR "~/lidar-fpga" }
set RTL "$LIDAR_DIR/rtl"

puts "=================================================================="
puts "  lidar KR260 build"
puts "  project directory : $PROJ_DIR"
puts "  PL clock          : $CLK_MHZ MHz    ILA: $USE_ILA    run synth: $RUN_SYNTH"
catch {puts "  free disk         : [lindex [split [exec df -h --output=avail $PROJ_ROOT] \n] end] free on that disk"}
puts "=================================================================="

# ---------------------------------------------------------------- device + board (as HFT)
if {[llength [get_parts -quiet $PART]] == 0} {
    error "Part $PART is not installed (Zynq UltraScale+ device support missing)."
}
set_param board.repoPaths [list $BOARD_REPO]
file mkdir $PROJ_DIR
create_project -force $PROJ_NAME $PROJ_DIR -part $PART
if {[llength [get_board_parts -quiet $BOARD_PART]] == 0} {
    error "Board part $BOARD_PART not found under $BOARD_REPO"
}
set_property board_part $BOARD_PART [current_project]
set_property board_connections [list \
    som240_1_connector ${CARRIER}:som240_1_connector:${CARRIER_V} \
    som240_2_connector ${CARRIER}:som240_2_connector:${CARRIER_V}] [current_project]

# ---------------------------------------------------------------- RTL + memory file
set SV_FILES {crc64_w32.sv lidar_pkt_parser.sv lidar_seq_mon.sv lidar_link_wd.sv xyz_engine.sv dsp_mac_27x24.sv axis_skid.sv
              lidar_core.sv lidar_csr.sv lidar_in_ctrl.sv pt_axis_pack.sv zone_monitor.sv lidar_clk_gate.sv lidar_axi_top.sv}
set srcs {}
foreach f $SV_FILES { lappend srcs "$RTL/$f" }
add_files -norecurse $srcs
set_property file_type SystemVerilog [get_files -of_objects [get_filesets sources_1] *.sv]
# Plain Verilog shell: the block design module reference needs a Verilog top file.
add_files -norecurse "$RTL/lidar_axi_wrap.v"
add_files -norecurse "$RTL/enc_rom.mem"
# CHECK: "Memory Initialization Files" is the type Vivado gives .mem files added in the GUI; $readmemh needs it in sources
set_property file_type {Memory Initialization Files} [get_files enc_rom.mem]
update_compile_order -fileset sources_1

# ---------------------------------------------------------------- block design helpers (as HFT)
create_bd_design $BD
current_bd_design $BD
proc latest {name} {
    set v [lindex [lsort [get_ipdefs -quiet -all xilinx.com:ip:${name}:*]] end]
    if {$v eq ""} { error "xilinx.com:ip:$name not in the catalog" }
    return $v
}
proc cell {name ip {props {}}} {
    set c [create_bd_cell -type ip -vlnv [latest $ip] $name]
    if {[llength $props]} { set_property -dict $props $c }
    return $c
}
proc n  {a args} { foreach b $args { connect_bd_net [get_bd_pins $a] [get_bd_pins $b] } }
proc i  {a b}    { connect_bd_intf_net [get_bd_intf_pins $a] [get_bd_intf_pins $b] }

# ---------------------------------------------------------------- Zynq PS (as HFT, plus HP0 slave + IRQ0)
set PS [cell ps zynq_ultra_ps_e]
apply_bd_automation -rule xilinx.com:bd_rule:zynq_ultra_ps_e -config {apply_board_preset "1"} $PS
set_property -dict [list \
    CONFIG.PSU__USE__M_AXI_GP0 1  CONFIG.PSU__MAXIGP0__DATA_WIDTH 32 \
    CONFIG.PSU__USE__M_AXI_GP1 0  CONFIG.PSU__USE__M_AXI_GP2 0 \
    CONFIG.PSU__FPGA_PL0_ENABLE 1 CONFIG.PSU__CRL_APB__PL0_REF_CTRL__FREQMHZ $CLK_MHZ \
    CONFIG.PSU__FPGA_PL1_ENABLE 0 CONFIG.PSU__NUM_FABRIC_RESETS 1] $PS
# DMA masters -> DDR through S_AXI_HP0_FPD (property names found in zynq_ultra_ps_e_v3_5 data files)
# CHECK: HP0 data width value 64 (the DMA S2MM is 64 bit; 128 is the default)
set_property -dict [list CONFIG.PSU__USE__S_AXI_GP2 1 CONFIG.PSU__SAXIGP2__DATA_WIDTH 64] $PS
# PL-to-PS interrupts
set_property -dict [list CONFIG.PSU__USE__IRQ0 1] $PS

# ---------------------------------------------------------------- lidar_axi_top as a module reference
# The reference is the Verilog shell lidar_axi_wrap (a SystemVerilog top is not accepted here).
# CHECK: string parameter on a module reference. If Vivado refuses, package the block as an IP
#        instead (see run-book troubleshooting).
create_bd_cell -type module -reference lidar_axi_wrap lidar
# CHECK: absolute path so $readmemh finds enc_rom.mem whatever the run directory is
catch {set_property CONFIG.ENC_ROM "$RTL/enc_rom.mem" [get_bd_cells lidar]} err
if {$err ne ""} { puts "  NOTE  could not set ENC_ROM on the module reference: $err" }

# ---------------------------------------------------------------- IP cells
cell rst_pl proc_sys_reset
cell sc_ctl smartconnect [list CONFIG.NUM_SI 1 CONFIG.NUM_MI 2 CONFIG.NUM_CLKS 1]
cell sc_mem smartconnect [list CONFIG.NUM_SI 2 CONFIG.NUM_MI 1 CONFIG.NUM_CLKS 1]
# AXI DMA property names checked in axi_dma_v7_1/component.xml. Value choices follow the task.
cell dma axi_dma [list \
    CONFIG.c_include_sg 0 \
    CONFIG.c_include_mm2s 1  CONFIG.c_include_s2mm 1 \
    CONFIG.c_sg_length_width 26 \
    CONFIG.c_addr_width $DMA_ADDR_W \
    CONFIG.c_m_axi_mm2s_data_width 32  CONFIG.c_m_axis_mm2s_tdata_width 32 \
    CONFIG.c_m_axi_s2mm_data_width 64  CONFIG.c_s_axis_s2mm_tdata_width 64 \
    CONFIG.c_mm2s_burst_size 16  CONFIG.c_s2mm_burst_size 16]
# CHECK: the GUI may force c_s_axis_s2mm_tdata_width = c_m_axi_s2mm_data_width; both are 64 here so it should agree
cell irq_cat xlconcat [list CONFIG.NUM_PORTS 3]

# ---------------------------------------------------------------- clocks / resets
n ps/pl_clk0 ps/maxihpm0_fpd_aclk ps/saxihp0_fpd_aclk rst_pl/slowest_sync_clk \
  sc_ctl/aclk sc_mem/aclk lidar/aclk \
  dma/s_axi_lite_aclk dma/m_axi_mm2s_aclk dma/m_axi_s2mm_aclk
n ps/pl_resetn0 rst_pl/ext_reset_in
n rst_pl/interconnect_aresetn sc_ctl/aresetn sc_mem/aresetn
n rst_pl/peripheral_aresetn lidar/aresetn dma/axi_resetn

# ---------------------------------------------------------------- AXI
i ps/M_AXI_HPM0_FPD sc_ctl/S00_AXI
connect_bd_intf_net [get_bd_intf_pins sc_ctl/M00_AXI] [get_bd_intf_pins lidar/s_axi]
i sc_ctl/M01_AXI dma/S_AXI_LITE
i dma/M_AXI_MM2S sc_mem/S00_AXI
i dma/M_AXI_S2MM sc_mem/S01_AXI
i sc_mem/M00_AXI ps/S_AXI_HP0_FPD

# ---------------------------------------------------------------- streams
connect_bd_intf_net [get_bd_intf_pins dma/M_AXIS_MM2S] [get_bd_intf_pins lidar/s_axis]
connect_bd_intf_net [get_bd_intf_pins lidar/m_axis]    [get_bd_intf_pins dma/S_AXIS_S2MM]

# ---------------------------------------------------------------- interrupts
n lidar/irq irq_cat/In0
n dma/mm2s_introut irq_cat/In1
n dma/s2mm_introut irq_cat/In2
n irq_cat/dout ps/pl_ps_irq0

# ---------------------------------------------------------------- optional ILA on both streams
if {$USE_ILA} {
    # CHECK: system_ila property names (from system_ila_v1_1/component.xml) and that a second pin
    #        may be connected to an interface net that already has two ends. If this errors,
    #        use the GUI: right-click each stream net > Debug (run-book phase G).
    cell ila system_ila [list CONFIG.C_NUM_MONITOR_SLOTS 2 CONFIG.C_DATA_DEPTH 4096]
    set_property -dict [list CONFIG.C_SLOT_0_INTF_TYPE xilinx.com:interface:axis_rtl:1.0 \
                             CONFIG.C_SLOT_1_INTF_TYPE xilinx.com:interface:axis_rtl:1.0] [get_bd_cells ila]
    n ps/pl_clk0 ila/clk
    n rst_pl/peripheral_aresetn ila/resetn
    connect_bd_intf_net [get_bd_intf_pins dma/M_AXIS_MM2S] [get_bd_intf_pins ila/SLOT_0_AXIS]
    connect_bd_intf_net [get_bd_intf_pins lidar/m_axis]    [get_bd_intf_pins ila/SLOT_1_AXIS]
}

# ---------------------------------------------------------------- address map
# Control registers: 0xA0000000 lidar (4K), 0xA0010000 DMA (64K) -- fixed decision
set segs [get_bd_addr_segs -of_objects [get_bd_intf_pins lidar/s_axi]]
assign_bd_address -target_address_space [get_bd_addr_spaces ps/Data] -offset 0xA0000000 -range 4K  [lindex $segs 0]
set segs [get_bd_addr_segs -of_objects [get_bd_intf_pins dma/S_AXI_LITE]]
assign_bd_address -target_address_space [get_bd_addr_spaces ps/Data] -offset 0xA0010000 -range 64K [lindex $segs 0]
# DMA master spaces -> PS DDR (automatic; DDR_LOW starts at 0 and contains 0x70000000)
assign_bd_address
puts "  addr  lidar 0xA0000000 (4K), dma 0xA0010000 (64K)"
# The ILA (if any) has no register space of its own on the AXI bus.

# ---------------------------------------------------------------- check what Vivado inferred
# CHECK: aclk must list the three lidar interfaces; if empty, the port-name inference failed.
puts "  lidar aclk ASSOCIATED_BUSIF = [get_property CONFIG.ASSOCIATED_BUSIF [get_bd_pins lidar/aclk]]"
puts "  PL clock = [get_property CONFIG.FREQ_HZ [get_bd_pins ps/pl_clk0]] Hz"

regenerate_bd_layout
validate_bd_design
save_bd_design
set bd_file [get_files $BD.bd]
set_property synth_checkpoint_mode None $bd_file   ;# global synthesis, like HFT (no parallel OOC runs)
generate_target all $bd_file
set wrapper [make_wrapper -files $bd_file -top]
add_files -norecurse $wrapper
set_property top ${BD}_wrapper [current_fileset]
update_compile_order -fileset sources_1
puts "\n==== $PROJ_NAME: project ready in $PROJ_DIR (top ${BD}_wrapper, PL clock $CLK_MHZ MHz) ===="

if {$RUN_SYNTH} {
    launch_runs synth_1 -jobs $JOBS
    wait_on_run synth_1
    launch_runs impl_1 -to_step write_bitstream -jobs $JOBS
    wait_on_run impl_1
    open_run impl_1
    file mkdir "$PROJ_DIR/reports"
    report_utilization    -file "$PROJ_DIR/reports/utilization.rpt"
    report_timing_summary -file "$PROJ_DIR/reports/timing_summary.rpt"
    report_cdc -details   -file "$PROJ_DIR/reports/cdc.rpt"
    puts "==== reports in $PROJ_DIR/reports"
    # Package for xmutil (board/scripts/kr260_package_app.tcl + kr260_app.dts.in)
    set ::APP_PROJ_DIR $PROJ_DIR; set ::APP_NAME lidar
    source "$LIDAR_DIR/board/scripts/kr260_package_app.tcl"
}
