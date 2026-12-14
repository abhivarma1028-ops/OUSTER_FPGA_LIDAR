create_debug_core u_ila_lidar ila
set_property ALL_PROBE_SAME_MU true [get_debug_cores u_ila_lidar]
set_property ALL_PROBE_SAME_MU_CNT 2 [get_debug_cores u_ila_lidar]
set_property C_ADV_TRIGGER true [get_debug_cores u_ila_lidar]
set_property C_DATA_DEPTH 4096 [get_debug_cores u_ila_lidar]
set_property C_EN_STRG_QUAL true [get_debug_cores u_ila_lidar]
set_property C_INPUT_PIPE_STAGES 1 [get_debug_cores u_ila_lidar]
set_property C_TRIGIN_EN false [get_debug_cores u_ila_lidar]
set_property C_TRIGOUT_EN false [get_debug_cores u_ila_lidar]
set_property port_width 1 [get_debug_ports u_ila_lidar/clk]
connect_debug_port u_ila_lidar/clk [get_nets [list u_ila_lidar_zynq_ultra_ps_e_0_pl_clk0]]
set_property PROBE_TYPE DATA_AND_TRIGGER [get_debug_ports u_ila_lidar/probe0]
set_property port_width 1 [get_debug_ports u_ila_lidar/probe0]
connect_debug_port u_ila_lidar/probe0 [get_nets [list lidar_ps_i/lidar_axi_wrap_0/inst/u_top/in_tvalid]]
create_debug_port u_ila_lidar probe
set_property PROBE_TYPE DATA_AND_TRIGGER [get_debug_ports u_ila_lidar/probe1]
set_property port_width 1 [get_debug_ports u_ila_lidar/probe1]
connect_debug_port u_ila_lidar/probe1 [get_nets [list lidar_ps_i/lidar_axi_wrap_0/inst/u_top/in_tready]]
create_debug_port u_ila_lidar probe
set_property PROBE_TYPE DATA_AND_TRIGGER [get_debug_ports u_ila_lidar/probe2]
set_property port_width 1 [get_debug_ports u_ila_lidar/probe2]
connect_debug_port u_ila_lidar/probe2 [get_nets [list lidar_ps_i/lidar_axi_wrap_0/inst/u_top/in_tlast]]
create_debug_port u_ila_lidar probe
set_property PROBE_TYPE DATA_AND_TRIGGER [get_debug_ports u_ila_lidar/probe3]
set_property port_width 3 [get_debug_ports u_ila_lidar/probe3]
connect_debug_port u_ila_lidar/probe3 [get_nets [list {lidar_ps_i/lidar_axi_wrap_0/inst/u_top/u_core/u_parser/state[0]} {lidar_ps_i/lidar_axi_wrap_0/inst/u_top/u_core/u_parser/state[1]} {lidar_ps_i/lidar_axi_wrap_0/inst/u_top/u_core/u_parser/state[2]}]]
create_debug_port u_ila_lidar probe
set_property PROBE_TYPE DATA_AND_TRIGGER [get_debug_ports u_ila_lidar/probe4]
set_property port_width 1 [get_debug_ports u_ila_lidar/probe4]
connect_debug_port u_ila_lidar/probe4 [get_nets [list lidar_ps_i/lidar_axi_wrap_0/inst/u_top/u_core/u_parser/ev_pkt_ok]]
create_debug_port u_ila_lidar probe
set_property PROBE_TYPE DATA_AND_TRIGGER [get_debug_ports u_ila_lidar/probe5]
set_property port_width 1 [get_debug_ports u_ila_lidar/probe5]
connect_debug_port u_ila_lidar/probe5 [get_nets [list lidar_ps_i/lidar_axi_wrap_0/inst/u_top/u_core/u_parser/ev_crc_err]]
create_debug_port u_ila_lidar probe
set_property PROBE_TYPE DATA_AND_TRIGGER [get_debug_ports u_ila_lidar/probe6]
set_property port_width 1 [get_debug_ports u_ila_lidar/probe6]
connect_debug_port u_ila_lidar/probe6 [get_nets [list lidar_ps_i/lidar_axi_wrap_0/inst/u_top/u_core/u_parser/ev_len_err]]
create_debug_port u_ila_lidar probe
set_property PROBE_TYPE DATA_AND_TRIGGER [get_debug_ports u_ila_lidar/probe7]
set_property port_width 8 [get_debug_ports u_ila_lidar/probe7]
connect_debug_port u_ila_lidar/probe7 [get_nets [list {lidar_ps_i/lidar_axi_wrap_0/inst/u_top/u_core/u_xyz/vld[0]} {lidar_ps_i/lidar_axi_wrap_0/inst/u_top/u_core/u_xyz/vld[1]} {lidar_ps_i/lidar_axi_wrap_0/inst/u_top/u_core/u_xyz/vld[2]} {lidar_ps_i/lidar_axi_wrap_0/inst/u_top/u_core/u_xyz/vld[3]} {lidar_ps_i/lidar_axi_wrap_0/inst/u_top/u_core/u_xyz/vld[4]} {lidar_ps_i/lidar_axi_wrap_0/inst/u_top/u_core/u_xyz/vld[5]} {lidar_ps_i/lidar_axi_wrap_0/inst/u_top/u_core/u_xyz/vld[6]} {lidar_ps_i/lidar_axi_wrap_0/inst/u_top/u_core/u_xyz/vld[7]}]]
create_debug_port u_ila_lidar probe
set_property PROBE_TYPE DATA_AND_TRIGGER [get_debug_ports u_ila_lidar/probe8]
set_property port_width 1 [get_debug_ports u_ila_lidar/probe8]
connect_debug_port u_ila_lidar/probe8 [get_nets [list lidar_ps_i/lidar_axi_wrap_0/inst/u_top/pt_tvalid]]
create_debug_port u_ila_lidar probe
set_property PROBE_TYPE DATA_AND_TRIGGER [get_debug_ports u_ila_lidar/probe9]
set_property port_width 1 [get_debug_ports u_ila_lidar/probe9]
connect_debug_port u_ila_lidar/probe9 [get_nets [list lidar_ps_i/lidar_axi_wrap_0/inst/u_top/pt_tready]]
create_debug_port u_ila_lidar probe
set_property PROBE_TYPE DATA_AND_TRIGGER [get_debug_ports u_ila_lidar/probe10]
set_property port_width 1 [get_debug_ports u_ila_lidar/probe10]
connect_debug_port u_ila_lidar/probe10 [get_nets [list lidar_ps_i/lidar_axi_wrap_0/inst/u_top/pt_tlast]]
create_debug_port u_ila_lidar probe
set_property PROBE_TYPE DATA_AND_TRIGGER [get_debug_ports u_ila_lidar/probe11]
set_property port_width 1 [get_debug_ports u_ila_lidar/probe11]
connect_debug_port u_ila_lidar/probe11 [get_nets [list lidar_ps_i/lidar_axi_wrap_0/inst/u_top/cfg_enable]]
create_debug_port u_ila_lidar probe
set_property PROBE_TYPE DATA_AND_TRIGGER [get_debug_ports u_ila_lidar/probe12]
set_property port_width 1 [get_debug_ports u_ila_lidar/probe12]
connect_debug_port u_ila_lidar/probe12 [get_nets [list lidar_ps_i/lidar_axi_wrap_0/inst/u_top/cfg_clk_off]]
create_debug_port u_ila_lidar probe
set_property PROBE_TYPE DATA_AND_TRIGGER [get_debug_ports u_ila_lidar/probe13]
set_property port_width 1 [get_debug_ports u_ila_lidar/probe13]
connect_debug_port u_ila_lidar/probe13 [get_nets [list lidar_ps_i/lidar_axi_wrap_0/inst/u_top/core_idle]]
create_debug_port u_ila_lidar probe
set_property PROBE_TYPE DATA_AND_TRIGGER [get_debug_ports u_ila_lidar/probe14]
set_property port_width 1 [get_debug_ports u_ila_lidar/probe14]
connect_debug_port u_ila_lidar/probe14 [get_nets [list lidar_ps_i/lidar_axi_wrap_0/inst/u_top/st_clk_gated]]
create_debug_port u_ila_lidar probe
set_property PROBE_TYPE DATA_AND_TRIGGER [get_debug_ports u_ila_lidar/probe15]
set_property port_width 4 [get_debug_ports u_ila_lidar/probe15]
connect_debug_port u_ila_lidar/probe15 [get_nets [list {lidar_ps_i/lidar_axi_wrap_0/inst/u_top/g_cg.u_cg/idle_cnt[0]} {lidar_ps_i/lidar_axi_wrap_0/inst/u_top/g_cg.u_cg/idle_cnt[1]} {lidar_ps_i/lidar_axi_wrap_0/inst/u_top/g_cg.u_cg/idle_cnt[2]} {lidar_ps_i/lidar_axi_wrap_0/inst/u_top/g_cg.u_cg/idle_cnt[3]}]]
create_debug_port u_ila_lidar probe
set_property PROBE_TYPE DATA_AND_TRIGGER [get_debug_ports u_ila_lidar/probe16]
set_property port_width 1 [get_debug_ports u_ila_lidar/probe16]
connect_debug_port u_ila_lidar/probe16 [get_nets [list lidar_ps_i/lidar_axi_wrap_0/inst/u_top/g_cg.u_cg/ce]]
create_debug_port u_ila_lidar probe
set_property PROBE_TYPE DATA_AND_TRIGGER [get_debug_ports u_ila_lidar/probe17]
set_property port_width 1 [get_debug_ports u_ila_lidar/probe17]
connect_debug_port u_ila_lidar/probe17 [get_nets [list lidar_ps_i/lidar_axi_wrap_0/inst/u_top/irq]]
set_property C_CLK_INPUT_FREQ_HZ 100000000 [get_debug_cores dbg_hub]
set_property C_ENABLE_CLK_DIVIDER false [get_debug_cores dbg_hub]
set_property C_USER_SCAN_CHAIN 1 [get_debug_cores dbg_hub]
connect_debug_port dbg_hub/clk [get_nets lidar_ps_i/zynq_ultra_ps_e_0_pl_clk0]
