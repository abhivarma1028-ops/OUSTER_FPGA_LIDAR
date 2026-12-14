# ooc_timing.xdc -- template for ooc_timing.tcl. @CLK_PERIOD@ is replaced by the script
# (the script writes reports/ooc_timing_used.xdc). Do not load this file by hand.
create_clock -name aclk -period @CLK_PERIOD@ [get_ports aclk]
# Modelling choice, not a measurement: stream and AXI-Lite ports get 1.0 ns I/O delay
# so port paths are not free. The real paths are inside the PS/DMA fabric.
set_input_delay  -clock aclk 1.0 [filter [all_inputs]  {NAME !~ "aclk"}]
set_output_delay -clock aclk 1.0 [filter [all_outputs] {NAME != fclk}]
