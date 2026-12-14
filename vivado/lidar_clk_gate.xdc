# lidar_clk_gate.xdc -- only for builds with LOW_POWER bit 2 (the core clock gate).
# The free clock (u_bufg_free) and the gated core clock (u_bufgce) are sibling BUFGCEs on aclk.
# One CLOCK_DELAY_GROUP makes Vivado route both clock trees with the same delay, so the
# CSR <-> core paths have almost no skew. Add this file to the project (constrs_1) for LOW_POWER 7.
# (XDC allows no 'if': with LOW_POWER < 4 the get_nets finds nothing and -quiet skips it.)
set_property CLOCK_DELAY_GROUP lidar_cg [get_nets -quiet -of [get_pins -quiet -hier -filter {NAME =~ *u_cg/u_bufg_free/O || NAME =~ *u_cg/u_bufgce/O}]]

