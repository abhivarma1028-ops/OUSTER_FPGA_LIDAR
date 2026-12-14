# pb5: pb3 and pb4 together: XYZ next to its DSPs, parser pulled down beside it.
create_pblock pb_xyz
add_cells_to_pblock pb_xyz [get_cells {u_core/u_xyz}]
resize_pblock pb_xyz -add {SLICE_X22Y103:SLICE_X37Y161 DSP48E2_X7Y42:DSP48E2_X8Y51 RAMB36_X0Y21:RAMB36_X0Y23}
create_pblock pb_parser
add_cells_to_pblock pb_parser [get_cells {u_core/u_parser}]
resize_pblock pb_parser -add {SLICE_X22Y110:SLICE_X39Y165}
