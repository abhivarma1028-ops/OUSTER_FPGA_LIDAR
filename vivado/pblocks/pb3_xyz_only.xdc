# pb3: only the XYZ engine is fenced, next to its DSP and block-RAM columns. All other blocks are free.
# Tests: does it help to keep the arithmetic close to its DSPs, without restricting the rest?
create_pblock pb_xyz
add_cells_to_pblock pb_xyz [get_cells {u_core/u_xyz}]
resize_pblock pb_xyz -add {SLICE_X22Y103:SLICE_X37Y161 DSP48E2_X7Y42:DSP48E2_X8Y51 RAMB36_X0Y21:RAMB36_X0Y23}
