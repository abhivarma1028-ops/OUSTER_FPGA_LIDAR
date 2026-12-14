# pb2: ONE pblock for the whole lidar block, the union of today's placement (version A) plus a margin.
# Tests: does keeping everything together help, compared with one box per block (pb1)?
create_pblock pb_all
add_cells_to_pblock pb_all [get_cells {u_core u_csr u_in u_pack}]
resize_pblock pb_all -add {SLICE_X22Y103:SLICE_X39Y202 DSP48E2_X7Y42:DSP48E2_X8Y51 RAMB36_X0Y21:RAMB36_X0Y23}
