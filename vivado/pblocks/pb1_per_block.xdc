# pblock proposal from floorplan_view.tcl (2026-12-09 23:08)
# Sized from today's placement plus 2 slices. Review before use. Not applied unless FP_APPLY=1.
create_pblock pb_parser
add_cells_to_pblock pb_parser [get_cells {u_core/u_parser}]
resize_pblock pb_parser -add {SLICE_X23Y126:SLICE_X39Y202}

create_pblock pb_xyz
add_cells_to_pblock pb_xyz [get_cells {u_core/u_xyz}]
resize_pblock pb_xyz -add {SLICE_X22Y103:SLICE_X37Y161 DSP48E2_X7Y42:DSP48E2_X8Y51 RAMB36_X0Y21:RAMB36_X0Y23}

create_pblock pb_seqmon
add_cells_to_pblock pb_seqmon [get_cells {u_core/u_seq}]
resize_pblock pb_seqmon -add {SLICE_X26Y136:SLICE_X39Y161}

create_pblock pb_watchdg
add_cells_to_pblock pb_watchdg [get_cells {u_core/u_wd}]
resize_pblock pb_watchdg -add {SLICE_X24Y135:SLICE_X34Y147}

create_pblock pb_csr
add_cells_to_pblock pb_csr [get_cells {u_csr}]
resize_pblock pb_csr -add {SLICE_X22Y114:SLICE_X38Y160}

create_pblock pb_in_ctrl
add_cells_to_pblock pb_in_ctrl [get_cells {u_in}]
resize_pblock pb_in_ctrl -add {SLICE_X27Y128:SLICE_X34Y155}

create_pblock pb_pack
add_cells_to_pblock pb_pack [get_cells {u_pack}]
resize_pblock pb_pack -add {SLICE_X23Y123:SLICE_X33Y159}

