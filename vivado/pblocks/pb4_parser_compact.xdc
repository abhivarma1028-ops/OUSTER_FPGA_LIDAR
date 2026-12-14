# pb4: the parser is held in the lower region, next to the XYZ engine and the register block
# (in version A it stretched up to row Y202). All other blocks are free.
# Tests the "stretched parser" question: does pulling it down help or hurt?
create_pblock pb_parser
add_cells_to_pblock pb_parser [get_cells {u_core/u_parser}]
resize_pblock pb_parser -add {SLICE_X22Y110:SLICE_X39Y165}
