// Assertions on the internal signals of lidar_pkt_parser. Bound in the testbench.
module lidar_parser_sva (
    input logic       clk,
    input logic       rst_n,
    input logic [2:0] state,
    input logic       s_tvalid, s_tready, s_tlast,
    input logic       m_valid, m_ready, m_last, m_marker, m_err,
    input logic       o_valid, o_second, ftr_done,
    input logic       ev_pkt_ok, ev_crc_err, ev_len_err, ev_type_err
);
    localparam logic [2:0] S_HDR = 0, S_COL = 1, S_PIX = 2, S_FTR = 3, S_DROP = 4, S_MARK = 5;

    default clocking cb @(posedge clk); endclocking

    // The input is not ready during reset. (Found as a bug by the UVM reset test.)
    a_no_input_in_reset: assert property (!rst_n |-> !s_tready);

    default disable iff (!rst_n);

    a_state_legal:        assert property (state <= S_MARK);
    // The parser takes no input while it waits to send an error marker.
    a_mark_blocks_input:  assert property (state == S_MARK |-> !s_tready);
    // The last beat of a packet waits until the footer is checked.
    a_last_waits_footer:  assert property (m_valid && m_last && !m_marker |-> ftr_done);
    // A marker beat is always the last beat and always an error.
    a_marker_is_error:    assert property (m_valid && m_marker |-> m_last && m_err);
    // The second return follows a first return.
    a_second_has_first:   assert property (o_second |-> o_valid);
    // One packet gives at most one event.
    a_one_event:          assert property ($onehot0({ev_pkt_ok, ev_crc_err, ev_len_err, ev_type_err}));
    // A good-packet or CRC event can only come from the end of the footer.
    a_ok_from_footer:     assert property (ev_pkt_ok || ev_crc_err |-> $past(state) == S_FTR);
    // TLAST ends the DROP state.
    a_drop_ends:          assert property (state == S_DROP && s_tvalid && s_tlast |=> state == S_HDR);
    // After a marker is loaded, the parser is ready for a new packet.
    a_mark_to_hdr:        assert property (state == S_MARK ##1 state != S_MARK |-> state == S_HDR);

    c_hdr:   cover property (state == S_HDR && s_tvalid);
    c_col:   cover property (state == S_COL);
    c_pix:   cover property (state == S_PIX);
    c_ftr:   cover property (state == S_FTR);
    c_drop:  cover property (state == S_DROP);
    c_mark:  cover property (state == S_MARK);
    c_hold:  cover property (o_valid && m_last && !m_marker && !ftr_done);     // last beat held
    c_stall: cover property (state == S_PIX && s_tvalid && !s_tready);         // back-pressure reaches the input
endmodule
