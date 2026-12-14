// Protocol assertions, bound to lidar_core.
module lidar_sva (
    input logic         clk,
    input logic         rst_n,
    input logic         s_axis_tvalid,
    input logic         s_axis_tready,
    input logic [191:0] m_axis_tdata,
    input logic         m_axis_tvalid,
    input logic         m_axis_tready,
    input logic         m_axis_tlast,
    input logic         m_axis_tuser,
    input logic [31:0]  cfg_wd_timeout,
    input logic         st_link_up,
    input logic         st_fault,
    input logic         irq,
    input logic [31:0]  cnt_tbl_fault,
    input logic [31:0]  cnt_link_loss
);
    default clocking cb @(posedge clk); endclocking
    default disable iff (!rst_n);

    // AXI-Stream: once VALID is high, it stays high and the beat is stable until READY.
    a_out_valid_hold: assert property (m_axis_tvalid && !m_axis_tready |=> m_axis_tvalid);
    a_out_data_hold:  assert property (m_axis_tvalid && !m_axis_tready |=>
                                       $stable(m_axis_tdata) && $stable(m_axis_tlast) && $stable(m_axis_tuser));
    // No unknown values on a valid beat.
    a_out_known:      assert property (m_axis_tvalid |-> !$isunknown({m_axis_tdata, m_axis_tlast, m_axis_tuser}));
    a_ready_known:    assert property (!$isunknown(s_axis_tready));
    // The packet error flag comes only with TLAST. A marker beat is always last and in error.
    a_err_with_last:  assert property (m_axis_tvalid && m_axis_tuser |-> m_axis_tlast);
    a_marker:         assert property (m_axis_tvalid && m_axis_tdata[160+22] |-> m_axis_tlast && m_axis_tuser);
    // The in-band error bit equals TUSER.
    a_err_inband:     assert property (m_axis_tvalid |-> m_axis_tdata[160+23] == m_axis_tuser);
    // A point with range 0 has x = y = z = 0.
    a_zero_point:     assert property (m_axis_tvalid && !m_axis_tdata[160+20] |-> m_axis_tdata[95:0] == '0);

    // ---- reliability functions ----
    // Data on the input brings the link up.
    a_link_up_on_data: assert property (s_axis_tvalid && s_axis_tready |=> st_link_up);
    // With the watchdog off, the link never goes down.
    a_wd_off:          assert property (cfg_wd_timeout == 0 && st_link_up |=> st_link_up);
    // A link loss gives an interrupt and one count.
    // (A reset also clears the link flag. $past(rst_n) excludes the first clock after a reset.)
    a_loss_irq:        assert property ($fell(st_link_up) && $past(rst_n) |->
                                        irq && cnt_link_loss == $past(cnt_link_loss) + 1);
    // The fault flag is sticky until reset.
    a_fault_sticky:    assert property (st_fault |=> st_fault);
    // A table fault is counted, flagged, raises the interrupt, and the beat is not a valid point.
    a_fault_counted:   assert property (cnt_tbl_fault != $past(cnt_tbl_fault) |->
                                        st_fault && $past(irq) && !$past(m_axis_tdata[160+20]));

    c_link_loss:      cover property ($fell(st_link_up) && $past(rst_n));
    c_link_back:      cover property ($fell(st_link_up) ##[1:$] $rose(st_link_up));
    c_table_fault:    cover property ($rose(st_fault));
    c_irq:            cover property (irq);
    c_stall_on_last:  cover property (m_axis_tvalid && m_axis_tlast && !m_axis_tready);
    c_in_stall:       cover property (s_axis_tvalid && !s_axis_tready);
endmodule
