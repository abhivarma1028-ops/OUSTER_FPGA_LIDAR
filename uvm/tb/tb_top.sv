`timescale 1ns/1ps
module tb_top #(parameter real HALF_NS = 2.5);   // 2.5 = 200 MHz (default), 5.0 = 100 MHz (board clock, SAIF runs)
    import uvm_pkg::*;
    import lidar_uvm_pkg::*;

    logic clk = 1'b0, por_n = 1'b0;
    always #(HALF_NS) clk = ~clk;
    initial begin repeat (8) @(posedge clk); por_n <= 1'b1; end
    wire rst_n = por_n & ~c_if.rst_req;     // power-on reset or a reset from the test

    axis_if #(32)  in_if  (clk, rst_n);
    axis_if #(192) out_if (clk, rst_n);
    cfg_if         c_if   (clk, rst_n);

    lidar_core #(.ENC_ROM("../rtl/enc_rom.mem")) dut (
        .clk, .rst_n,
        .cfg_profile(c_if.profile), .cfg_ppc(c_if.ppc), .cfg_cpp(c_if.cpp),
        .cfg_crc_en(c_if.crc_en), .cfg_col_shift(c_if.col_shift),
        .cfg_n_q4(c_if.n_q4), .cfg_bx_q4(c_if.bx_q4), .cfg_bz_q4(c_if.bz_q4),
        .tbl_we(c_if.tbl_we), .tbl_addr(c_if.tbl_addr), .tbl_wdata(c_if.tbl_wdata),
        .tbl_inject(c_if.tbl_inject), .cfg_wd_timeout(c_if.wd_timeout),
        .s_axis_tdata(in_if.tdata), .s_axis_tvalid(in_if.tvalid),
        .s_axis_tready(in_if.tready), .s_axis_tlast(in_if.tlast),
        .m_axis_tdata(out_if.tdata), .m_axis_tvalid(out_if.tvalid),
        .m_axis_tready(out_if.tready), .m_axis_tlast(out_if.tlast), .m_axis_tuser(out_if.tuser),
        .st_init_id(), .st_prod_sn(), .st_alert_flags(), .st_hdr_status(), .st_col_timestamp(),
        .cnt_pkt_ok(c_if.cnt_pkt_ok), .cnt_crc_err(c_if.cnt_crc_err),
        .cnt_len_err(c_if.cnt_len_err), .cnt_type_err(c_if.cnt_type_err),
        .cnt_points(c_if.cnt_points),
        .st_link_up(c_if.link_up), .st_fault(c_if.fault), .irq(c_if.irq),
        .cnt_link_loss(c_if.cnt_link_loss), .cnt_lost_cols(c_if.cnt_lost_cols),
        .cnt_gaps(c_if.cnt_gaps), .cnt_reorder(c_if.cnt_reorder), .cnt_frames(c_if.cnt_frames),
        .cnt_bad_frames(c_if.cnt_bad_frames), .cnt_lost_frames(c_if.cnt_lost_frames),
        .cnt_tbl_fault(c_if.cnt_tbl_fault)
    );

    bind lidar_core lidar_sva u_sva (.*);

    initial begin
        uvm_config_db #(in_vif_t)::set(null, "*", "in_vif", in_if);
        uvm_config_db #(out_vif_t)::set(null, "*", "out_vif", out_if);
        uvm_config_db #(cfg_vif_t)::set(null, "*", "cfg_vif", c_if);
        run_test();
    end
endmodule
