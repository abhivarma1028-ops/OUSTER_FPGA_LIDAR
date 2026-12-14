// Interfaces of the UVM testbench.
interface axis_if #(parameter int W = 32) (input logic clk, input logic rst_n);
    logic [W-1:0] tdata;
    logic         tvalid;
    logic         tready;
    logic         tlast;
    logic         tuser;
endinterface

interface cfg_if (input logic clk, input logic rst_n);
    logic [1:0]         profile;
    logic [8:0]         ppc;
    logic [5:0]         cpp;
    logic               crc_en;
    logic [1:0]         col_shift;
    logic [15:0]        n_q4;
    logic signed [19:0] bx_q4;
    logic signed [19:0] bz_q4;
    logic               tbl_we;
    logic [7:0]         tbl_addr;
    logic [77:0]        tbl_wdata;
    logic               rst_req = 1'b0;     // a test can reset the DUT
    logic [2:0]         tbl_inject = '0;    // store wrong parity (fault injection)
    logic [31:0]        wd_timeout = '0;    // link watchdog, clocks
    // status from the DUT
    logic [31:0]        cnt_pkt_ok, cnt_crc_err, cnt_len_err, cnt_type_err, cnt_points;
    logic               link_up, fault, irq;
    logic [31:0]        cnt_link_loss, cnt_lost_cols, cnt_gaps, cnt_reorder;
    logic [31:0]        cnt_frames, cnt_bad_frames, cnt_lost_frames, cnt_tbl_fault;
endinterface
