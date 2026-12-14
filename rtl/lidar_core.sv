// lidar_core - Ouster lidar packets in, XYZ point records out.
//
//   UDP payload (AXI-Stream, 32 bit) -> lidar_pkt_parser -> xyz_engine
//                                    -> point records (AXI-Stream, 192 bit)
//
// Point record, six 32-bit little-endian words:
//   word 0  x, signed, 1/16 mm      (sensor frame when the host folds the
//   word 1  y, signed, 1/16 mm       lidar-to-sensor transform into the tables)
//   word 2  z, signed, 1/16 mm
//   word 3  [18:0] range mm  [23:19] flags  [31:24] reflectivity
//   word 4  [15:0] signal    [31:16] near-IR
//   word 5  [10:0] column (measurement id)  [11] return  [19:12] beam
//           [20] point valid (range != 0 and no table fault)   [21] column valid
//           [22] error marker  [23] packet error (valid with TLAST)
//           [31:24] frame id, low 8 bits
// TLAST = last record of a packet. TUSER = packet error.
//
// Reliability functions:
//   - packet CRC-64 and length checks (lidar_pkt_parser)
//   - lost-packet detection on column and frame numbers (lidar_seq_mon)
//   - link watchdog (lidar_link_wd)
//   - parity on the beam table; a damaged entry gives no point (xyz_engine)
`default_nettype none
module lidar_core #(
    parameter string ENC_ROM = "enc_rom.mem",
    parameter int    PIPE_DSP = 0,        // xyz_engine: 0 build 01, 1 DSP registers by RTL, 2 DSP48E2 by hand
    parameter bit    OUT_SLICE = 1'b0,    // 1: register slice (skid buffer) on the output stream
    parameter bit [2:0] LOW_POWER = 3'b000 // xyz_engine: [0] data gating, [1] table read enable
) (
    input  wire          clk,
    input  wire          rst_n,

    // configuration
    input  wire [1:0]    cfg_profile,
    input  wire [8:0]    cfg_ppc,
    input  wire [5:0]    cfg_cpp,
    input  wire          cfg_crc_en,
    input  wire [1:0]    cfg_col_shift,
    input  wire [15:0]   cfg_n_q4,
    input  wire signed [19:0] cfg_bx_q4,
    input  wire signed [19:0] cfg_bz_q4,
    input  wire          tbl_we,
    input  wire [7:0]    tbl_addr,
    input  wire [77:0]   tbl_wdata,
    input  wire [2:0]    tbl_inject,        // test: store wrong parity
    input  wire [31:0]   cfg_wd_timeout,    // link watchdog, clocks; 0 = off

    // UDP payload in
    input  wire [31:0]   s_axis_tdata,
    input  wire          s_axis_tvalid,
    output wire          s_axis_tready,
    input  wire          s_axis_tlast,

    // point records out
    output wire [191:0]  m_axis_tdata,
    output wire          m_axis_tvalid,
    input  wire          m_axis_tready,
    output wire          m_axis_tlast,
    output wire          m_axis_tuser,

    // status
    output wire [23:0]   st_init_id,
    output wire [39:0]   st_prod_sn,
    output wire [7:0]    st_alert_flags,
    output wire [31:0]   st_hdr_status,
    output wire [63:0]   st_col_timestamp,
    output logic [31:0]  cnt_pkt_ok,
    output logic [31:0]  cnt_crc_err,
    output logic [31:0]  cnt_len_err,
    output logic [31:0]  cnt_type_err,
    output logic [31:0]  cnt_points,
    // reliability status
    output wire          st_link_up,
    output logic         st_fault,          // sticky: a table fault was seen
    output wire [31:0]   cnt_link_loss,
    output wire [31:0]   cnt_lost_cols,
    output wire [31:0]   cnt_gaps,
    output wire [31:0]   cnt_reorder,
    output wire [31:0]   cnt_frames,
    output wire [31:0]   cnt_bad_frames,
    output wire [31:0]   cnt_lost_frames,
    output logic [31:0]  cnt_tbl_fault,
    output wire          irq,               // pulse: gap, link loss, table fault, CRC or length error
    // the same events, one pulse each (for the interrupt status register)
    output wire          ev_irq_gap,
    output wire          ev_irq_link_loss,
    output wire          ev_irq_tbl_fault,
    output wire          ev_irq_crc_err,
    output wire          ev_irq_len_err,
    output wire          idle               // nothing in flight: no packet, no point (for the clock gate)
);
    wire        p_valid, p_ready;
    wire [18:0] p_range;
    wire [4:0]  p_flags;
    wire [7:0]  p_refl, p_beam;
    wire [15:0] p_signal, p_nir, p_col, p_frame_id;
    wire        p_ret, p_col_valid, p_marker, p_last, p_err;
    wire        ev_pkt_ok, ev_crc_err, ev_len_err, ev_type_err;
    wire        col_stb, ev_gap, ev_link_loss, x_fault;
    wire [15:0] col_meas_id, col_frame_id;
    wire        parser_idle, xyz_busy;

    lidar_pkt_parser u_parser (
        .clk, .rst_n,
        .cfg_profile, .cfg_ppc, .cfg_cpp, .cfg_crc_en,
        .s_tdata(s_axis_tdata), .s_tvalid(s_axis_tvalid),
        .s_tready(s_axis_tready), .s_tlast(s_axis_tlast),
        .m_valid(p_valid), .m_ready(p_ready),
        .m_range(p_range), .m_flags(p_flags), .m_refl(p_refl),
        .m_signal(p_signal), .m_nir(p_nir), .m_col(p_col), .m_beam(p_beam),
        .m_ret(p_ret), .m_col_valid(p_col_valid), .m_frame_id(p_frame_id),
        .m_marker(p_marker), .m_last(p_last), .m_err(p_err),
        .hdr_init_id(st_init_id), .hdr_prod_sn(st_prod_sn),
        .hdr_alert_flags(st_alert_flags), .hdr_status(st_hdr_status),
        .col_timestamp(st_col_timestamp),
        .col_stb, .col_meas_id, .col_frame_id,
        .ev_pkt_ok, .ev_crc_err, .ev_len_err, .ev_type_err,
        .idle(parser_idle)
    );

    lidar_seq_mon u_seq (
        .clk, .rst_n, .cfg_col_shift,
        .col_stb, .col_meas_id, .col_frame_id,
        .ev_gap, .cnt_lost_cols, .cnt_gaps, .cnt_reorder,
        .cnt_frames, .cnt_bad_frames, .cnt_lost_frames
    );

    lidar_link_wd u_wd (
        .clk, .rst_n, .cfg_timeout(cfg_wd_timeout),
        .word_stb(s_axis_tvalid && s_axis_tready),
        .link_up(st_link_up), .ev_link_loss, .cnt_link_loss
    );

    // words 3..5 travel beside the XYZ pipeline
    wire [31:0] w3 = {p_refl, p_flags, p_range};
    wire [31:0] w4 = {p_nir, p_signal};
    wire [31:0] w5 = {p_frame_id[7:0], p_err, p_marker, p_col_valid,
                      (p_range != 19'd0) && !p_marker, p_beam, p_ret, p_col[10:0]};

    localparam int META_W = 97;
    wire [META_W-1:0] x_meta;
    wire signed [31:0] x, y, z;
    wire              xo_valid, xo_ready;

    xyz_engine #(.META_W(META_W), .ENC_ROM(ENC_ROM), .PIPE_DSP(PIPE_DSP), .LOW_POWER(LOW_POWER)) u_xyz (
        .clk, .rst_n,
        .cfg_col_shift, .cfg_n_q4, .cfg_bx_q4, .cfg_bz_q4,
        .tbl_we, .tbl_addr, .tbl_wdata, .tbl_inject,
        .s_valid(p_valid), .s_ready(p_ready),
        .s_range(p_marker ? 19'd0 : p_range), .s_beam(p_beam), .s_col(p_col[10:0]),
        .s_meta({p_last, w5, w4, w3}),
        .m_valid(xo_valid), .m_ready(xo_ready),
        .m_x(x), .m_y(y), .m_z(z), .m_meta(x_meta), .m_fault(x_fault), .busy(xyz_busy)
    );

    // A point with a table fault is not a valid point.
    wire [31:0]  w5_out = x_meta[95:64] & ~(32'(x_fault) << 20);
    // record + TLAST + fault flag, as one word for the optional register slice
    wire [193:0] xo_word = {x_fault, x_meta[96], w5_out, x_meta[63:0], z, y, x};
    wire [193:0] out_word;
    wire         out_fault = out_word[193];

    generate
    if (OUT_SLICE) begin : g_slice
        // m_axis_tready now drives only this slice; the XYZ engine and the parser see a
        // registered ready (cuts the 1,106-load ready path found at 200/250 MHz).
        axis_skid #(.W(194)) u_out_slice (
            .clk, .rst_n,
            .s_data(xo_word),  .s_valid(xo_valid),      .s_ready(xo_ready),
            .m_data(out_word), .m_valid(m_axis_tvalid), .m_ready(m_axis_tready)
        );
    end else begin : g_wire
        assign out_word      = xo_word;
        assign m_axis_tvalid = xo_valid;
        assign xo_ready      = m_axis_tready;
    end
    endgenerate

    assign m_axis_tdata = out_word[191:0];
    wire   out_fire = m_axis_tvalid && m_axis_tready;
    assign ev_irq_gap       = ev_gap;
    assign ev_irq_link_loss = ev_link_loss;
    assign ev_irq_tbl_fault = out_fire && out_fault;
    assign ev_irq_crc_err   = ev_crc_err;
    assign ev_irq_len_err   = ev_len_err;
    assign irq = ev_gap || ev_link_loss || ev_crc_err || ev_len_err || (out_fire && out_fault);
    assign m_axis_tlast = out_word[192];
    assign idle = parser_idle && !xyz_busy && !xo_valid && !m_axis_tvalid;
    assign m_axis_tuser = out_word[160 + 23];

    always_ff @(posedge clk) begin
        if (ev_pkt_ok)   cnt_pkt_ok   <= cnt_pkt_ok   + 32'd1;
        if (ev_crc_err)  cnt_crc_err  <= cnt_crc_err  + 32'd1;
        if (ev_len_err)  cnt_len_err  <= cnt_len_err  + 32'd1;
        if (ev_type_err) cnt_type_err <= cnt_type_err + 32'd1;
        if (out_fire && m_axis_tdata[160 + 20])
            cnt_points <= cnt_points + 32'd1;
        if (out_fire && out_fault) begin
            cnt_tbl_fault <= cnt_tbl_fault + 32'd1;
            st_fault      <= 1'b1;
        end
        if (!rst_n) begin
            cnt_pkt_ok   <= '0;
            cnt_crc_err  <= '0;
            cnt_len_err  <= '0;
            cnt_type_err <= '0;
            cnt_points   <= '0;
            cnt_tbl_fault <= '0;
            st_fault      <= 1'b0;
        end
    end
endmodule
`default_nettype wire
