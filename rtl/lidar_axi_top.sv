// lidar_axi_top - the lidar core as a block for a Zynq / Kria block design.
//
//   s_axi   AXI4-Lite    registers (lidar_csr)
//   s_axis  AXI-Stream   UDP payloads, 32 bit (from an AXI DMA, or later from an Ethernet MAC)
//   m_axis  AXI-Stream   point records, 64 bit (to an AXI DMA)
//   irq     level        to the processor
//
// The port names follow the Xilinx conventions, so the IP packager finds the
// three bus interfaces by itself. One clock, one active-low reset.
`default_nettype none
module lidar_axi_top #(
    parameter string ENC_ROM = "enc_rom.mem",
    parameter int    PIPE_DSP = 0,
    parameter bit    OUT_SLICE = 1'b0,
    // LOW_POWER: [0] data gating of the XYZ stages, [1] table (BRAM) read only for a point,
    //            [2] core clock gate (BUFGCE) while the core is stopped. 0 = build 10.
    parameter bit [2:0] LOW_POWER = 3'b000
) (
    input  wire         aclk,
    input  wire         aresetn,

    input  wire [11:0]  s_axi_awaddr,
    input  wire [2:0]   s_axi_awprot,
    input  wire         s_axi_awvalid,
    output wire         s_axi_awready,
    input  wire [31:0]  s_axi_wdata,
    input  wire [3:0]   s_axi_wstrb,
    input  wire         s_axi_wvalid,
    output wire         s_axi_wready,
    output wire [1:0]   s_axi_bresp,
    output wire         s_axi_bvalid,
    input  wire         s_axi_bready,
    input  wire [11:0]  s_axi_araddr,
    input  wire [2:0]   s_axi_arprot,
    input  wire         s_axi_arvalid,
    output wire         s_axi_arready,
    output wire [31:0]  s_axi_rdata,
    output wire [1:0]   s_axi_rresp,
    output wire         s_axi_rvalid,
    input  wire         s_axi_rready,

    input  wire [31:0]  s_axis_tdata,
    input  wire [3:0]   s_axis_tkeep,
    input  wire         s_axis_tvalid,
    output wire         s_axis_tready,
    input  wire         s_axis_tlast,

    output wire [63:0]  m_axis_tdata,
    output wire [7:0]   m_axis_tkeep,
    output wire         m_axis_tvalid,
    input  wire         m_axis_tready,
    output wire         m_axis_tlast,

    output wire         irq,
    // free clock out: aclk, or (LOW_POWER bit 2) the free sibling buffer of the gated core clock.
    // In the block design, clock the DMA, the SmartConnects and the PS AXI ports from fclk, so the
    // whole AXI system and the core clock come from matched buffers (no skew at the block's ports).
    output wire         fclk
);
    // ---- registers ----
    (* mark_debug = "true" *) wire         cfg_enable, soft_reset, cfg_crc_en, cfg_clk_off;
    wire [1:0]   cfg_profile, cfg_col_shift;
    wire [8:0]   cfg_ppc;
    wire [5:0]   cfg_cpp;
    wire [15:0]  cfg_n_q4;
    wire [19:0]  cfg_bx_q4, cfg_bz_q4;
    wire [31:0]  cfg_wd_timeout, cfg_replay_period;
    wire         tbl_we;
    wire [7:0]   tbl_addr;
    wire [77:0]  tbl_wdata;
    wire [2:0]   tbl_inject;
    (* mark_debug = "true" *) wire         st_link_up, st_fault, st_clk_gated, core_idle;
    wire [5:0]   ev_irq;
    wire         zone_we;
    wire [9:0]   zone_waddr, zone_raddr;
    wire [31:0]  zone_wdata, zone_rdata;
    wire [31:0]  cnt [14];
    wire [23:0]  st_init_id;
    wire [39:0]  st_prod_sn;
    wire [7:0]   st_alert_flags;
    wire [31:0]  st_hdr_status;
    wire [63:0]  st_col_timestamp;

    // The core restarts on the bus reset and on a soft reset from the register block.
    logic core_rst_n;
    wire  core_clk;             // aclk, or the gated clock (LOW_POWER bit 2)
    wire  clk;                  // the clock of everything around the core: aclk, or the free sibling of core_clk

    generate
    if (LOW_POWER[2]) begin : g_cg
        // The core may be asleep when the soft reset comes: hold the core reset for 8 clocks
        // and keep the clock on during that time, so the core sees the reset.
        logic [3:0] rst_hold;
        always_ff @(posedge clk) begin
            if (soft_reset)            rst_hold <= 4'd8;
            else if (rst_hold != 4'd0) rst_hold <= rst_hold - 4'd1;
            core_rst_n <= aresetn && !soft_reset && (rst_hold == 4'd0);
            if (!aresetn) rst_hold <= '0;
        end
        lidar_clk_gate u_cg (
            .clk(aclk), .rst_n(aresetn),
            .req_off(cfg_clk_off && !cfg_enable),
            .force_on(soft_reset || rst_hold != 4'd0 || !core_rst_n),
            .idle(core_idle),
            .fclk(clk), .gclk(core_clk), .gated(st_clk_gated)
        );
    end else begin : g_nocg
        always_ff @(posedge aclk) core_rst_n <= aresetn && !soft_reset;
        assign clk          = aclk;
        assign core_clk     = aclk;
        assign st_clk_gated = 1'b0;
    end
    endgenerate

    lidar_csr u_csr (
        .clk(clk), .rst_n(aresetn),
        .s_axi_awaddr, .s_axi_awvalid, .s_axi_awready,
        .s_axi_wdata, .s_axi_wstrb, .s_axi_wvalid, .s_axi_wready,
        .s_axi_bresp, .s_axi_bvalid, .s_axi_bready,
        .s_axi_araddr, .s_axi_arvalid, .s_axi_arready,
        .s_axi_rdata, .s_axi_rresp, .s_axi_rvalid, .s_axi_rready,
        .cfg_enable, .cfg_clk_off, .soft_reset, .cfg_profile, .cfg_col_shift, .cfg_crc_en,
        .cfg_ppc, .cfg_cpp, .cfg_n_q4, .cfg_bx_q4, .cfg_bz_q4,
        .cfg_wd_timeout, .cfg_replay_period,
        .tbl_we, .tbl_addr, .tbl_wdata, .tbl_inject,
        .st_link_up, .st_fault, .st_clk_gated, .ev_irq, .cnt,
        .st_init_id, .st_prod_sn, .st_alert_flags, .st_hdr_status, .st_col_timestamp,
        .zone_we, .zone_waddr, .zone_wdata, .zone_raddr, .zone_rdata,
        .irq
    );

    // ---- input control and replay pacing ----
    wire [31:0] in_tdata;
    (* mark_debug = "true" *) wire        in_tvalid, in_tready, in_tlast;   // ILA probes (debug build)

    lidar_in_ctrl u_in (
        .clk(clk), .rst_n(core_rst_n),
        .cfg_enable, .cfg_period(cfg_replay_period),
        .s_tdata(s_axis_tdata), .s_tvalid(s_axis_tvalid), .s_tready(s_axis_tready), .s_tlast(s_axis_tlast),
        .m_tdata(in_tdata), .m_tvalid(in_tvalid), .m_tready(in_tready), .m_tlast(in_tlast),
        .cnt_pkts_in(cnt[13])
    );

    // ---- core ----
    wire [191:0] pt_tdata;
    (* mark_debug = "true" *) wire         pt_tvalid, pt_tready, pt_tlast;

    lidar_core #(.ENC_ROM(ENC_ROM), .PIPE_DSP(PIPE_DSP), .OUT_SLICE(OUT_SLICE),
                 .LOW_POWER(LOW_POWER)) u_core (
        .clk(core_clk), .rst_n(core_rst_n),
        .cfg_profile, .cfg_ppc, .cfg_cpp, .cfg_crc_en, .cfg_col_shift,
        .cfg_n_q4, .cfg_bx_q4, .cfg_bz_q4,
        .tbl_we, .tbl_addr, .tbl_wdata, .tbl_inject, .cfg_wd_timeout,
        .s_axis_tdata(in_tdata), .s_axis_tvalid(in_tvalid), .s_axis_tready(in_tready), .s_axis_tlast(in_tlast),
        .m_axis_tdata(pt_tdata), .m_axis_tvalid(pt_tvalid), .m_axis_tready(pt_tready),
        .m_axis_tlast(pt_tlast), .m_axis_tuser(),
        .st_init_id, .st_prod_sn, .st_alert_flags, .st_hdr_status, .st_col_timestamp,
        .cnt_pkt_ok(cnt[0]), .cnt_crc_err(cnt[1]), .cnt_len_err(cnt[2]), .cnt_type_err(cnt[3]),
        .cnt_points(cnt[4]),
        .st_link_up, .st_fault,
        .cnt_link_loss(cnt[5]), .cnt_lost_cols(cnt[6]), .cnt_gaps(cnt[7]), .cnt_reorder(cnt[8]),
        .cnt_frames(cnt[9]), .cnt_bad_frames(cnt[10]), .cnt_lost_frames(cnt[11]), .cnt_tbl_fault(cnt[12]),
        .irq(),
        .ev_irq_gap(ev_irq[0]), .ev_irq_link_loss(ev_irq[1]), .ev_irq_tbl_fault(ev_irq[2]),
        .ev_irq_crc_err(ev_irq[3]), .ev_irq_len_err(ev_irq[4]),
        .idle(core_idle)
    );

    // ---- 3D zone monitor: watches the records, never stalls them ----
    zone_monitor #(.NZ(8)) u_zone (
        .clk(clk), .cfg_rst_n(aresetn), .rst_n(core_rst_n),
        .we(zone_we), .waddr(zone_waddr), .wdata(zone_wdata),
        .raddr(zone_raddr), .rdata(zone_rdata),
        .rec_fire(pt_tvalid && pt_tready), .rec(pt_tdata),
        .ev_alarm(ev_irq[5])
    );

    // ---- point records to the DMA ----
    pt_axis_pack u_pack (
        .clk(clk), .rst_n(core_rst_n),
        .s_tdata(pt_tdata), .s_tvalid(pt_tvalid), .s_tready(pt_tready), .s_tlast(pt_tlast),
        .m_tdata(m_axis_tdata), .m_tkeep(m_axis_tkeep), .m_tvalid(m_axis_tvalid),
        .m_tready(m_axis_tready), .m_tlast(m_axis_tlast)
    );

    assign fclk = clk;

    // unused bus signals
    wire unused = &{1'b0, s_axi_awprot, s_axi_arprot, s_axis_tkeep};
endmodule
`default_nettype wire
