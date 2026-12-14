// lidar_csr - AXI4-Lite register block of the lidar core.
//
// Offset  Name          Access  Content
// 0x000   ID            RO      0x4C494441 ("LIDA")
// 0x004   VERSION       RO      0x00020000 (2 = with the zone monitor)
// 0x008   CTRL          RW      [0] enable input   [1] soft reset (write 1, clears itself)
//                               [2] clk_off: stop the core clock when enable = 0 and the core is empty
//                                   (only with LOW_POWER bit 2; clear it before a table write)
// 0x00C   CFG           RW      [1:0] profile  [3:2] col_shift  [4] crc_en
// 0x010   GEOM          RW      [8:0] pixels per column  [21:16] columns per packet
// 0x014   N_Q4          RW      [15:0] beam origin distance, 1/16 mm
// 0x018   BX_Q4         RW      [19:0] signed, 1/16 mm
// 0x01C   BZ_Q4         RW      [19:0] signed, 1/16 mm
// 0x020   WD_TIMEOUT    RW      link watchdog, clocks; 0 = off
// 0x024   IRQ_ENABLE    RW      [5:0] one bit per interrupt source
// 0x028   IRQ_STATUS    RW1C    [0] gap  [1] link loss  [2] table fault  [3] CRC error  [4] length error
//                               [5] zone alarm
// 0x02C   STATUS        RO      [0] link up  [1] table fault seen (sticky until reset)  [2] core clock off
// 0x030   TBL_ADDR      RW      [7:0] beam  [18:16] parity fault injection (test)
// 0x034   TBL_DATA0     RW      table word bits 31:0
// 0x038   TBL_DATA1     RW      table word bits 63:32
// 0x03C   TBL_DATA2     WO      table word bits 77:64; this write stores the entry
// 0x040   REPLAY_PERIOD RW      minimum clocks between packet starts; 0 = no pacing
// 0x080.. counters      RO      PKT_OK, CRC_ERR, LEN_ERR, TYPE_ERR, POINTS, LINK_LOSS, LOST_COLS,
//                               GAPS, REORDER, FRAMES, BAD_FRAMES, LOST_FRAMES, TBL_FAULT, PKTS_IN
// 0x0C0   HDR_INIT_ID   RO      0x0C4 PROD_SN_LO  0x0C8 [7:0] PROD_SN_HI [15:8] ALERT_FLAGS
// 0x0CC   HDR_STATUS    RO      0x0D0 COL_TS_LO   0x0D4 COL_TS_HI
// 0x100..0x2FF zone monitor (zone_monitor.sv): zone boxes, results, counts
//
// The interrupt output is a level: high while (IRQ_STATUS & IRQ_ENABLE) != 0.
`default_nettype none
module lidar_csr (
    input  wire         clk,
    input  wire         rst_n,

    // AXI4-Lite slave
    input  wire [11:0]  s_axi_awaddr,
    input  wire         s_axi_awvalid,
    output wire         s_axi_awready,
    input  wire [31:0]  s_axi_wdata,
    input  wire [3:0]   s_axi_wstrb,
    input  wire         s_axi_wvalid,
    output wire         s_axi_wready,
    output wire [1:0]   s_axi_bresp,
    output logic        s_axi_bvalid,
    input  wire         s_axi_bready,
    input  wire [11:0]  s_axi_araddr,
    input  wire         s_axi_arvalid,
    output wire         s_axi_arready,
    output logic [31:0] s_axi_rdata,
    output wire [1:0]   s_axi_rresp,
    output logic        s_axi_rvalid,
    input  wire         s_axi_rready,

    // configuration to the core
    output logic        cfg_enable,
    output logic        cfg_clk_off,
    output logic        soft_reset,         // one-clock pulse
    output logic [1:0]  cfg_profile,
    output logic [1:0]  cfg_col_shift,
    output logic        cfg_crc_en,
    output logic [8:0]  cfg_ppc,
    output logic [5:0]  cfg_cpp,
    output logic [15:0] cfg_n_q4,
    output logic [19:0] cfg_bx_q4,
    output logic [19:0] cfg_bz_q4,
    output logic [31:0] cfg_wd_timeout,
    output logic [31:0] cfg_replay_period,
    output logic        tbl_we,
    output logic [7:0]  tbl_addr,
    output logic [77:0] tbl_wdata,
    output logic [2:0]  tbl_inject,

    // status from the core
    input  wire         st_link_up,
    input  wire         st_fault,
    input  wire         st_clk_gated,
    input  wire [5:0]   ev_irq,             // {zone_alarm, len_err, crc_err, tbl_fault, link_loss, gap}
    input  wire [31:0]  cnt [14],
    input  wire [23:0]  st_init_id,
    input  wire [39:0]  st_prod_sn,
    input  wire [7:0]   st_alert_flags,
    input  wire [31:0]  st_hdr_status,
    input  wire [63:0]  st_col_timestamp,

    // zone monitor registers (byte offsets 0x100..0x2FF)
    output logic        zone_we,
    output logic [9:0]  zone_waddr,
    output logic [31:0] zone_wdata,
    output wire  [9:0]  zone_raddr,
    input  wire  [31:0] zone_rdata,

    output wire         irq
);
    logic [5:0]  irq_enable, irq_status;
    logic [63:0] tbl_lo;

    assign s_axi_bresp = 2'b00;
    assign s_axi_rresp = 2'b00;

    // ---- write channel: address and data are taken together ----
    wire wr_fire = s_axi_awvalid && s_axi_wvalid && !s_axi_bvalid;
    assign s_axi_awready = wr_fire;
    assign s_axi_wready  = wr_fire;
    wire [9:0] wa = s_axi_awaddr[11:2];
    wire full = (s_axi_wstrb == 4'hF);      // registers take full-word writes only

    // ---- read channel ----
    wire rd_fire = s_axi_arvalid && !s_axi_rvalid;
    assign s_axi_arready = rd_fire;
    wire [9:0] ra = s_axi_araddr[11:2];
    assign zone_raddr = ra;
    wire zone_wa = (wa >= 10'h040 && wa < 10'h0C0);

    always_ff @(posedge clk) begin
        soft_reset <= 1'b0;
        tbl_we     <= 1'b0;
        zone_we    <= 1'b0;
        irq_status <= irq_status | ev_irq;

        if (s_axi_bvalid && s_axi_bready) s_axi_bvalid <= 1'b0;
        if (wr_fire) begin
            s_axi_bvalid <= 1'b1;
            if (full && zone_wa) begin
                zone_we    <= 1'b1;
                zone_waddr <= wa;
                zone_wdata <= s_axi_wdata;
            end else if (full) begin
                unique case (wa)
                    10'h002: begin cfg_enable <= s_axi_wdata[0];  soft_reset <= s_axi_wdata[1];
                                   cfg_clk_off <= s_axi_wdata[2]; end
                    10'h003: begin cfg_profile <= s_axi_wdata[1:0];  cfg_col_shift <= s_axi_wdata[3:2];
                                   cfg_crc_en <= s_axi_wdata[4]; end
                    10'h004: begin cfg_ppc <= s_axi_wdata[8:0];  cfg_cpp <= s_axi_wdata[21:16]; end
                    10'h005: cfg_n_q4       <= s_axi_wdata[15:0];
                    10'h006: cfg_bx_q4      <= s_axi_wdata[19:0];
                    10'h007: cfg_bz_q4      <= s_axi_wdata[19:0];
                    10'h008: cfg_wd_timeout <= s_axi_wdata;
                    10'h009: irq_enable     <= s_axi_wdata[5:0];
                    // write 1 to clear; an event in the same clock is kept
                    10'h00A: irq_status     <= (irq_status & ~s_axi_wdata[5:0]) | ev_irq;
                    10'h00C: begin tbl_addr <= s_axi_wdata[7:0];  tbl_inject <= s_axi_wdata[18:16]; end
                    10'h00D: tbl_lo[31:0]   <= s_axi_wdata;
                    10'h00E: tbl_lo[63:32]  <= s_axi_wdata;
                    10'h00F: begin tbl_wdata <= {s_axi_wdata[13:0], tbl_lo};  tbl_we <= 1'b1; end
                    10'h010: cfg_replay_period <= s_axi_wdata;
                    default: ;
                endcase
            end
        end

        if (s_axi_rvalid && s_axi_rready) s_axi_rvalid <= 1'b0;
        if (rd_fire) begin
            s_axi_rvalid <= 1'b1;
            s_axi_rdata  <= '0;
            if (ra >= 10'h020 && ra < 10'h02E) begin
                s_axi_rdata <= cnt[ra[3:0]];
            end else if (ra >= 10'h040 && ra < 10'h0C0) begin
                s_axi_rdata <= zone_rdata;
            end else begin
                unique case (ra)
                    10'h000: s_axi_rdata <= 32'h4C49_4441;
                    10'h001: s_axi_rdata <= 32'h0002_0000;
                    10'h002: s_axi_rdata <= {29'd0, cfg_clk_off, 1'b0, cfg_enable};
                    10'h003: s_axi_rdata <= {27'd0, cfg_crc_en, cfg_col_shift, cfg_profile};
                    10'h004: s_axi_rdata <= {10'd0, cfg_cpp, 7'd0, cfg_ppc};
                    10'h005: s_axi_rdata <= {16'd0, cfg_n_q4};
                    10'h006: s_axi_rdata <= {12'd0, cfg_bx_q4};
                    10'h007: s_axi_rdata <= {12'd0, cfg_bz_q4};
                    10'h008: s_axi_rdata <= cfg_wd_timeout;
                    10'h009: s_axi_rdata <= {26'd0, irq_enable};
                    10'h00A: s_axi_rdata <= {26'd0, irq_status};
                    10'h00B: s_axi_rdata <= {29'd0, st_clk_gated, st_fault, st_link_up};
                    10'h00C: s_axi_rdata <= {13'd0, tbl_inject, 8'd0, tbl_addr};
                    10'h00D: s_axi_rdata <= tbl_lo[31:0];
                    10'h00E: s_axi_rdata <= tbl_lo[63:32];
                    10'h010: s_axi_rdata <= cfg_replay_period;
                    10'h030: s_axi_rdata <= {8'd0, st_init_id};
                    10'h031: s_axi_rdata <= st_prod_sn[31:0];
                    10'h032: s_axi_rdata <= {16'd0, st_alert_flags, st_prod_sn[39:32]};
                    10'h033: s_axi_rdata <= st_hdr_status;
                    10'h034: s_axi_rdata <= st_col_timestamp[31:0];
                    10'h035: s_axi_rdata <= st_col_timestamp[63:32];
                    default: ;
                endcase
            end
        end

        if (!rst_n) begin
            s_axi_bvalid      <= 1'b0;
            s_axi_rvalid      <= 1'b0;
            s_axi_rdata       <= '0;
            cfg_enable        <= 1'b0;
            cfg_clk_off       <= 1'b0;
            soft_reset        <= 1'b0;
            cfg_profile       <= '0;
            cfg_col_shift     <= 2'd1;
            cfg_crc_en        <= 1'b0;
            cfg_ppc           <= 9'd128;
            cfg_cpp           <= 6'd16;
            cfg_n_q4          <= '0;
            cfg_bx_q4         <= '0;
            cfg_bz_q4         <= '0;
            cfg_wd_timeout    <= '0;
            cfg_replay_period <= '0;
            irq_enable        <= '0;
            irq_status        <= '0;
            tbl_we            <= 1'b0;
            zone_we           <= 1'b0;
            zone_waddr        <= '0;
            zone_wdata        <= '0;
            tbl_addr          <= '0;
            tbl_wdata         <= '0;
            tbl_inject        <= '0;
            tbl_lo            <= '0;
        end
    end

    assign irq = |(irq_status & irq_enable);
endmodule
`default_nettype wire
