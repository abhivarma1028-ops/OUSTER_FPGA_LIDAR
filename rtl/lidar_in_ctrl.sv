// lidar_in_ctrl - input control and packet replay pacing.
//
// On the board, the ARM plays a recording into the core through an AXI DMA
// (32-bit stream). This block:
//   - holds the stream while the core is disabled,
//   - paces the packets: a packet can start only cfg_period clocks after the
//     start of the previous packet. With the sensor's real period, the core
//     sees the recording at the real rate. cfg_period = 0 means full speed.
//   - counts the packets.
// A packet is never stalled in the middle by the pacer.
`default_nettype none
module lidar_in_ctrl (
    input  wire         clk,
    input  wire         rst_n,
    input  wire         cfg_enable,
    input  wire [31:0]  cfg_period,

    input  wire [31:0]  s_tdata,
    input  wire         s_tvalid,
    output wire         s_tready,
    input  wire         s_tlast,

    output wire [31:0]  m_tdata,
    output wire         m_tvalid,
    input  wire         m_tready,
    output wire         m_tlast,

    output logic [31:0] cnt_pkts_in
);
    logic        in_pkt;        // a packet is in flight
    logic [31:0] timer;         // clocks until the next packet can start
    wire  gate = cfg_enable && (in_pkt || timer == 32'd0);

    assign m_tdata  = s_tdata;
    assign m_tlast  = s_tlast;
    assign m_tvalid = s_tvalid && gate;
    assign s_tready = m_tready && gate;
    wire fire = s_tvalid && s_tready;

    always_ff @(posedge clk) begin
        if (timer != 32'd0) timer <= timer - 32'd1;
        if (fire) begin
            if (!in_pkt) begin
                // first word of a packet: start the period (this clock counts as 1)
                timer <= (cfg_period > 32'd1) ? cfg_period - 32'd1 : 32'd0;
                cnt_pkts_in <= cnt_pkts_in + 32'd1;
            end
            in_pkt <= !s_tlast;
        end
        if (!rst_n) begin
            in_pkt      <= 1'b0;
            timer       <= '0;
            cnt_pkts_in <= '0;
        end
    end
endmodule
`default_nettype wire
