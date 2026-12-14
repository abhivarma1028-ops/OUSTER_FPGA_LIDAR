// lidar_link_wd - link watchdog.
//
// The sensor sends packets all the time (640 per second in the 1024x10 mode).
// If no input word arrives for cfg_timeout clocks, the link is down.
// The watchdog arms on the first word after reset. cfg_timeout = 0 turns it off.
`default_nettype none
module lidar_link_wd (
    input  wire         clk,
    input  wire         rst_n,
    input  wire [31:0]  cfg_timeout,        // clocks without data before "link down"
    input  wire         word_stb,           // one input word accepted
    output logic        link_up,
    output logic        ev_link_loss,       // pulse when the link goes down
    output logic [31:0] cnt_link_loss
);
    logic [31:0] idle;

    always_ff @(posedge clk) begin
        ev_link_loss <= 1'b0;
        if (word_stb) begin
            idle    <= '0;
            link_up <= 1'b1;
        end else if (link_up && cfg_timeout != 32'd0) begin
            idle <= idle + 32'd1;
            if (idle + 32'd1 >= cfg_timeout) begin
                link_up       <= 1'b0;
                ev_link_loss  <= 1'b1;
                cnt_link_loss <= cnt_link_loss + 32'd1;
            end
        end
        if (!rst_n) begin
            idle          <= '0;
            link_up       <= 1'b0;
            ev_link_loss  <= 1'b0;
            cnt_link_loss <= '0;
        end
    end
endmodule
`default_nettype wire
