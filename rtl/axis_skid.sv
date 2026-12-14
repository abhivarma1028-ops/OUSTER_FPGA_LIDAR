// axis_skid - register slice (skid buffer) for a valid/ready stream.
//
// Two data registers: "main" drives the output, "skid" is a spare. s_ready comes
// from a flip-flop (!skid_valid), so there is NO combinational path from m_ready
// to s_ready. That cuts a long ready chain (here: the DMA's tready, which used to
// reach 1,106 clock-enable pins in one clock).
//
// Full throughput (one word per clock), no word lost, none duplicated, order kept.
// Latency: one clock. Cost: 2 x W flip-flops.
`default_nettype none
module axis_skid #(
    parameter int W = 8
) (
    input  wire          clk,
    input  wire          rst_n,
    input  wire [W-1:0]  s_data,
    input  wire          s_valid,
    output wire          s_ready,
    output logic [W-1:0] m_data,
    output logic         m_valid,
    input  wire          m_ready
);
    logic [W-1:0] skid_data;
    logic         skid_valid;

    assign s_ready = !skid_valid;                       // from a flip-flop

    always_ff @(posedge clk) begin
        if (!m_valid || m_ready) begin                  // the output register is free, or empties now
            if (skid_valid) begin                       //   the spare word goes first
                m_data     <= skid_data;
                m_valid    <= 1'b1;
                skid_valid <= 1'b0;
            end else begin                              //   else the input goes straight through
                m_data     <= s_data;
                m_valid    <= s_valid;
            end
        end else if (s_valid && s_ready) begin          // output stuck and a word arrives:
            skid_data  <= s_data;                       //   park it in the spare register
            skid_valid <= 1'b1;
        end
        if (!rst_n) begin
            m_valid    <= 1'b0;
            skid_valid <= 1'b0;
        end
    end
endmodule
`default_nettype wire
