// pt_axis_pack - 192-bit point records to a 64-bit AXI-Stream for the AXI DMA.
//
// One record becomes three 64-bit beats, low word first:
//   beat 0 = {y, x}   beat 1 = {word 3, z}   beat 2 = {word 5, word 4}
// TLAST comes on beat 2 of the last record of a packet, so one DMA transfer
// holds one lidar packet (24 bytes per record).
`default_nettype none
module pt_axis_pack (
    input  wire          clk,
    input  wire          rst_n,

    input  wire [191:0]  s_tdata,
    input  wire          s_tvalid,
    output wire          s_tready,
    input  wire          s_tlast,

    output wire [63:0]   m_tdata,
    output wire [7:0]    m_tkeep,
    output wire          m_tvalid,
    input  wire          m_tready,
    output wire          m_tlast
);
    logic [1:0] idx;            // beat of the record, 0..2

    assign m_tvalid = s_tvalid;
    assign m_tkeep  = 8'hFF;
    assign m_tdata  = (idx == 2'd0) ? s_tdata[63:0] :
                      (idx == 2'd1) ? s_tdata[127:64] : s_tdata[191:128];
    assign m_tlast  = s_tlast && (idx == 2'd2);
    // the record leaves the source with its third beat
    assign s_tready = m_tready && (idx == 2'd2);

    always_ff @(posedge clk) begin
        if (m_tvalid && m_tready) idx <= (idx == 2'd2) ? 2'd0 : idx + 2'd1;
        if (!rst_n) idx <= 2'd0;
    end
endmodule
`default_nettype wire
