// crc64_w32 - CRC-64 next-state function, 32 data bits per clock.
//
// Polynomial 0x42F0E1EBA9EA3693 (ECMA-182), bit-reflected form
// 0xC96C5795D7870F42. Init = all ones. Final XOR = all ones.
// Ouster lidar packets (firmware 3.x) carry this CRC in the last 8 bytes.
//
// The word is little-endian: byte 0 of the packet is data[7:0].
// The module is combinational. The caller holds the CRC register.
`default_nettype none
module crc64_w32 (
    input  wire [63:0] crc_in,
    input  wire [31:0] data,
    output wire [63:0] crc_out
);
    localparam logic [63:0] POLY_REFL = 64'hC96C5795D7870F42;

    function automatic logic [63:0] step32(input logic [63:0] c, input logic [31:0] d);
        logic [63:0] r;
        r = c ^ {32'd0, d};
        for (int i = 0; i < 32; i++)
            r = r[0] ? ((r >> 1) ^ POLY_REFL) : (r >> 1);
        return r;
    endfunction

    assign crc_out = step32(crc_in, data);
endmodule
`default_nettype wire
