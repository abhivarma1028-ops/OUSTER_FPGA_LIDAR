// lidar_axi_wrap - plain Verilog shell around lidar_axi_top.
//
// The Vivado block design "module reference" needs a Verilog (or VHDL) top
// file. The design itself is SystemVerilog. This file adds no logic.
// The port names follow the Xilinx conventions, so Vivado finds the buses:
//   s_axi (AXI4-Lite), s_axis (AXI-Stream in), m_axis (AXI-Stream out).
// The attributes tie all three buses to fclk (clock out) and aresetn, so
// Vivado does not have to guess the clock of each bus.
`default_nettype none
module lidar_axi_wrap #(
    parameter ENC_ROM = "enc_rom.mem",
    parameter PIPE_DSP = 0,         // 0: build 01, 1: DSP registers by RTL, 2: DSP48E2 by hand
    parameter OUT_SLICE = 0,        // 1: register slice on the output stream
    parameter LOW_POWER = 0         // bit 0 data gating, bit 1 BRAM read enable, bit 2 core clock gate
) (
    // clk_in: the clock in (PS pl_clk0). The buses are on fclk, the clock out: with LOW_POWER bit 2 the
    // block makes fclk from clk_in with a BUFGCE that matches the gated core clock.
    // Do NOT name this input "aclk": Vivado then ties every AXI bus to it by name as well as to fclk
    // (BD 41-1732), the buses take the pl_clk0 clock domain and validate fails (BD 41-237).
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 clk_in CLK" *)
    input  wire         clk_in,
    // FREQ_HZ = pl_clk0 (PSU__CRL_APB__PL0_REF_CTRL__ACT_FREQMHZ 99.999001): change both together.
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 fclk CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_BUSIF s_axi:s_axis:m_axis, ASSOCIATED_RESET aresetn, FREQ_HZ 99999001" *)
    output wire         fclk,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 aresetn RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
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

    (* X_INTERFACE_INFO = "xilinx.com:signal:interrupt:1.0 irq INTERRUPT" *)
    (* X_INTERFACE_PARAMETER = "SENSITIVITY LEVEL_HIGH" *)
    output wire         irq
);
    lidar_axi_top #(.ENC_ROM(ENC_ROM), .PIPE_DSP(PIPE_DSP), .OUT_SLICE(OUT_SLICE),
                   .LOW_POWER(LOW_POWER[2:0])) u_top (
        .aclk(clk_in), .aresetn(aresetn),
        .s_axi_awaddr(s_axi_awaddr), .s_axi_awprot(s_axi_awprot), .s_axi_awvalid(s_axi_awvalid),
        .s_axi_awready(s_axi_awready), .s_axi_wdata(s_axi_wdata), .s_axi_wstrb(s_axi_wstrb),
        .s_axi_wvalid(s_axi_wvalid), .s_axi_wready(s_axi_wready), .s_axi_bresp(s_axi_bresp),
        .s_axi_bvalid(s_axi_bvalid), .s_axi_bready(s_axi_bready),
        .s_axi_araddr(s_axi_araddr), .s_axi_arprot(s_axi_arprot), .s_axi_arvalid(s_axi_arvalid),
        .s_axi_arready(s_axi_arready), .s_axi_rdata(s_axi_rdata), .s_axi_rresp(s_axi_rresp),
        .s_axi_rvalid(s_axi_rvalid), .s_axi_rready(s_axi_rready),
        .s_axis_tdata(s_axis_tdata), .s_axis_tkeep(s_axis_tkeep), .s_axis_tvalid(s_axis_tvalid),
        .s_axis_tready(s_axis_tready), .s_axis_tlast(s_axis_tlast),
        .m_axis_tdata(m_axis_tdata), .m_axis_tkeep(m_axis_tkeep), .m_axis_tvalid(m_axis_tvalid),
        .m_axis_tready(m_axis_tready), .m_axis_tlast(m_axis_tlast),
        .irq(irq), .fclk(fclk)
    );
endmodule
`default_nettype wire
