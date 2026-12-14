// lidar_clk_gate - coarse clock gate for the lidar core (LOW_POWER bit 2).
//
// When the software stops the core (CTRL.enable = 0) and asks for the clock to
// go off (CTRL.clk_off = 1), this block waits until the core is empty and then
// stops the core clock. The register block, the input control, the packer and
// the zone monitor stay on aclk, so the bus still works while the core sleeps.
//
//          +--------+
//   aclk --+->| BUFGCE |  CE = 1  ----> fclk: CSR, input control, packer, zones
//          |  +--------+
//          |  +--------+
//          +->| BUFGCE |  CE = ce ----> gclk: parser, XYZ, sequence monitor, watchdog
//             +--------+
// The two buffers are in PARALLEL (siblings), not in a chain, and their nets share one
// CLOCK_DELAY_GROUP (vivado/lidar_clk_gate.xdc). So fclk and gclk arrive at the same time and the
// paths between the CSR and the core have almost no clock skew. (First version: aclk drove the
// fabric directly and one BUFGCE drove the core: the core clock came ~1 ns late, ~400 paths failed
// hold by up to 0.93 ns, power_compare lp7, 2026-12-13.)
//
// Rules:
//   - The clock stops only when the core is idle for IDLE_CLKS clocks in a row.
//     Then the last counter updates and event pulses are done.
//   - The clock starts again when clk_off goes to 0, when enable goes to 1,
//     or when a core reset is asked (force_on).
//   - With the clock off, the core holds its state: counters and status keep
//     their values and can be read. The link watchdog does not count.
//   - Software must clear clk_off before it writes the beam table (the table
//     RAM is in the core). The table write comes many clocks after that bus
//     write, so the clock is on again in time.
//
// In synthesis the gate is a BUFGCE (glitch-free, CE synchronous to aclk).
// In simulation it is a latch + AND, the classic glitch-free gate.
`default_nettype none
module lidar_clk_gate #(
    parameter int IDLE_CLKS = 8
) (
    input  wire   clk,          // aclk, free running
    input  wire   rst_n,        // bus reset: clock on
    input  wire   req_off,      // software asks for clock off (clk_off && !enable)
    input  wire   force_on,     // a core reset is in progress
    input  wire   idle,         // from the core (gated domain): nothing in flight
    output wire   fclk,         // free clock for the logic around the core (same delay as gclk)
    output wire   gclk,         // gated clock to the core
    output logic  gated         // status: the core clock is off
);
    localparam int CW = $clog2(IDLE_CLKS + 1);
    (* mark_debug = "true" *) logic [CW-1:0] idle_cnt;
    (* mark_debug = "true" *) logic          ce = 1'b1;  // starts on (also the FPGA INIT value)

    // The control flip-flops are on fclk too: aclk itself then drives only the two buffers.
    always_ff @(posedge fclk) begin
        if (!req_off || force_on || !idle) idle_cnt <= '0;
        else if (idle_cnt != CW'(IDLE_CLKS)) idle_cnt <= idle_cnt + 1'b1;
        ce    <= !(req_off && !force_on && idle_cnt == CW'(IDLE_CLKS));
        gated <= !ce;
        if (!rst_n) begin
            idle_cnt <= '0;
            ce       <= 1'b1;
            gated    <= 1'b0;
        end
    end

`ifdef SYNTHESIS
    BUFGCE #(.CE_TYPE("SYNC")) u_bufg_free (.I(clk), .CE(1'b1), .O(fclk));
    BUFGCE #(.CE_TYPE("SYNC")) u_bufgce    (.I(clk), .CE(ce),   .O(gclk));
`else
    assign fclk = clk;
    logic ce_l;
    always_latch if (!clk) ce_l = ce;
    assign gclk = clk & ce_l;
`endif
endmodule
`default_nettype wire
