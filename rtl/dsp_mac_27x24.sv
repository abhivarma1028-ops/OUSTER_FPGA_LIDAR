// dsp_mac_27x24 - p = a * b + c with two hand-placed DSP48E2 blocks.
//
// Optimization method B (after build 01): the DSPs are instantiated directly,
// so every register is chosen here and not left to synthesis.
//
//   a : 27 bit signed   -> port A of both DSPs (the multiplier takes 27 bits)
//   b : 24 bit signed   -> too wide for port B (18 bit signed), so it is split:
//          b_lo = b[16:0]   17 bits, unsigned (bit 17 of port B = 0 keeps it positive)
//          b_hi = b[23:17]   7 bits, signed (sign-extended to 18)
//   c : 48 bit signed   -> port C of the low DSP
//
//   low DSP : P_lo = a * b_lo + c                       (OPMODE: X=M, Y=M, Z=C)
//   high DSP: P_hi = a * b_hi + (P_lo >>> 17)           (OPMODE: X=M, Y=M, Z=PCIN>>17)
//   result  : p = { P_hi[34:0], P_lo[16:0] }            (52 bits)
//
// Why it is correct: a*b + c = a*b_hi*2^17 + (a*b_lo + c)
//                            = (a*b_hi + (P_lo >>> 17)) * 2^17 + P_lo[16:0]
//
// Registers (all inside the DSPs except two small fabric registers):
//   low : AREG=1, BREG=1, CREG=1, MREG=1, PREG=1
//   high: AREG=2, BREG=2,          MREG=1, PREG=1   (one stage later, to meet P_lo on the cascade)
//   fabric: c is delayed one clock before port C; P_lo[16:0] is delayed one clock to meet P_hi.
// Latency: 4 clocks from a, b, c to p. ce stalls every register (the XYZ pipeline stalls as one unit).
//
// Range limit: the low DSP holds a * b_lo + c in its 48-bit signed P register. a * b_lo is at most
// 2^43 in size, so |c| must stay below 2^47 - 2^43 (checked by the assertion below; the XYZ engine
// uses |c| < 2^45). Found by the unit test (sim_dsp/), which wrapped for c near 2^47.
`default_nettype none
module dsp_mac_27x24 (
    input  wire                clk,
    input  wire                ce,
    input  wire signed [26:0]  a,
    input  wire signed [23:0]  b,
    input  wire signed [47:0]  c,
    output wire signed [51:0]  p
);
    // ---- fabric registers ----
    logic signed [47:0] c_d;        // C must reach port C one clock after A and B
    logic        [16:0] plo_d;      // low 17 bits, delayed to meet the high DSP result
    wire         [47:0] p_lo, p_hi, pc_lo;

    always_ff @(posedge clk)
        if (ce) begin
            c_d   <= c;
            plo_d <= p_lo[16:0];
        end

    wire [29:0] a30   = {{3{a[26]}}, a};
    wire [17:0] b_lo  = {1'b0, b[16:0]};
    wire [17:0] b_hi  = {{11{b[23]}}, b[23:17]};

    // OPMODE = {W[8:7], Z[6:4], Y[3:2], X[1:0]}
    localparam logic [8:0] OPM_LO = {2'b00, 3'b011, 2'b01, 2'b01};  // Z = C,          X = Y = M
    localparam logic [8:0] OPM_HI = {2'b00, 3'b101, 2'b01, 2'b01};  // Z = PCIN >> 17, X = Y = M

    DSP48E2 #(
        .AREG(1), .ACASCREG(1), .BREG(1), .BCASCREG(1), .CREG(1), .DREG(0), .ADREG(0),
        .MREG(1), .PREG(1),
        .OPMODEREG(0), .ALUMODEREG(0), .INMODEREG(0), .CARRYINREG(0), .CARRYINSELREG(0),
        .AMULTSEL("A"), .BMULTSEL("B"), .PREADDINSEL("A"), .A_INPUT("DIRECT"), .B_INPUT("DIRECT"),
        .USE_MULT("MULTIPLY"), .USE_SIMD("ONE48"), .USE_PATTERN_DETECT("NO_PATDET")
    ) u_lo (
        .CLK(clk),
        .A(a30), .B(b_lo), .C(c_d), .D(27'd0), .CARRYIN(1'b0),
        .ACIN(30'd0), .BCIN(18'd0), .PCIN(48'd0), .CARRYCASCIN(1'b0), .MULTSIGNIN(1'b0),
        .OPMODE(OPM_LO), .ALUMODE(4'b0000), .INMODE(5'b00000), .CARRYINSEL(3'b000),
        .CEA1(1'b0), .CEA2(ce), .CEB1(1'b0), .CEB2(ce), .CEC(ce), .CED(1'b0), .CEAD(1'b0),
        .CEM(ce), .CEP(ce), .CEALUMODE(1'b0), .CECTRL(1'b0), .CEINMODE(1'b0), .CECARRYIN(1'b0),
        .RSTA(1'b0), .RSTB(1'b0), .RSTC(1'b0), .RSTD(1'b0), .RSTM(1'b0), .RSTP(1'b0),
        .RSTALLCARRYIN(1'b0), .RSTALUMODE(1'b0), .RSTCTRL(1'b0), .RSTINMODE(1'b0),
        .P(p_lo), .PCOUT(pc_lo),
        .ACOUT(), .BCOUT(), .CARRYCASCOUT(), .CARRYOUT(), .MULTSIGNOUT(), .OVERFLOW(),
        .PATTERNBDETECT(), .PATTERNDETECT(), .UNDERFLOW(), .XOROUT()
    );

    DSP48E2 #(
        .AREG(2), .ACASCREG(2), .BREG(2), .BCASCREG(2), .CREG(0), .DREG(0), .ADREG(0),
        .MREG(1), .PREG(1),
        .OPMODEREG(0), .ALUMODEREG(0), .INMODEREG(0), .CARRYINREG(0), .CARRYINSELREG(0),
        .AMULTSEL("A"), .BMULTSEL("B"), .PREADDINSEL("A"), .A_INPUT("DIRECT"), .B_INPUT("DIRECT"),
        .USE_MULT("MULTIPLY"), .USE_SIMD("ONE48"), .USE_PATTERN_DETECT("NO_PATDET")
    ) u_hi (
        .CLK(clk),
        .A(a30), .B(b_hi), .C(48'd0), .D(27'd0), .CARRYIN(1'b0),
        .ACIN(30'd0), .BCIN(18'd0), .PCIN(pc_lo), .CARRYCASCIN(1'b0), .MULTSIGNIN(1'b0),
        .OPMODE(OPM_HI), .ALUMODE(4'b0000), .INMODE(5'b00000), .CARRYINSEL(3'b000),
        .CEA1(ce), .CEA2(ce), .CEB1(ce), .CEB2(ce), .CEC(1'b0), .CED(1'b0), .CEAD(1'b0),
        .CEM(ce), .CEP(ce), .CEALUMODE(1'b0), .CECTRL(1'b0), .CEINMODE(1'b0), .CECARRYIN(1'b0),
        .RSTA(1'b0), .RSTB(1'b0), .RSTC(1'b0), .RSTD(1'b0), .RSTM(1'b0), .RSTP(1'b0),
        .RSTALLCARRYIN(1'b0), .RSTALUMODE(1'b0), .RSTCTRL(1'b0), .RSTINMODE(1'b0),
        .P(p_hi), .PCOUT(),
        .ACOUT(), .BCOUT(), .CARRYCASCOUT(), .CARRYOUT(), .MULTSIGNOUT(), .OVERFLOW(),
        .PATTERNBDETECT(), .PATTERNDETECT(), .UNDERFLOW(), .XOROUT()
    );

    assign p = {p_hi[34:0], plo_d};

    // synthesis translate_off
    always @(posedge clk)
        if (ce && !$isunknown(c))
            assert (c < (48'sd1 <<< 46) && c > -(48'sd1 <<< 46))
                else $error("dsp_mac_27x24: |c| = %0d is outside the safe range (< 2^46)", c);
    // synthesis translate_on
endmodule
`default_nettype wire
