// xyz_engine - range + beam + column -> Cartesian X, Y, Z. Fixed point.
//
// Ouster geometry (sensor documentation, "Lidar Range to XYZ"):
//   x = (r - n) * cos(th_enc + th_az) * cos(phi) + bx * cos(th_enc)
//   y = (r - n) * sin(th_enc + th_az) * cos(phi) + bx * sin(th_enc)
//   z = (r - n) * sin(phi) + bz
//
// The angle sum is factorized, so no CORDIC and no per-pixel table:
//   cos(th_enc + th_az) * cos(phi) = ce * A - se * B
//   sin(th_enc + th_az) * cos(phi) = se * A + ce * B
// with per-column  ce = cos(th_enc), se = sin(th_enc)      (ROM, 2048 entries)
// and  per-beam    A = cos(th_az)cos(phi), B = sin(th_az)cos(phi),
//                  S = sin(phi)                             (RAM, 256 entries)
//
// Formats: coefficients are signed Q2.24. Lengths are in 1/16 mm (Q.4).
// A point with range 0 ("no return") gives x = y = z = 0.
//
// Fault detection: each coefficient in the beam table has a parity bit.
// A point that reads a damaged entry is not sent as a point: x = y = z = 0
// and m_fault = 1. A wrong coefficient never makes a point in a wrong place.
// tbl_inject flips the stored parity bits, to test this path.
// Latency: 6 clocks (PIPE_DSP = 0), 8 clocks (PIPE_DSP = 1) or 10 clocks (PIPE_DSP = 2).
// LOW_POWER changes only which registers load; the latency and the points stay the same.
// The pipeline stalls as one unit on back-pressure.
//
// PIPE_DSP = 1 is the DSP-friendly form (optimization after build 01, DRC DPOP-3/4):
//   - stage 3 products get a second register (DSP MREG + PREG),
//   - stage 5 is split: multiply (MREG), then multiply result + offset (PREG, C port).
// PIPE_DSP = 2 (optimization method B): stage 3 as in PIPE_DSP = 1; stage 5 uses hand-placed
//   DSP48E2 blocks (dsp_mac_27x24: 2 DSPs per axis, cascade, MREG and PREG, latency 4), and the
//   rounding constant goes into the DSP C port, so stage 6 is a shift only.
// The arithmetic is the same, so the output is bit-identical to PIPE_DSP = 0.
`default_nettype none
module xyz_engine #(
    parameter int    META_W   = 8,
    parameter string ENC_ROM  = "enc_rom.mem",  // 2048 lines: {se[25:0], ce[25:0]} hex
    parameter int    PIPE_DSP = 0,              // 0: build 01, 1: DSP registers by RTL, 2: DSP48E2 by hand
    parameter bit [2:0] LOW_POWER = 3'b000      // [0] data gating of stages 2..N, [1] table read only on s_valid
) (
    input  wire                 clk,
    input  wire                 rst_n,

    // geometry configuration
    input  wire [1:0]           cfg_col_shift,  // 0: 2048 columns, 1: 1024, 2: 512
    input  wire [15:0]          cfg_n_q4,       // beam origin distance n, unsigned Q.4 mm
    input  wire signed [19:0]   cfg_bx_q4,      // beam_to_lidar[0,3], Q.4 mm
    input  wire signed [19:0]   cfg_bz_q4,      // z offset, Q.4 mm
    // beam table write port: {S, B, A}
    input  wire                 tbl_we,
    input  wire [7:0]           tbl_addr,
    input  wire [77:0]          tbl_wdata,
    input  wire [2:0]           tbl_inject,     // test: store wrong parity for {S, B, A}

    input  wire                 s_valid,
    output wire                 s_ready,
    input  wire [18:0]          s_range,
    input  wire [7:0]           s_beam,
    input  wire [10:0]          s_col,
    input  wire [META_W-1:0]    s_meta,

    output wire                 m_valid,
    input  wire                 m_ready,
    output logic signed [31:0]  m_x,            // Q.4 mm
    output logic signed [31:0]  m_y,
    output logic signed [31:0]  m_z,
    output wire [META_W-1:0]    m_meta,
    output logic                m_fault,        // the beam table entry of this point is damaged
    output wire                 busy            // a point is in the pipeline
);
    localparam int CW = 26;         // coefficient width, Q2.24
    localparam int CF = 24;         // coefficient fraction bits
    localparam int NS = (PIPE_DSP == 2) ? 10 : (PIPE_DSP == 1) ? 8 : 6;   // pipeline stages

    (* mark_debug = "true" *) logic [NS-1:0]       vld;
    logic [META_W-1:0]   meta [NS];
    wire  ce_pipe = !vld[NS-1] || m_ready;
    assign s_ready = ce_pipe;
    assign m_valid = vld[NS-1];
    assign m_meta  = meta[NS-1];
    assign busy    = |vld;

    // ---- low power (LOW_POWER) ----
    // en[k] is the load enable of the registers of stage k+1. Without low power it is ce_pipe:
    // every stage loads every clock, also when it only copies a bubble.
    // [1] stage 1 (the two table reads + r1) loads only when a point comes in: the BRAM read
    //     enable is low in the gaps between points, so the BRAM does not read.
    // [0] stages 2..N load only when the stage before holds a point: a bubble does not toggle
    //     the data registers, and the DSP inputs stay still.
    // vld still moves every clock (ce_pipe). The data of a stage without a point is old data;
    // nobody reads it (m_valid = 0), so the output points are the same in all modes.
    localparam bit LP_DG   = LOW_POWER[0];
    localparam bit LP_BRAM = LOW_POWER[1];
    wire [NS-1:0] en;
    assign en[0] = ce_pipe && (!LP_BRAM || s_valid);
    for (genvar k = 1; k < NS; k++) begin : g_en
        assign en[k] = ce_pipe && (!LP_DG || vld[k-1]);
    end

    // ---- tables ----
    logic [2*CW-1:0] enc_rom [2048];
    logic [3*CW+2:0] beam_ram [256];        // {parity S, B, A, S, B, A}
    initial $readmemh(ENC_ROM, enc_rom);

    wire [2:0] wr_parity = {^tbl_wdata[3*CW-1:2*CW], ^tbl_wdata[2*CW-1:CW], ^tbl_wdata[CW-1:0]} ^ tbl_inject;
    always_ff @(posedge clk)
        if (tbl_we) beam_ram[tbl_addr] <= {wr_parity, tbl_wdata};

    wire [10:0] enc_idx = s_col << cfg_col_shift;

    // ---- stage 1: table read ----
    logic [2*CW-1:0] enc_q;
    logic [3*CW+2:0] beam_q;
    wire             par_bad = (^beam_q[CW-1:0]        != beam_q[3*CW])   ||
                               (^beam_q[2*CW-1:CW]     != beam_q[3*CW+1]) ||
                               (^beam_q[3*CW-1:2*CW]   != beam_q[3*CW+2]);
    logic            f2, f3, f4, f5;        // fault flag beside the data
    logic [18:0]     r1;
    // ---- stage 2: table output register, r' = r - n ----
    logic signed [CW-1:0] ce2, se2, a2, b2, s2;
    logic signed [23:0]   rp2;
    logic                 nz2;
    // ---- stage 3: direction products and origin offsets ----
    logic signed [2*CW-1:0] p_ca, p_sb, p_sa, p_cb;
    logic signed [CW+19:0]  ox3, oy3;
    logic signed [CW-1:0]   s3;
    logic signed [23:0]     rp3;
    logic                   nz3;
    // ---- stage 4: direction ----
    logic signed [CW:0]     dx4, dy4;
    logic signed [CW-1:0]   s4;
    logic signed [CW+19:0]  ox4, oy4;
    logic signed [23:0]     rp4;
    logic                   nz4;
    // ---- stage 5: range products ----
    logic signed [51:0]     mx5, my5, mz5;
    logic                   nz5;

    wire signed [2*CW:0] dxs = (p_ca - p_sb) + (1 <<< (CF-1));
    wire signed [2*CW:0] dys = (p_sa + p_cb) + (1 <<< (CF-1));
    wire signed [51:0]   bz_al = $signed({{8{cfg_bz_q4[19]}}, cfg_bz_q4, 24'd0});
    wire signed [51:0]   half  = 52'sd1 <<< (CF-1);
    wire signed [51:0]   xs = mx5 + half;
    wire signed [51:0]   ys = my5 + half;
    wire signed [51:0]   zs = mz5 + half;

    generate
    if (PIPE_DSP == 0) begin : g_base
        always_ff @(posedge clk) begin
            if (ce_pipe) vld <= {vld[NS-2:0], s_valid};
            // meta is a pure delay line: it keeps ONE enable (ce_pipe), so Vivado can pack it into
            // shift-register LUTs (SRL). Per-stage enables here cost 1,105 flip-flops (power_compare lp3).
            if (ce_pipe) begin
                meta[0] <= s_meta;
                for (int i = 1; i < NS; i++) meta[i] <= meta[i-1];
            end

            if (en[0]) begin   // 1
                enc_q  <= enc_rom[enc_idx];
                beam_q <= beam_ram[s_beam];
                r1     <= s_range;
            end
            if (en[1]) begin   // 2
                ce2 <= enc_q[CW-1:0];
                se2 <= enc_q[2*CW-1:CW];
                a2  <= beam_q[CW-1:0];
                b2  <= beam_q[2*CW-1:CW];
                s2  <= beam_q[3*CW-1:2*CW];
                rp2 <= $signed({1'b0, r1, 4'd0}) - $signed({8'd0, cfg_n_q4});
                nz2 <= (r1 != 19'd0);
                f2  <= (r1 != 19'd0) && par_bad;
            end
            if (en[2]) begin   // 3
                p_ca <= ce2 * a2;  //stage 3
                p_sb <= se2 * b2;
                p_sa <= se2 * a2;
                p_cb <= ce2 * b2;
                ox3  <= cfg_bx_q4 * ce2;  //stage 3
                oy3  <= cfg_bx_q4 * se2;
                s3   <= s2;
                rp3  <= rp2;
                nz3  <= nz2;
                f3   <= f2;
            end
            if (en[3]) begin   // 4
                dx4 <= dxs[CF +: CW+1];
                dy4 <= dys[CF +: CW+1];
                s4  <= s3;
                ox4 <= ox3;
                oy4 <= oy3;
                rp4 <= rp3;
                nz4 <= nz3;
                f4  <= f3;
            end
            if (en[4]) begin   // 5
                mx5 <= rp4 * dx4 + ox4;  //Stage 5
                my5 <= rp4 * dy4 + oy4;
                mz5 <= rp4 * s4  + bz_al;
                nz5 <= nz4;
                f5  <= f4;
            end
            if (en[5]) begin   // 6
                m_x <= (nz5 && !f5) ? 32'(xs >>> CF) : 32'sd0;
                m_y <= (nz5 && !f5) ? 32'(ys >>> CF) : 32'sd0;
                m_z <= (nz5 && !f5) ? 32'(zs >>> CF) : 32'sd0;
                m_fault <= f5;
            end
            if (!rst_n) vld <= '0;
        end
    end else if (PIPE_DSP == 1) begin : g_dsp
        // ---- extra registers of the DSP form ----
        logic signed [2*CW-1:0] q_ca, q_sb, q_sa, q_cb;     // stage 3b: products, second register
        logic signed [CW+19:0]  ox3b, oy3b;
        logic signed [CW-1:0]   s3b;
        logic signed [23:0]     rp3b;
        logic                   nz3b, f3b;
        (* use_dsp = "yes" *) logic signed [51:0] mxm, mym, mzm;   // stage 5a: products only
        logic signed [CW+19:0]  ox5a, oy5a;
        logic                   nz5a, f5a;
        wire signed [2*CW:0] dxs_d = (q_ca - q_sb) + (1 <<< (CF-1));
        wire signed [2*CW:0] dys_d = (q_sa + q_cb) + (1 <<< (CF-1));

        always_ff @(posedge clk) begin
            if (ce_pipe) vld <= {vld[NS-2:0], s_valid};
            // meta is a pure delay line: it keeps ONE enable (ce_pipe), so Vivado can pack it into
            // shift-register LUTs (SRL). Per-stage enables here cost 1,105 flip-flops (power_compare lp3).
            if (ce_pipe) begin
                meta[0] <= s_meta;
                for (int i = 1; i < NS; i++) meta[i] <= meta[i-1];
            end

            if (en[0]) begin   // 1
                enc_q  <= enc_rom[enc_idx];
                beam_q <= beam_ram[s_beam];
                r1     <= s_range;
            end
            if (en[1]) begin   // 2
                ce2 <= enc_q[CW-1:0];
                se2 <= enc_q[2*CW-1:CW];
                a2  <= beam_q[CW-1:0];
                b2  <= beam_q[2*CW-1:CW];
                s2  <= beam_q[3*CW-1:2*CW];
                rp2 <= $signed({1'b0, r1, 4'd0}) - $signed({8'd0, cfg_n_q4});
                nz2 <= (r1 != 19'd0);
                f2  <= (r1 != 19'd0) && par_bad;
            end
            if (en[2]) begin   // 3: products (DSP MREG)
                p_ca <= ce2 * a2;
                p_sb <= se2 * b2;
                p_sa <= se2 * a2;
                p_cb <= ce2 * b2;
                ox3  <= cfg_bx_q4 * ce2;
                oy3  <= cfg_bx_q4 * se2;
                s3   <= s2;
                rp3  <= rp2;
                nz3  <= nz2;
                f3   <= f2;
            end
            if (en[3]) begin   // 3b: second product register (DSP PREG)
                q_ca <= p_ca;
                q_sb <= p_sb;
                q_sa <= p_sa;
                q_cb <= p_cb;
                ox3b <= ox3;
                oy3b <= oy3;
                s3b  <= s3;
                rp3b <= rp3;
                nz3b <= nz3;
                f3b  <= f3;
            end
            if (en[4]) begin   // 4: direction
                dx4 <= dxs_d[CF +: CW+1];
                dy4 <= dys_d[CF +: CW+1];
                s4  <= s3b;
                ox4 <= ox3b;
                oy4 <= oy3b;
                rp4 <= rp3b;
                nz4 <= nz3b;
                f4  <= f3b;
            end
            if (en[5]) begin   // 5a: range times direction (DSP MREG)
                mxm  <= rp4 * dx4;
                mym  <= rp4 * dy4;
                mzm  <= rp4 * s4;
                ox5a <= ox4;
                oy5a <= oy4;
                nz5a <= nz4;
                f5a  <= f4;
            end
            if (en[6]) begin   // 5b: plus the origin offset (DSP C port, PREG)
                mx5 <= mxm + ox5a;
                my5 <= mym + oy5a;
                mz5 <= mzm + bz_al;
                nz5 <= nz5a;
                f5  <= f5a;
            end
            if (en[7]) begin   // 6
                m_x <= (nz5 && !f5) ? 32'(xs >>> CF) : 32'sd0;
                m_y <= (nz5 && !f5) ? 32'(ys >>> CF) : 32'sd0;
                m_z <= (nz5 && !f5) ? 32'(zs >>> CF) : 32'sd0;
                m_fault <= f5;
            end
            if (!rst_n) vld <= '0;
        end
    end else begin : g_prim
        // ---- method B: stage 3 as g_dsp, stage 5 by hand-placed DSP48E2 ----
        logic signed [2*CW-1:0] q_ca, q_sb, q_sa, q_cb;
        logic signed [CW+19:0]  ox3b, oy3b;
        logic signed [CW-1:0]   s3b;
        logic signed [23:0]     rp3b;
        logic                   nz3b, f3b;
        logic signed [47:0]     cx4, cy4;       // offset + rounding constant, for the DSP C port
        logic [3:0]             nz_d, f_d;      // side signals for the 4 clocks of stage 5
        wire  signed [51:0]     px, py, pz;
        wire signed [2*CW:0] dxs_p = (q_ca - q_sb) + (1 <<< (CF-1));
        wire signed [2*CW:0] dys_p = (q_sa + q_cb) + (1 <<< (CF-1));
        wire signed [47:0]   cz = 48'(bz_al + half);         // configuration: constant while running

        dsp_mac_27x24 u_mx (.clk, .ce(ce_pipe), .a(dx4), .b(rp4), .c(cx4), .p(px));
        dsp_mac_27x24 u_my (.clk, .ce(ce_pipe), .a(dy4), .b(rp4), .c(cy4), .p(py));
        dsp_mac_27x24 u_mz (.clk, .ce(ce_pipe), .a(27'(s4)), .b(rp4), .c(cz),  .p(pz));

        always_ff @(posedge clk) begin
            if (ce_pipe) vld <= {vld[NS-2:0], s_valid};
            // meta is a pure delay line: it keeps ONE enable (ce_pipe), so Vivado can pack it into
            // shift-register LUTs (SRL). Per-stage enables here cost 1,105 flip-flops (power_compare lp3).
            if (ce_pipe) begin
                meta[0] <= s_meta;
                for (int i = 1; i < NS; i++) meta[i] <= meta[i-1];
            end

            if (en[0]) begin   // 1
                enc_q  <= enc_rom[enc_idx];
                beam_q <= beam_ram[s_beam];
                r1     <= s_range;
            end
            if (en[1]) begin   // 2
                ce2 <= enc_q[CW-1:0];
                se2 <= enc_q[2*CW-1:CW];
                a2  <= beam_q[CW-1:0];
                b2  <= beam_q[2*CW-1:CW];
                s2  <= beam_q[3*CW-1:2*CW];
                rp2 <= $signed({1'b0, r1, 4'd0}) - $signed({8'd0, cfg_n_q4});
                nz2 <= (r1 != 19'd0);
                f2  <= (r1 != 19'd0) && par_bad;
            end
            if (en[2]) begin   // 3: products (DSP MREG)
                p_ca <= ce2 * a2;
                p_sb <= se2 * b2;
                p_sa <= se2 * a2;
                p_cb <= ce2 * b2;
                ox3  <= cfg_bx_q4 * ce2;
                oy3  <= cfg_bx_q4 * se2;
                s3   <= s2;
                rp3  <= rp2;
                nz3  <= nz2;
                f3   <= f2;
            end
            if (en[3]) begin   // 3b: second product register (DSP PREG)
                q_ca <= p_ca;
                q_sb <= p_sb;
                q_sa <= p_sa;
                q_cb <= p_cb;
                ox3b <= ox3;
                oy3b <= oy3;
                s3b  <= s3;
                rp3b <= rp3;
                nz3b <= nz3;
                f3b  <= f3;
            end
            if (en[4]) begin   // 4: direction, and offset + rounding constant for the C port
                dx4 <= dxs_p[CF +: CW+1];
                dy4 <= dys_p[CF +: CW+1];
                s4  <= s3b;
                cx4 <= 48'(ox3b) + 48'(half);
                cy4 <= 48'(oy3b) + 48'(half);
                rp4 <= rp3b;
                nz4 <= nz3b;
                f4  <= f3b;
            end
            // 5: four clocks inside dsp_mac_27x24 (stages 6..9 of vld); the side signals wait the
            //    same time. These 8 flags and the DSP registers move on ce_pipe (no data gating).
            if (ce_pipe) begin
                nz_d <= {nz_d[2:0], nz4};
                f_d  <= {f_d[2:0],  f4};
            end
            if (en[NS-1]) begin   // 6: the rounding constant is already in the DSP result: shift only
                m_x <= (nz_d[3] && !f_d[3]) ? 32'(px >>> CF) : 32'sd0;
                m_y <= (nz_d[3] && !f_d[3]) ? 32'(py >>> CF) : 32'sd0;
                m_z <= (nz_d[3] && !f_d[3]) ? 32'(pz >>> CF) : 32'sd0;
                m_fault <= f_d[3];
            end
            if (!rst_n) vld <= '0;
        end
    end
    endgenerate
endmodule
`default_nettype wire
