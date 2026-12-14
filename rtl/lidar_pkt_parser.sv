// lidar_pkt_parser - Ouster lidar UDP payload parser (firmware 2.x/3.x
// "non-legacy" packet format).
//
// Input : AXI-Stream, 32-bit little-endian words, one UDP payload per
//         packet (TLAST on the last word). All Ouster fields align to 32 bits.
// Output: one beat per return of each pixel ("point beat").
//
// Packet = header (8 words)
//        + cfg_cpp columns x [column header (3 words) + cfg_ppc pixels]
//        + footer (8 words, the last 2 words are the CRC-64).
//
// Profiles (cfg_profile):
//   0 = RNG19_RFL8_SIG16_NIR16_DUAL  4 words/pixel, 2 beats/pixel
//   1 = RNG19_RFL8_SIG16_NIR16       3 words/pixel, 1 beat/pixel
//   2 = RNG15_RFL8_NIR8              1 word/pixel,  1 beat/pixel
//
// Packet status is in-band. The parser holds the last point beat of a
// packet until the footer is checked. That beat has m_last = 1 and
// m_err = 1 if the CRC or the length is wrong. A truncated packet ends
// with a marker beat (m_marker = 1, m_last = 1, m_err = 1).
// A packet with packet_type != 1 is dropped and makes no beats.
`default_nettype none
module lidar_pkt_parser (
    input  wire         clk,
    input  wire         rst_n,

    // configuration (static while packets flow)
    input  wire [1:0]   cfg_profile,
    input  wire [8:0]   cfg_ppc,        // pixels per column, 1..256
    input  wire [5:0]   cfg_cpp,        // columns per packet, 1..63
    input  wire         cfg_crc_en,

    // UDP payload in
    input  wire [31:0]  s_tdata,
    input  wire         s_tvalid,
    output wire         s_tready,
    input  wire         s_tlast,

    // point beats out
    output wire         m_valid,
    input  wire         m_ready,
    output wire [18:0]  m_range,        // mm
    output wire [4:0]   m_flags,
    output wire [7:0]   m_refl,
    output wire [15:0]  m_signal,
    output wire [15:0]  m_nir,
    output wire [15:0]  m_col,          // measurement id
    output wire [7:0]   m_beam,         // pixel index in the column
    output wire         m_ret,          // 0 = first return, 1 = second
    output wire         m_col_valid,    // column status bit 0
    output wire [15:0]  m_frame_id,
    output wire         m_marker,       // error marker, no point data
    output wire         m_last,         // last beat of the packet
    output wire         m_err,          // valid with m_last

    // latched header fields and event pulses
    output logic [23:0] hdr_init_id,
    output logic [39:0] hdr_prod_sn,
    output logic [7:0]  hdr_alert_flags,
    output logic [31:0] hdr_status,     // header word 4 (shutdown/shot limiting)
    output logic [63:0] col_timestamp,
    // one pulse per column header, for the lost-packet monitor
    output logic        col_stb,
    output logic [15:0] col_meas_id,
    output logic [15:0] col_frame_id,
    (* mark_debug = "true" *) output logic        ev_pkt_ok,
    (* mark_debug = "true" *) output logic        ev_crc_err,
    (* mark_debug = "true" *) output logic        ev_len_err,
    output logic        ev_type_err,
    output wire         idle            // between packets, output slot empty
);
    localparam logic [1:0] PROF_DUAL = 2'd0, PROF_SINGLE = 2'd1, PROF_LB = 2'd2;

    typedef enum logic [2:0] {S_HDR, S_COL, S_PIX, S_FTR, S_DROP, S_MARK} state_t;
    (* mark_debug = "true", fsm_encoding = "none" *) state_t state;   // ILA: keep the 3-bit code readable

    typedef struct packed {
        logic [18:0] range;
        logic [4:0]  flags;
        logic [7:0]  refl;
        logic [15:0] signal;
        logic [15:0] nir;
        logic [15:0] col;
        logic [7:0]  beam;
        logic        ret;
        logic        col_valid;
        logic [15:0] frame_id;
        logic        marker;
        logic        last;
    } beat_t;

    logic [2:0]  wcnt;                  // word index in header/column header/footer
    logic [1:0]  pw;                    // word index in the pixel
    logic [8:0]  pix;                   // pixel index in the column
    logic [5:0]  col_i;                 // column index in the packet
    logic [31:0] w0, w1, w2;            // earlier words of the pixel
    logic [15:0] frame_id;
    logic [15:0] meas_id;
    logic        col_ok;
    logic [63:0] crc;
    logic [31:0] crc_lo;
    wire  [63:0] crc_next;

    // output slot
    beat_t o_beat, o_beat2;
    logic  o_valid, o_second;
    logic  ftr_done, ftr_err;

    wire [1:0] wpp_m1 = (cfg_profile == PROF_DUAL)   ? 2'd3 :
                        (cfg_profile == PROF_SINGLE) ? 2'd2 : 2'd0;
    wire last_pw   = (pw == wpp_m1);
    wire last_pix  = (pix == cfg_ppc - 9'd1);
    wire last_col  = (col_i == cfg_cpp - 6'd1);

    // The last beat of a packet waits for the footer check.
    wire o_wait   = o_beat.last && !o_beat.marker && !ftr_done;
    assign m_valid = o_valid && !o_wait;
    wire o_fire    = m_valid && m_ready;
    wire slot_free = !o_valid || (o_fire && !o_second);

    // No input is accepted during reset.
    assign s_tready = !rst_n ? 1'b0 :
                      (state == S_MARK) ? 1'b0 :
                      (state == S_PIX && last_pw) ? slot_free : 1'b1;
    wire s_fire = s_tvalid && s_tready;

    // The first word of a packet starts the CRC from all ones.
    wire [63:0] crc_cur = (state == S_HDR && wcnt == 3'd0) ? 64'hFFFF_FFFF_FFFF_FFFF : crc;
    crc64_w32 u_crc (.crc_in(crc_cur), .data(s_tdata), .crc_out(crc_next));

    // pixel decode, valid on the last word of the pixel
    beat_t px1, px2;
    always_comb begin
        px1 = '0;
        px1.col       = meas_id;
        px1.beam      = pix[7:0];
        px1.col_valid = col_ok;
        px1.frame_id  = frame_id;
        px2 = px1;
        px2.ret = 1'b1;
        unique case (cfg_profile)
            PROF_DUAL: begin
                px1.range  = w0[18:0];  px1.flags = w0[23:19];  px1.refl = w0[31:24];
                px1.signal = w2[15:0];  px1.nir   = s_tdata[15:0];
                px2.range  = w1[18:0];  px2.flags = w1[23:19];  px2.refl = w1[31:24];
                px2.signal = w2[31:16]; px2.nir   = s_tdata[15:0];
            end
            PROF_SINGLE: begin
                px1.range  = w0[18:0];  px1.flags = w0[23:19];  px1.refl = w1[7:0];
                px1.signal = w1[31:16]; px1.nir   = s_tdata[15:0];
            end
            default: begin  // PROF_LB: range in 8 mm units, NIR in 16-count units
                px1.range  = {1'b0, s_tdata[14:0], 3'b000};
                px1.flags  = {4'b0, s_tdata[15]};
                px1.refl   = s_tdata[23:16];
                px1.nir    = {4'b0, s_tdata[31:24], 4'b0};
            end
        endcase
    end

    wire dual      = (cfg_profile == PROF_DUAL);
    wire pkt_last_pix = last_pix && last_col;
    wire ftr_end   = (state == S_FTR) && (wcnt == 3'd7);
    wire crc_bad   = cfg_crc_en && ({s_tdata, crc_lo} != ~crc);
    // TLAST anywhere except the last footer word ends the packet early.
    wire early_last = s_fire && s_tlast && !ftr_end &&
                      (state != S_DROP) && !(state == S_HDR && wcnt == 3'd0 && s_tdata[15:0] != 16'd1);

    always_ff @(posedge clk) begin
        ev_pkt_ok   <= 1'b0;
        ev_crc_err  <= 1'b0;
        ev_len_err  <= 1'b0;
        ev_type_err <= 1'b0;
        col_stb     <= 1'b0;

        // ---- output slot ----
        if (o_fire) begin
            if (o_second) begin
                o_beat   <= o_beat2;
                o_second <= 1'b0;
            end else begin
                o_valid  <= 1'b0;
            end
            if (o_beat.last) ftr_done <= 1'b0;
        end

        // ---- input side ----
        if (state == S_MARK) begin
            // truncated packet: send a marker when the slot is free
            if (slot_free) begin
                o_valid       <= 1'b1;
                o_second      <= 1'b0;
                o_beat        <= '0;
                o_beat.marker <= 1'b1;
                o_beat.last   <= 1'b1;
                ftr_err       <= 1'b1;
                state         <= S_HDR;
                wcnt          <= '0;
            end
        end else if (s_fire) begin
            if (early_last) begin
                ev_len_err <= 1'b1;
                wcnt       <= '0;
                if (state == S_FTR) begin
                    // all pixels are in; release the held beat with an error
                    ftr_done <= 1'b1;
                    ftr_err  <= 1'b1;
                    state    <= S_HDR;
                end else begin
                    state    <= S_MARK;
                end
            end else begin
                unique case (state)
                    S_HDR: begin
                        wcnt <= wcnt + 3'd1;
                        crc  <= crc_next;
                        unique case (wcnt)
                            3'd0: begin
                                frame_id <= s_tdata[31:16];
                                if (s_tdata[15:0] != 16'd1) begin
                                    ev_type_err <= 1'b1;
                                    wcnt        <= '0;
                                    state       <= s_tlast ? S_HDR : S_DROP;
                                end
                            end
                            3'd1: begin
                                hdr_init_id      <= s_tdata[23:0];
                                hdr_prod_sn[7:0] <= s_tdata[31:24];
                            end
                            3'd2: hdr_prod_sn[39:8] <= s_tdata;
                            3'd3: hdr_alert_flags   <= s_tdata[7:0];
                            3'd4: hdr_status        <= s_tdata;
                            3'd7: begin
                                state <= S_COL;
                                wcnt  <= '0;
                                col_i <= '0;
                            end
                            default: ;
                        endcase
                    end
                    S_COL: begin
                        crc  <= crc_next;
                        wcnt <= wcnt + 3'd1;
                        unique case (wcnt)
                            3'd0: col_timestamp[31:0]  <= s_tdata;
                            3'd1: col_timestamp[63:32] <= s_tdata;
                            default: begin
                                meas_id <= s_tdata[15:0];
                                col_ok  <= s_tdata[16];
                                col_stb      <= 1'b1;
                                col_meas_id  <= s_tdata[15:0];
                                col_frame_id <= frame_id;
                                state   <= S_PIX;
                                wcnt    <= '0;
                                pix     <= '0;
                                pw      <= '0;
                            end
                        endcase
                    end
                    S_PIX: begin
                        crc <= crc_next;
                        unique case (pw)
                            2'd0: w0 <= s_tdata;
                            2'd1: w1 <= s_tdata;
                            default: w2 <= s_tdata;
                        endcase
                        if (last_pw) begin
                            pw            <= '0;
                            pix           <= pix + 9'd1;
                            o_valid       <= 1'b1;
                            o_beat        <= px1;
                            o_beat.last   <= pkt_last_pix && !dual;
                            o_second      <= dual;
                            o_beat2       <= px2;
                            o_beat2.last  <= pkt_last_pix;
                            if (last_pix) begin
                                col_i <= col_i + 6'd1;
                                state <= last_col ? S_FTR : S_COL;
                            end
                        end else begin
                            pw <= pw + 2'd1;
                        end
                    end
                    S_FTR: begin
                        wcnt <= wcnt + 3'd1;
                        if (wcnt < 3'd6) crc <= crc_next;
                        if (wcnt == 3'd6) crc_lo <= s_tdata;
                        if (wcnt == 3'd7) begin
                            wcnt     <= '0;
                            ftr_done <= 1'b1;
                            ftr_err  <= crc_bad || !s_tlast;
                            if (!s_tlast) begin
                                ev_len_err <= 1'b1;         // packet too long
                                state      <= S_DROP;
                            end else begin
                                if (crc_bad) ev_crc_err <= 1'b1;
                                else         ev_pkt_ok  <= 1'b1;
                                state <= S_HDR;
                            end
                        end
                    end
                    S_DROP: begin
                        if (s_tlast) state <= S_HDR;
                    end
                    default: state <= S_HDR;
                endcase
            end
        end

        if (!rst_n) begin
            state    <= S_HDR;
            wcnt     <= '0;
            pw       <= '0;
            pix      <= '0;
            col_i    <= '0;
            o_valid  <= 1'b0;
            o_second <= 1'b0;
            ftr_done <= 1'b0;
            ftr_err  <= 1'b0;
            frame_id <= '0;
            meas_id  <= '0;
            col_ok   <= 1'b0;
            hdr_init_id     <= '0;
            hdr_prod_sn     <= '0;
            hdr_alert_flags <= '0;
            hdr_status      <= '0;
            col_timestamp   <= '0;
            ev_pkt_ok       <= 1'b0;
            ev_crc_err      <= 1'b0;
            ev_len_err      <= 1'b0;
            ev_type_err     <= 1'b0;
            col_stb         <= 1'b0;
            col_meas_id     <= '0;
            col_frame_id    <= '0;
        end
    end

    assign idle        = (state == S_HDR) && (wcnt == 3'd0) && !o_valid;

    assign m_range     = o_beat.range;
    assign m_flags     = o_beat.flags;
    assign m_refl      = o_beat.refl;
    assign m_signal    = o_beat.signal;
    assign m_nir       = o_beat.nir;
    assign m_col       = o_beat.col;
    assign m_beam      = o_beat.beam;
    assign m_ret       = o_beat.ret;
    assign m_col_valid = o_beat.col_valid;
    assign m_frame_id  = o_beat.frame_id;
    assign m_marker    = o_beat.marker;
    assign m_last      = o_beat.last;
    assign m_err       = o_beat.last && ftr_err;
endmodule
`default_nettype wire
