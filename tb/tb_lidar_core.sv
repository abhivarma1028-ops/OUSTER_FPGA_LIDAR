// tb_lidar_core - directed SystemVerilog testbench for waveform study.
//
// A small sensor (4 beams, 2 columns per packet, dual return) keeps a whole
// packet visible in one waveform window. The testbench checks itself:
//   - parsed fields: exact compare
//   - X, Y, Z: compare with a real-number (floating point) calculation
//   - SVA: ../uvm/tb/lidar_sva.sv on the ports, lidar_parser_sva.sv on the parser
//
// Scenarios (signal "scenario" shows the name in the waveform):
//   1 good packet            5 packet too long
//   2 back-pressure          6 packet that is not a lidar packet
//   3 CRC error              7 reset in the middle of a packet
//   4 truncated packet       8 recovery: good packet after all of that
//   9 lost packet            10 beam table fault, then repair
//   11 link loss (watchdog)
`timescale 1ns/1ps
module tb_lidar_core;
    localparam int  PPC = 4;            // beams (pixels per column)
    localparam int  CPP = 2;            // columns per packet
    localparam int  WIDTH = 1024;       // columns per frame
    localparam int  COLW = 3 + 4 * PPC; // words per column, dual return
    localparam int  EXPW = 8 + CPP * COLW + 8;
    localparam real PI = 3.14159265358979323846;
    localparam real N_MM = 16.721, BX_MM = 16.721, BZ_MM = 0.0;
    localparam real ALT_DEG [PPC] = '{15.0, 5.0, -5.0, -15.0};
    localparam real AZ_DEG  [PPC] = '{3.0, 1.0, -1.0, -3.0};
    localparam int  TOL = 2;            // allowed XYZ difference, in 1/16 mm

    // ---- clock, reset ----
    logic clk = 1'b0, rst_n = 1'b0;
    always #2.5 clk = ~clk;             // 200 MHz

    // ---- DUT signals ----
    logic [31:0]  s_tdata = '0;
    logic         s_tvalid = 1'b0, s_tlast = 1'b0;
    wire          s_tready;
    wire [191:0]  m_tdata;
    wire          m_tvalid, m_tlast, m_tuser;
    logic         m_tready = 1'b1;
    logic         tbl_we = 1'b0;
    logic [7:0]   tbl_addr = '0;
    logic [77:0]  tbl_wdata = '0;
    logic         cfg_crc_en = 1'b1;
    wire [31:0]   cnt_pkt_ok, cnt_crc_err, cnt_len_err, cnt_type_err, cnt_points;
    // reliability
    logic [2:0]   tbl_inject = '0;
    logic [31:0]  cfg_wd_timeout = '0;
    wire          st_link_up, st_fault, irq;
    wire [31:0]   cnt_link_loss, cnt_lost_cols, cnt_gaps, cnt_reorder;
    wire [31:0]   cnt_frames, cnt_bad_frames, cnt_lost_frames, cnt_tbl_fault;

    lidar_core #(.ENC_ROM("../rtl/enc_rom.mem")) dut (
        .clk, .rst_n,
        .cfg_profile(2'd0), .cfg_ppc(9'(PPC)), .cfg_cpp(6'(CPP)), .cfg_crc_en,
        .cfg_col_shift(2'd1),
        .cfg_n_q4(16'($rtoi(N_MM * 16.0 + 0.5))),
        .cfg_bx_q4(20'($rtoi(BX_MM * 16.0 + 0.5))),
        .cfg_bz_q4(20'($rtoi(BZ_MM * 16.0 + 0.5))),
        .tbl_we, .tbl_addr, .tbl_wdata, .tbl_inject, .cfg_wd_timeout,
        .s_axis_tdata(s_tdata), .s_axis_tvalid(s_tvalid), .s_axis_tready(s_tready), .s_axis_tlast(s_tlast),
        .m_axis_tdata(m_tdata), .m_axis_tvalid(m_tvalid), .m_axis_tready(m_tready),
        .m_axis_tlast(m_tlast), .m_axis_tuser(m_tuser),
        .st_init_id(), .st_prod_sn(), .st_alert_flags(), .st_hdr_status(), .st_col_timestamp(),
        .cnt_pkt_ok, .cnt_crc_err, .cnt_len_err, .cnt_type_err, .cnt_points,
        .st_link_up, .st_fault, .irq, .cnt_link_loss, .cnt_lost_cols, .cnt_gaps, .cnt_reorder,
        .cnt_frames, .cnt_bad_frames, .cnt_lost_frames, .cnt_tbl_fault
    );

    // ---- assertions ----
    bind lidar_core lidar_sva u_sva (.*);
    bind lidar_pkt_parser lidar_parser_sva u_psva (
        .clk, .rst_n, .state(state), .s_tvalid, .s_tready, .s_tlast,
        .m_valid, .m_ready, .m_last, .m_marker, .m_err,
        .o_valid, .o_second, .ftr_done,
        .ev_pkt_ok, .ev_crc_err, .ev_len_err, .ev_type_err);

    // ---- output record, decoded for the waveform ----
    wire signed [31:0] pt_x = m_tdata[31:0];
    wire signed [31:0] pt_y = m_tdata[63:32];
    wire signed [31:0] pt_z = m_tdata[95:64];
    wire [18:0] pt_range  = m_tdata[96+18:96];
    wire [4:0]  pt_flags  = m_tdata[96+23:96+19];
    wire [7:0]  pt_refl   = m_tdata[127:120];
    wire [15:0] pt_signal = m_tdata[143:128];
    wire [15:0] pt_nir    = m_tdata[159:144];
    wire [10:0] pt_col    = m_tdata[160+10:160];
    wire        pt_ret    = m_tdata[160+11];
    wire [7:0]  pt_beam   = m_tdata[160+19:160+12];
    wire        pt_valid  = m_tdata[160+20];
    wire        pt_col_ok = m_tdata[160+21];
    wire        pt_marker = m_tdata[160+22];
    wire        pt_err    = m_tdata[160+23];
    wire [7:0]  pt_frame  = m_tdata[191:184];
    real        pt_x_mm, pt_y_mm, pt_z_mm;
    always_comb begin
        pt_x_mm = pt_x / 16.0;  pt_y_mm = pt_y / 16.0;  pt_z_mm = pt_z / 16.0;
    end

    // ---- scenario label and stimulus controls ----
    logic [8*20-1:0] scenario = "reset";
    int   scenario_id = 0;
    int   ready_pct = 100;              // TREADY probability
    int   gap_pct = 0;                  // input idle probability
    bit   check_en = 1'b1;
    int   n_checked = 0, n_errors = 0;

    always @(posedge clk) m_tready <= ($urandom_range(99) < ready_pct);

    // ---- reference: expected beats ----
    typedef struct {
        bit [18:0] range;  bit [4:0] flags;  bit [7:0] refl;
        bit [15:0] signal; bit [15:0] nir;   bit [10:0] col;
        bit        ret;    bit [7:0] beam;   bit col_ok;
        bit [7:0]  frame;  bit marker;       bit last;  bit err;
        bit        fault;
    } exp_t;
    exp_t exp_q[$];
    bit fault_beam [PPC];               // beams with wrong parity in the table
    int exp_faults = 0;

    function automatic bit [63:0] crc64(bit [31:0] w[$], int n);
        bit [63:0] c = '1;
        for (int i = 0; i < n; i++) begin
            c ^= {32'd0, w[i]};
            repeat (32) c = c[0] ? ((c >> 1) ^ 64'hC96C5795D7870F42) : (c >> 1);
        end
        return ~c;
    endfunction

    // Build a good packet with random pixels. The CRC is correct.
    function automatic void build_packet(output bit [31:0] w[$], input bit [15:0] frame, input int col0);
        bit [63:0] c;
        w.delete();
        w.push_back({frame, 16'd1});
        repeat (7) w.push_back($urandom);
        for (int col = 0; col < CPP; col++) begin
            w.push_back($urandom);  w.push_back($urandom);                  // timestamp
            w.push_back({15'd0, 1'b1, 16'(col0 + col)});                    // status, measurement id
            for (int p = 0; p < PPC; p++) begin
                // first return 2..60 m, second return farther or absent
                bit [18:0] r1 = $urandom_range(60_000, 2_000);
                bit [18:0] r2 = ($urandom_range(2) == 0) ? 19'd0 : r1 + $urandom_range(20_000, 500);
                w.push_back({8'($urandom), 5'd0, r1});
                w.push_back({8'($urandom), 5'd0, r2});
                w.push_back($urandom);                                      // signal 2, signal 1
                w.push_back({16'd0, 16'($urandom)});                        // near-IR
            end
        end
        repeat (6) w.push_back(32'd0);
        c = crc64(w, w.size());
        w.push_back(c[31:0]);  w.push_back(c[63:32]);
    endfunction

    // What the DUT must send for the words w (the same rules as the RTL header says).
    function automatic void expect_packet(bit [31:0] w[$]);
        int nw = w.size();
        int usable = (nw < EXPW) ? nw - 1 : EXPW;
        int first = exp_q.size();
        bit all_px = 1'b0;
        exp_t e;
        if (w[0][15:0] != 16'd1) return;                                    // dropped
        for (int c = 0; c < CPP; c++) begin
            int cw = 8 + c * COLW;
            if (cw + 3 > usable) break;
            for (int p = 0; p < PPC; p++) begin
                int pw = cw + 3 + 4 * p;
                if (pw + 4 > usable) break;
                e = '{default: 0};
                e.col = w[cw+2][10:0];  e.col_ok = w[cw+2][16];  e.beam = p;  e.frame = w[0][23:16];
                e.nir = w[pw+3][15:0];
                e.range = w[pw][18:0];    e.flags = w[pw][23:19];    e.refl = w[pw][31:24];
                e.signal = w[pw+2][15:0];  e.ret = 0;
                e.fault = fault_beam[p] && e.range != 0;  exp_faults += e.fault;
                exp_q.push_back(e);
                e.range = w[pw+1][18:0];  e.flags = w[pw+1][23:19];  e.refl = w[pw+1][31:24];
                e.signal = w[pw+2][31:16]; e.ret = 1;
                e.fault = fault_beam[p] && e.range != 0;  exp_faults += e.fault;
                exp_q.push_back(e);
                if (c == CPP - 1 && p == PPC - 1) all_px = 1'b1;
            end
        end
        if (all_px && usable >= 8 + CPP * COLW) begin
            bit crc_bad = cfg_crc_en && nw >= EXPW && {w[EXPW-1], w[EXPW-2]} != crc64(w, EXPW - 2);
            exp_q[$].last = 1'b1;
            exp_q[$].err  = (nw != EXPW) || crc_bad;
        end else begin
            e = '{default: 0};
            e.marker = 1'b1;  e.last = 1'b1;  e.err = 1'b1;
            exp_q.push_back(e);
        end
    endfunction

    // Floating-point XYZ, from the formula in the Ouster sensor documentation.
    function automatic void ref_xyz(input int range, input int beam, input int col,
                                    output real x, output real y, output real z);
        real th_e = 2.0 * PI * (1.0 - real'(col) / WIDTH);
        real th_a = -AZ_DEG[beam] * PI / 180.0;
        real phi  = ALT_DEG[beam] * PI / 180.0;
        real rp   = range - N_MM;
        if (range == 0) begin x = 0; y = 0; z = 0; return; end
        x = rp * $cos(th_e + th_a) * $cos(phi) + BX_MM * $cos(th_e);
        y = rp * $sin(th_e + th_a) * $cos(phi) + BX_MM * $sin(th_e);
        z = rp * $sin(phi) + BZ_MM;
    endfunction

    function automatic int absdiff(int a, real b);
        real d = a - b;
        return $rtoi((d < 0 ? -d : d) + 0.999);
    endfunction

    // ---- checker ----
    real ref_x, ref_y, ref_z;           // in the waveform: compare with pt_*_mm
    always @(posedge clk) if (rst_n && m_tvalid && m_tready && check_en) begin
        exp_t e;
        if (exp_q.size() == 0) begin
            n_errors++;
            $error("[%s] beat without an expected beat", scenario);
        end else begin
            e = exp_q.pop_front();
            n_checked++;
            if (pt_marker !== e.marker || m_tlast !== e.last || m_tuser !== e.err) begin
                n_errors++;
                $error("[%s] marker/last/err = %b%b%b, expected %b%b%b", scenario,
                       pt_marker, m_tlast, m_tuser, e.marker, e.last, e.err);
            end
            if (!e.marker) begin
                if ({pt_range, pt_flags, pt_refl, pt_signal, pt_nir, pt_col, pt_ret, pt_beam, pt_col_ok, pt_frame} !==
                    {e.range, e.flags, e.refl, e.signal, e.nir, e.col, e.ret, e.beam, e.col_ok, e.frame}) begin
                    n_errors++;
                    $error("[%s] field mismatch: col %0d beam %0d ret %0d range %0d", scenario,
                           pt_col, pt_beam, pt_ret, pt_range);
                end
                // a point from a damaged table entry must not be a valid point
                if (pt_valid !== (e.range != 0 && !e.fault)) begin
                    n_errors++;
                    $error("[%s] point-valid bit = %b, range %0d, table fault %b", scenario, pt_valid, e.range, e.fault);
                end
                ref_xyz(e.fault ? 0 : e.range, e.beam, e.col, ref_x, ref_y, ref_z);
                if (absdiff(pt_x, ref_x * 16.0) > TOL || absdiff(pt_y, ref_y * 16.0) > TOL ||
                    absdiff(pt_z, ref_z * 16.0) > TOL) begin
                    n_errors++;
                    $error("[%s] XYZ: DUT (%.3f, %.3f, %.3f) mm, reference (%.3f, %.3f, %.3f) mm", scenario,
                           pt_x_mm, pt_y_mm, pt_z_mm, ref_x, ref_y, ref_z);
                end
            end
        end
    end

    // ---- stimulus tasks ----
    task automatic send_words(bit [31:0] w[$], int n, bit with_last = 1'b1);
        for (int i = 0; i < n; i++) begin
            while ($urandom_range(99) < gap_pct) begin
                s_tvalid <= 1'b0;
                @(posedge clk);
            end
            s_tvalid <= 1'b1;
            s_tdata  <= w[i];
            s_tlast  <= with_last && (i == n - 1);
            do @(posedge clk); while (!s_tready);
        end
        s_tvalid <= 1'b0;
        s_tlast  <= 1'b0;
    endtask

    task automatic send_packet(bit [31:0] w[$]);
        expect_packet(w);
        send_words(w, w.size());
    endtask

    task automatic drain();
        int guard = 0;
        while (exp_q.size() != 0 && guard < 5000) begin @(posedge clk); guard++; end
        repeat (12) @(posedge clk);
    endtask

    task automatic check_eq(input string what, input int got, input int want);
        if (got !== want) begin
            n_errors++;
            $error("[%s] %s = %0d, expected %0d", scenario, what, got, want);
        end
    endtask

    task automatic start(input [8*20-1:0] name);
        drain();
        scenario = name;
        scenario_id++;
        $display("%8.1f ns  scenario %0d: %0s", $realtime, scenario_id, name);
        repeat (4) @(posedge clk);
    endtask

    // inject: store wrong parity for this beam (fault injection); -1 = none
    task automatic load_tables(int inject = -1);
        for (int i = 0; i < PPC; i++) begin
            real th = -AZ_DEG[i] * PI / 180.0, ph = ALT_DEG[i] * PI / 180.0;
            logic signed [25:0] a = 26'($rtoi($floor($cos(th) * $cos(ph) * 2.0**24 + 0.5)));
            logic signed [25:0] b = 26'($rtoi($floor($sin(th) * $cos(ph) * 2.0**24 + 0.5)));
            logic signed [25:0] s = 26'($rtoi($floor($sin(ph) * 2.0**24 + 0.5)));
            @(posedge clk);
            tbl_we <= 1'b1;  tbl_addr <= i;  tbl_wdata <= {s, b, a};
            tbl_inject <= (i == inject) ? 3'b010 : 3'b000;
            fault_beam[i] = (i == inject);
        end
        @(posedge clk);
        tbl_we <= 1'b0;
        tbl_inject <= 3'b000;
    endtask

    // ---- test sequence ----
    bit [31:0] pkt[$], bad[$];
    initial begin
        repeat (6) @(posedge clk);
        rst_n <= 1'b1;
        load_tables();

        start("1 good packet");
        build_packet(pkt, 16'h0010, 0);            send_packet(pkt);
        build_packet(pkt, 16'h0010, 2);            send_packet(pkt);

        start("2 back-pressure");
        ready_pct = 45;  gap_pct = 25;
        build_packet(pkt, 16'h0010, 510);          send_packet(pkt);
        build_packet(pkt, 16'h0010, WIDTH - CPP);  send_packet(pkt);    // last columns of the frame
        drain();
        ready_pct = 100;  gap_pct = 0;

        start("3 CRC error");
        build_packet(pkt, 16'h0011, 4);
        bad = pkt;  bad[20][7] ^= 1'b1;            send_packet(bad);    // one flipped bit
        send_packet(pkt);                                               // the same packet, intact

        start("4 truncated");
        build_packet(pkt, 16'h0012, 6);
        bad = pkt[0:5];                            send_packet(bad);    // cut in the header
        bad = pkt[0:8 + COLW + 6];                 send_packet(bad);    // cut in the pixels
        bad = pkt[0:EXPW - 3];                     send_packet(bad);    // cut in the footer
        send_packet(pkt);

        start("5 too long");
        build_packet(pkt, 16'h0013, 8);
        bad = pkt;  repeat (3) bad.push_back(32'hDEAD_BEEF);
        send_packet(bad);
        send_packet(pkt);

        start("6 not lidar");
        build_packet(pkt, 16'h0014, 10);
        bad = pkt;  bad[0][15:0] = 16'd2;          send_packet(bad);    // wrong packet type: dropped
        send_packet(pkt);

        start("7 reset mid-packet");
        build_packet(pkt, 16'h0015, 12);
        check_en = 1'b0;                            // beats of the cut packet have no reference
        send_words(pkt, 8 + COLW + 5, 1'b0);        // stop in the second column, no TLAST
        rst_n <= 1'b0;
        repeat (3) @(posedge clk);
        rst_n <= 1'b1;
        repeat (10) @(posedge clk);
        check_en = 1'b1;
        if (cnt_pkt_ok !== 0 || cnt_type_err !== 0) begin
            n_errors++;
            $error("counters are not zero after reset");
        end

        start("8 recovery");
        build_packet(pkt, 16'h0016, 14);           send_packet(pkt);
        build_packet(pkt, 16'h0016, 16);           send_packet(pkt);
        drain();
        check_eq("cnt_lost_cols before the loss", cnt_lost_cols, 0);

        start("9 lost packet");
        build_packet(pkt, 16'h0016, 18);           send_packet(pkt);
        //            columns 20 and 21: this packet is lost on the network
        build_packet(pkt, 16'h0016, 22);           send_packet(pkt);
        build_packet(pkt, 16'h0016, 24);           send_packet(pkt);
        drain();
        check_eq("cnt_lost_cols", cnt_lost_cols, CPP);
        check_eq("cnt_gaps", cnt_gaps, 1);
        send_packet(pkt);                                               // the same packet again
        drain();
        check_eq("cnt_reorder", cnt_reorder, 1);
        build_packet(pkt, 16'h0017, 0);            send_packet(pkt);    // next frame, but the frame end is lost
        drain();
        check_eq("cnt_frames", cnt_frames, 1);
        check_eq("cnt_bad_frames", cnt_bad_frames, 1);
        check_eq("cnt_gaps after the frame change", cnt_gaps, 2);

        start("10 table fault");
        load_tables(2);                             // beam 2 gets wrong parity
        build_packet(pkt, 16'h0017, 2);            send_packet(pkt);
        build_packet(pkt, 16'h0017, 4);            send_packet(pkt);
        drain();
        check_eq("cnt_tbl_fault", cnt_tbl_fault, exp_faults);
        check_eq("st_fault", st_fault, 1);
        if (exp_faults == 0) begin n_errors++; $error("no fault was expected: bad test"); end
        load_tables();                              // repair: write the table again
        build_packet(pkt, 16'h0017, 6);            send_packet(pkt);
        drain();
        check_eq("cnt_tbl_fault after the repair", cnt_tbl_fault, exp_faults);

        start("11 link loss");
        cfg_wd_timeout = 60;
        check_eq("st_link_up with traffic", st_link_up, 1);
        repeat (80) @(posedge clk);                 // silence, longer than the timeout
        check_eq("st_link_up after the silence", st_link_up, 0);
        check_eq("cnt_link_loss", cnt_link_loss, 1);
        build_packet(pkt, 16'h0017, 8);            send_packet(pkt);
        drain();
        check_eq("st_link_up after new data", st_link_up, 1);
        cfg_wd_timeout = 0;

        // ---- result ----
        scenario = "done";
        if (exp_q.size() != 0) begin
            n_errors++;
            $error("%0d expected beats did not come", exp_q.size());
        end
        check_eq("cnt_pkt_ok after the reset", cnt_pkt_ok, 11);
        $display("----------------------------------------------");
        $display("beats checked : %0d", n_checked);
        $display("after reset   : ok=%0d crc_err=%0d len_err=%0d type_err=%0d", cnt_pkt_ok, cnt_crc_err,
                 cnt_len_err, cnt_type_err);
        $display("reliability   : lost_cols=%0d gaps=%0d reorder=%0d bad_frames=%0d tbl_fault=%0d link_loss=%0d",
                 cnt_lost_cols, cnt_gaps, cnt_reorder, cnt_bad_frames, cnt_tbl_fault, cnt_link_loss);
        $display("TB errors     : %0d   (assertion failures are reported by the simulator)", n_errors);
        if (n_errors == 0) $display("RESULT: PASS");
        else               $display("RESULT: FAIL");
        $display("----------------------------------------------");
        $stop;
    end

    // event counters seen before the reset, for the log
    always @(negedge rst_n) if ($time > 100)
        $display("%8.1f ns  before reset: ok=%0d crc_err=%0d len_err=%0d type_err=%0d", $realtime,
                 cnt_pkt_ok, cnt_crc_err, cnt_len_err, cnt_type_err);
endmodule
