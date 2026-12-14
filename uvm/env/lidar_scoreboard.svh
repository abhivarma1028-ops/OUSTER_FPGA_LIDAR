class lidar_scoreboard extends uvm_scoreboard;
    `uvm_component_utils(lidar_scoreboard)
    uvm_analysis_imp_in  #(pkt_item,  lidar_scoreboard) in_imp;
    uvm_analysis_imp_out #(beat_item, lidar_scoreboard) out_imp;
    lidar_cfg cfg;
    beat_item exp_q[$], act_q[$];
    int unsigned n_match, n_pkts;
    int unsigned exp_ok, exp_crc, exp_len, exp_type;

    // ---- coverage of what the scoreboard checked ----
    typedef enum {R_OK, R_CRC, R_LEN, R_TYPE} result_e;
    typedef enum {B_NONE, B_MARKER_ONLY, B_PARTIAL, B_FULL} beats_e;
    typedef enum {F_FIRST, F_SAME, F_NEXT, F_WRAP, F_JUMP} frame_e;
    result_e cv_result, cv_prev_result;
    beats_e  cv_beats;
    frame_e  cv_frame;
    bit      cv_have_prev;
    bit [15:0] cv_last_frame;
    bit      cv_have_frame;
    int      cv_ahead;              // beats the DUT sent before the packet ended
    int      cv_profile, cv_crc_en, cv_ppc, cv_cpp, cv_ready_pct, cv_gap_pct;
    beat_item cv_e;
    int      cv_x, cv_y, cv_z;
    bit      cv_r1_zero, cv_pair;   // first-return range of the same pixel
    // reliability: what this packet added to the model counters
    int unsigned st_prev[8];
    int      cv_d_lost, cv_d_gaps, cv_d_reorder, cv_d_frames, cv_d_bad, cv_d_lostf, cv_d_fault;
    int      cv_n_fault_beams, cv_width;
    bit      cv_fault_beat;

    // one sample per input packet
    covergroup cg_packet;
        cp_result:  coverpoint cv_result;
        cp_prev:    coverpoint cv_prev_result iff (cv_have_prev);
        x_sequence: cross cp_prev, cp_result;            // all 16 orders of two packets
        cp_profile: coverpoint cv_profile { bins dual = {0}; bins single = {1}; bins low_data = {2}; }
        cp_crc_en:  coverpoint cv_crc_en  { bins off = {0}; bins on = {1}; }
        x_result_profile: cross cp_result, cp_profile;
        x_result_crc_en:  cross cp_result, cp_crc_en {
            ignore_bins no_crc = binsof(cp_result) intersect {R_CRC} && binsof(cp_crc_en.off); }
        cp_beats:   coverpoint cv_beats;
        x_beats_result: cross cp_beats, cp_result {
            ignore_bins a = binsof(cp_result) intersect {R_OK, R_CRC} && !binsof(cp_beats) intersect {B_FULL};
            ignore_bins b = binsof(cp_result) intersect {R_TYPE} && !binsof(cp_beats) intersect {B_NONE};
            ignore_bins c = binsof(cp_result) intersect {R_LEN} && binsof(cp_beats) intersect {B_NONE}; }
        cp_frame:   coverpoint cv_frame iff (cv_result != R_TYPE);
        cp_ahead:   coverpoint cv_ahead {
            bins none = {0};  bins few = {[1:15]};  bins many = {[16:255]};  bins most = {[256:$]}; }
        cp_ppc:     coverpoint cv_ppc { bins one = {1}; bins below_std = {[2:127]}; bins standard = {128};
                                        bins above_std = {[129:255]}; bins max = {256}; }
        cp_cpp:     coverpoint cv_cpp { bins one = {1}; bins below_std = {[2:15]}; bins standard = {16};
                                        bins above_std = {[17:63]}; }
        cp_sink:    coverpoint cv_ready_pct { bins always_ready = {100}; bins fast = {[60:99]};
                                              bins slow = {[15:59]}; bins very_slow = {[1:14]}; }
        cp_source:  coverpoint cv_gap_pct   { bins no_gaps = {0}; bins some = {[1:39]}; bins many = {[40:99]}; }
        x_flow:     cross cp_sink, cp_source;
        x_result_sink: cross cp_result, cp_sink;
    endgroup

    // one sample per input packet: lost-packet monitor and table faults
    covergroup cg_reliability;
        cp_lost:     coverpoint cv_d_lost {
            bins none = {0};
            bins part_of_packet = {[1:cv_cpp-1]};       // from a damaged packet
            bins one_packet = {cv_cpp};
            bins burst = {[cv_cpp+1:cv_width-1]};
            bins frame_or_more = {[cv_width:$]}; }
        cp_gap:      coverpoint cv_d_gaps    { bins no = {0}; bins one = {1}; bins several = {[2:$]}; }
        cp_reorder:  coverpoint cv_d_reorder { bins no = {0}; bins one = {1}; bins several = {[2:$]}; }
        cp_frame_end:  coverpoint cv_d_frames { bins no = {0}; bins yes = {[1:$]}; }
        cp_frame_bad:  coverpoint cv_d_bad    { bins no = {0}; bins yes = {[1:$]}; }
        x_frame:     cross cp_frame_end, cp_frame_bad {
            ignore_bins impossible = binsof(cp_frame_end.no) && binsof(cp_frame_bad.yes); }  // good and bad frame ends
        cp_lost_frames: coverpoint cv_d_lostf { bins none = {0}; bins one = {1}; bins several = {[2:$]}; }
        cp_width:    coverpoint cv_width { bins w512 = {512}; bins w1024 = {1024}; bins w2048 = {2048}; }
        x_gap_width: cross cp_gap, cp_width;
        cp_fault_in_packet: coverpoint cv_d_fault { bins none = {0}; bins some = {[1:$]}; }
        cp_fault_beams:     coverpoint cv_n_fault_beams { bins none = {0}; bins one = {1}; bins several = {[2:$]}; }
        cp_profile:  coverpoint cv_profile { bins dual = {0}; bins single = {1}; bins low_data = {2}; }
        x_fault_profile: cross cp_fault_in_packet, cp_profile;
        x_gap_profile:   cross cp_gap, cp_profile;
        x_fault_result:  cross cp_fault_in_packet, cp_result {      // a fault in good and in bad packets
            ignore_bins no_points = binsof(cp_fault_in_packet.some) && binsof(cp_result) intersect {R_TYPE}; }
        cp_result:   coverpoint cv_result;
    endgroup

    // one sample per compared beat (values of the reference beat)
    covergroup cg_beat;
        // a point that was stopped by a table fault, per return
        cp_fault_beat: coverpoint cv_fault_beat iff (!cv_e.data[160+22]);
        x_fault_ret:   cross cp_fault_beat, cp_ret;
        cp_kind:    coverpoint {cv_e.last, cv_e.err, cv_e.data[160+22]} {
            bins mid = {3'b000};  bins last_ok = {3'b100};  bins last_err = {3'b110};  bins marker = {3'b111}; }
        cp_profile: coverpoint cv_profile { bins dual = {0}; bins single = {1}; bins low_data = {2}; }
        x_kind_profile: cross cp_kind, cp_profile;
        cp_ret:     coverpoint cv_e.data[160+11] iff (!cv_e.data[160+22]);
        cp_valid:   coverpoint cv_e.data[160+20] iff (!cv_e.data[160+22]);
        cp_col_ok:  coverpoint cv_e.data[160+21] iff (!cv_e.data[160+22]);
        x_valid_col_ok: cross cp_valid, cp_col_ok;      // data in a column that the sensor marked invalid
        x_ret_valid:    cross cp_ret, cp_valid;
        // both returns of one pixel: none, first only, second only, both
        cp_pair:    coverpoint {cv_r1_zero, !cv_e.data[160+20]} iff (cv_pair) {
            bins both = {2'b00};  bins first_only = {2'b01};  bins second_only = {2'b10};  bins none = {2'b11}; }
        cp_refl:    coverpoint cv_e.data[127:120] iff (!cv_e.data[160+22]) {
            bins zero = {0};  bins mid = {[1:254]};  bins max = {255}; }
        cp_signal:  coverpoint cv_e.data[143:128] iff (!cv_e.data[160+22] && cv_profile != 2) {
            bins zero = {0};  bins mid = {[1:16'hFFFE]};  bins max = {16'hFFFF}; }
        cp_nir:     coverpoint cv_e.data[159:144] iff (!cv_e.data[160+22]) {
            bins zero = {0};  bins low = {[1:16'h0FF0]};  bins high = {[16'h0FF1:16'hFFFE]};  bins max = {16'hFFFF}; }
        cp_flags:   coverpoint cv_e.data[96+23:96+19] iff (!cv_e.data[160+22]) {
            bins zero = {0};  bins set = {[1:31]}; }
        cp_x: coverpoint cv_x iff (cv_e.data[160+20]) {
            bins far_neg = {[$:-1_600_000]};  bins neg = {[-1_599_999:-1]};  bins zero = {0};
            bins pos = {[1:1_599_999]};  bins far_pos = {[1_600_000:$]}; }
        cp_y: coverpoint cv_y iff (cv_e.data[160+20]) {
            bins far_neg = {[$:-1_600_000]};  bins neg = {[-1_599_999:-1]};  bins zero = {0};
            bins pos = {[1:1_599_999]};  bins far_pos = {[1_600_000:$]}; }
        cp_z: coverpoint cv_z iff (cv_e.data[160+20]) {
            bins far_neg = {[$:-800_000]};  bins neg = {[-799_999:-1]};
            bins pos = {[0:799_999]};  bins far_pos = {[800_000:$]}; }
    endgroup

    function new(string name, uvm_component parent);
        super.new(name, parent);
        in_imp  = new("in_imp", this);
        out_imp = new("out_imp", this);
        cg_packet = new();
        cg_beat   = new();
        cg_reliability = new();
    endfunction
    function void build_phase(uvm_phase phase);
        if (!uvm_config_db #(lidar_cfg)::get(this, "", "cfg", cfg)) `uvm_fatal("CFG", "no cfg")
    endfunction

    // An input packet is complete: ask the model which beats it makes.
    function void write_in(pkt_item p);
        int n, flags;
        int unsigned w[6];
        bit last_err;
        dpi_lm_clear();
        foreach (p.words[i]) dpi_lm_push(p.words[i]);
        n = dpi_lm_run();
        for (int i = 0; i < n; i++) begin
            beat_item b = beat_item::type_id::create("exp");
            dpi_lm_beat(i, w[0], w[1], w[2], w[3], w[4], w[5], flags);
            b.data = {w[5], w[4], w[3], w[2], w[1], w[0]};
            b.last = flags[0];  b.err = flags[1];
            last_err = b.err;
            exp_q.push_back(b);
        end
        n_pkts++;
        // expected event counters of the DUT
        if (p.words[0][15:0] != 16'd1)             begin exp_type++;  cv_result = R_TYPE; end
        else if (p.words.size() != cfg.exp_words)  begin exp_len++;   cv_result = R_LEN;  end
        else if (last_err)                         begin exp_crc++;   cv_result = R_CRC;  end
        else                                       begin exp_ok++;    cv_result = R_OK;   end
        // coverage of this packet
        cv_profile = cfg.profile;  cv_crc_en = cfg.crc_en;  cv_ppc = cfg.ppc;  cv_cpp = cfg.cpp;
        cv_ready_pct = cfg.ready_pct;  cv_gap_pct = cfg.gap_pct;
        cv_ahead = act_q.size();
        if (n == 0)                                         cv_beats = B_NONE;
        else if (n == 1 && flags[1])                        cv_beats = B_MARKER_ONLY;
        else if (n == cfg.ppc * cfg.cpp * (cfg.profile == 0 ? 2 : 1)) cv_beats = B_FULL;
        else                                                cv_beats = B_PARTIAL;
        if (cv_result != R_TYPE) begin
            bit [15:0] f = p.words[0][31:16];
            if (!cv_have_frame)                      cv_frame = F_FIRST;
            else if (f == cv_last_frame)             cv_frame = F_SAME;
            else if (f == 16'd0 && cv_last_frame == 16'hFFFF) cv_frame = F_WRAP;
            else if (f == cv_last_frame + 16'd1)     cv_frame = F_NEXT;
            else                                     cv_frame = F_JUMP;
            cv_last_frame = f;  cv_have_frame = 1;
        end
        cg_packet.sample();
        cv_prev_result = cv_result;  cv_have_prev = 1;
        begin
            int unsigned d[8];
            foreach (d[i]) begin d[i] = dpi_lm_stat(i) - st_prev[i];  st_prev[i] = dpi_lm_stat(i); end
            cv_d_lost = d[0];  cv_d_gaps = d[1];  cv_d_reorder = d[2];  cv_d_frames = d[3];
            cv_d_bad = d[4];   cv_d_lostf = d[5]; cv_d_fault = d[6];
            cv_n_fault_beams = cfg.fault_beams.size();
            cv_width = 2048 >> cfg.col_shift;
            cg_reliability.sample();
        end
        check();
    endfunction

    function void write_out(beat_item b);
        act_q.push_back(b);
        check();
    endfunction

    // The DUT sends points before the packet ends, so both sides queue.
    function void check();
        while (exp_q.size() != 0 && act_q.size() != 0) begin
            beat_item e = exp_q.pop_front();
            beat_item a = act_q.pop_front();
            if (e.data !== a.data || e.last !== a.last || e.err !== a.err)
                `uvm_error("SB", $sformatf("beat %0d: DUT %048h last=%0b err=%0b, model %048h last=%0b err=%0b",
                           n_match, a.data, a.last, a.err, e.data, e.last, e.err))
            else
                n_match++;
            // coverage of the reference beat
            cv_e = e;
            cv_x = int'(e.data[31:0]);  cv_y = int'(e.data[63:32]);  cv_z = int'(e.data[95:64]);
            cv_pair = (cfg.profile == 0) && e.data[160+11] && !e.data[160+22];
            cv_fault_beat = !e.data[160+20] && (e.data[96+18:96] != 0);
            cg_beat.sample();
            if (!e.data[160+11]) cv_r1_zero = !e.data[160+20];
        end
    endfunction

    function bit idle(); return exp_q.size() == 0 && act_q.size() == 0; endfunction

    // DUT reset: beats of the cut packet have no reference, counters restart.
    function void reset_flush();
        if (exp_q.size() != 0) `uvm_error("SB", "reset while complete packets were still in the DUT")
        act_q.delete();
        exp_ok = 0;  exp_crc = 0;  exp_len = 0;  exp_type = 0;
        cv_have_prev = 0;
        dpi_lm_reset();
        foreach (st_prev[i]) st_prev[i] = 0;
    endfunction

    function void check_phase(uvm_phase phase);
        if (exp_q.size() != 0) `uvm_error("SB", $sformatf("%0d expected beats did not come", exp_q.size()))
        if (act_q.size() != 0) `uvm_error("SB", $sformatf("%0d beats without a packet", act_q.size()))
        if (n_match == 0)      `uvm_error("SB", "no beats compared")
    endfunction
    function void report_phase(uvm_phase phase);
        `uvm_info("SB", $sformatf("%0d packets, %0d beats match the C model (ok=%0d crc=%0d len=%0d type=%0d)",
                  n_pkts, n_match, exp_ok, exp_crc, exp_len, exp_type), UVM_NONE)
    endfunction
endclass
