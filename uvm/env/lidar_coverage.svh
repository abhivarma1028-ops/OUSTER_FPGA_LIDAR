class lidar_coverage extends uvm_component;
    `uvm_component_utils(lidar_coverage)
    uvm_analysis_imp_in  #(pkt_item,  lidar_coverage) in_imp;
    uvm_analysis_imp_out #(beat_item, lidar_coverage) out_imp;
    lidar_cfg cfg;
    typedef enum {C_GOOD_LEN, C_LONG, C_CUT_WORD0, C_CUT_HDR, C_CUT_COL_HDR, C_CUT_PIXEL,
                  C_CUT_LAST_PIXEL, C_CUT_FOOTER} len_e;
    len_e len_class;
    bit   lidar_type, prev_bad;
    int   profile;
    bit [191:0] d;
    bit   last, err;
    typedef enum {COL_FIRST, COL_Q1, COL_Q2, COL_Q3, COL_Q4, COL_LAST} col_e;
    col_e col_class;
    int   col_shift;
    typedef enum {BEAM_FIRST, BEAM_MID, BEAM_LAST} beam_e;
    beam_e beam_class;

    covergroup cg_pkt;
        cp_profile: coverpoint profile { bins dual = {0}; bins single = {1}; bins low_data = {2}; }
        cp_len:     coverpoint len_class;
        cp_type:    coverpoint lidar_type { bins lidar = {1}; bins other = {0}; }
        cp_one_word_other: coverpoint (!lidar_type && len_class == C_CUT_WORD0) { bins hit = {1}; }
        cp_after:   coverpoint prev_bad   { bins after_good = {0}; bins after_bad = {1}; }
        x_len_profile: cross cp_len, cp_profile;
        x_recover:     cross cp_len, cp_after;       // every class after a good and after a bad packet
    endgroup

    covergroup cg_beat;
        cp_range: coverpoint d[96+18:96] {
            bins zero = {0};  bins near = {[1:999]};  bins mid = {[1000:49_999]};
            bins far  = {[50_000:262_143]};  bins very_far = {[262_144:524_286]};  bins max = {524_287}; }
        cp_ret:   coverpoint d[160+11];
        cp_beam:  coverpoint beam_class;
        cp_col:   coverpoint col_class;
        cp_width: coverpoint col_shift { bins w2048 = {0}; bins w1024 = {1}; bins w512 = {2}; }
        x_col_width: cross cp_col, cp_width;
        cp_colv:  coverpoint d[160+21];
        cp_end:   coverpoint {last, err, d[160+22]} {
            bins mid = {3'b000};  bins last_ok = {3'b100};  bins last_err = {3'b110}; }
        cp_xsign: coverpoint d[31];
        cp_ysign: coverpoint d[63];
        cp_zsign: coverpoint d[95];
        x_octant: cross cp_xsign, cp_ysign, cp_zsign;
        x_ret_range: cross cp_ret, cp_range;
    endgroup

    function new(string name, uvm_component parent);
        super.new(name, parent);
        in_imp  = new("in_imp", this);
        out_imp = new("out_imp", this);
        cg_pkt  = new();
        cg_beat = new();
    endfunction
    function void build_phase(uvm_phase phase);
        if (!uvm_config_db #(lidar_cfg)::get(this, "", "cfg", cfg)) `uvm_fatal("CFG", "no cfg")
    endfunction

    function void write_in(pkt_item p);
        int nw = p.words.size();
        int colw = 3 + cfg.ppc * cfg.words_per_pixel;
        int pos = nw - 1;                   // index of the word with TLAST
        profile    = cfg.profile;
        lidar_type = (p.words[0][15:0] == 16'd1);
        if (nw == cfg.exp_words)            len_class = C_GOOD_LEN;
        else if (nw > cfg.exp_words)        len_class = C_LONG;
        else if (pos == 0)                  len_class = C_CUT_WORD0;
        else if (pos < 8)                   len_class = C_CUT_HDR;
        else if (pos >= cfg.exp_words - 8)  len_class = C_CUT_FOOTER;
        else if (pos == cfg.exp_words - 9)  len_class = C_CUT_LAST_PIXEL;
        else if ((pos - 8) % colw < 3)      len_class = C_CUT_COL_HDR;
        else                                len_class = C_CUT_PIXEL;
        cg_pkt.sample();
        prev_bad = !(lidar_type && nw == cfg.exp_words);
    endfunction
    function void write_out(beat_item b);
        int width = 2048 >> cfg.col_shift;
        int col = b.data[160+10:160];
        d = b.data;  last = b.last;  err = b.err;
        col_shift = cfg.col_shift;
        if (b.data[160+22]) return;                     // marker beats carry no point
        if (col == 0)               col_class = COL_FIRST;
        else if (col == width - 1)  col_class = COL_LAST;
        else                        col_class = col_e'(1 + (4 * col) / width);
        if (b.data[160+19:160+12] == 0)                beam_class = BEAM_FIRST;
        else if (b.data[160+19:160+12] == cfg.ppc - 1) beam_class = BEAM_LAST;
        else                                           beam_class = BEAM_MID;
        cg_beat.sample();
    endfunction
endclass
