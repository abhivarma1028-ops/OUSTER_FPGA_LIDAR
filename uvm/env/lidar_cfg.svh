class lidar_cfg extends uvm_object;
    `uvm_object_utils(lidar_cfg)
    string vec_dir = "vec/urban";
    int    profile, ppc, cpp, crc_en, col_shift, n_q4, bx_q4, bz_q4;
    int    exp_words;
    int    words_per_pixel;
    int    ready_pct = 100;     // output TREADY probability
    int    gap_pct   = 0;       // input idle-cycle probability
    int    pkt_period = 0;      // clocks from one packet start to the next (0 = back to back); 156250 = 640 pkt/s at 100 MHz
    bit    rand_tables = 0;     // beam table from random angles (for other sensor sizes)
    int    wd_timeout = 0;      // link watchdog, clocks; 0 = off
    int    fault_beams[$];      // beams whose table entry gets wrong parity
    function new(string name = "lidar_cfg"); super.new(name); endfunction
endclass
