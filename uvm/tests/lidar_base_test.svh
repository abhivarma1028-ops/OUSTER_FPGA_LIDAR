class lidar_base_test extends uvm_test;
    `uvm_component_utils(lidar_base_test)
    lidar_env env;
    lidar_cfg cfg;
    cfg_vif_t cvif;
    function new(string name, uvm_component parent); super.new(name, parent); endfunction

    function void build_phase(uvm_phase phase);
        int fd;
        cfg = lidar_cfg::type_id::create("cfg");
        void'($value$plusargs("VEC=%s", cfg.vec_dir));
        fd = $fopen({cfg.vec_dir, "/cfg.txt"}, "r");
        if (fd == 0) `uvm_fatal("TEST", {"cannot open ", cfg.vec_dir, "/cfg.txt"})
        void'($fscanf(fd, "%d %d %d %d %d %d %d %d", cfg.profile, cfg.ppc, cfg.cpp, cfg.crc_en,
                      cfg.col_shift, cfg.n_q4, cfg.bx_q4, cfg.bz_q4));
        $fclose(fd);
        tune();
        // optional overrides from the command line
        void'($value$plusargs("PPC=%d", cfg.ppc));
        void'($value$plusargs("CPP=%d", cfg.cpp));
        void'($value$plusargs("PROFILE=%d", cfg.profile));
        void'($value$plusargs("COLSHIFT=%d", cfg.col_shift));
        void'($value$plusargs("READY=%d", cfg.ready_pct));
        void'($value$plusargs("GAP=%d", cfg.gap_pct));
        void'($value$plusargs("PKT_PERIOD=%d", cfg.pkt_period));
        void'($value$plusargs("WD=%d", cfg.wd_timeout));
        if ($test$plusargs("PPC") || $test$plusargs("RAND_TABLES")) cfg.rand_tables = 1;
        cfg.words_per_pixel = (cfg.profile == 0) ? 4 : (cfg.profile == 1) ? 3 : 1;
        uvm_config_db #(lidar_cfg)::set(this, "*", "cfg", cfg);
        if (!uvm_config_db #(cfg_vif_t)::get(this, "", "cfg_vif", cvif)) `uvm_fatal("VIF", "no cfg_vif")
        env = lidar_env::type_id::create("env", this);
    endfunction

    virtual function void tune(); endfunction       // tests set knobs here

    bit [77:0] beam [256];

    // Load the same configuration into the DUT and into the C model.
    task configure();
        bit [51:0] enc [2048];
        if (cfg.rand_tables) begin
            // a sensor of another size: beams at random angles
            for (int i = 0; i < cfg.ppc; i++) begin
                real th = ($urandom_range(2000) - 1000) * 3.14159265358979 / 180.0 / 100.0;   // +-10 deg
                real ph = ($urandom_range(9000) - 4500) * 3.14159265358979 / 180.0 / 100.0;   // +-45 deg
                bit signed [25:0] a = 26'($rtoi($floor($cos(th) * $cos(ph) * 2.0**24 + 0.5)));
                bit signed [25:0] b = 26'($rtoi($floor($sin(th) * $cos(ph) * 2.0**24 + 0.5)));
                bit signed [25:0] s = 26'($rtoi($floor($sin(ph) * 2.0**24 + 0.5)));
                beam[i] = {s, b, a};
            end
        end else
            $readmemh({cfg.vec_dir, "/beam.mem"}, beam, 0, cfg.ppc - 1);
        $readmemh("../rtl/enc_rom.mem", enc);
        dpi_lm_cfg(cfg.profile, cfg.ppc, cfg.cpp, cfg.crc_en, cfg.col_shift, cfg.n_q4, cfg.bx_q4, cfg.bz_q4);
        cfg.exp_words = dpi_lm_expected_words();
        foreach (enc[k]) dpi_lm_enc(k, int'($signed(enc[k][25:0])), int'($signed(enc[k][51:26])));
        cvif.profile <= cfg.profile;   cvif.ppc <= cfg.ppc;   cvif.cpp <= cfg.cpp;
        cvif.crc_en <= cfg.crc_en;     cvif.col_shift <= cfg.col_shift;
        cvif.n_q4 <= cfg.n_q4;         cvif.bx_q4 <= cfg.bx_q4;   cvif.bz_q4 <= cfg.bz_q4;
        cvif.tbl_we <= 1'b0;
        cvif.wd_timeout <= cfg.wd_timeout;
        dpi_lm_reset();
        wait (cvif.rst_n === 1'b1);
        write_tables(1);
    endtask

    // Write the beam table to the DUT. with_faults: the beams in
    // cfg.fault_beams get wrong parity (fault injection); else all are good.
    task write_tables(bit with_faults);
        for (int i = 0; i < cfg.ppc; i++) begin
            bit f = 0;
            if (with_faults) foreach (cfg.fault_beams[k]) if (cfg.fault_beams[k] == i) f = 1;
            dpi_lm_beam(i, int'($signed(beam[i][25:0])), int'($signed(beam[i][51:26])),
                        int'($signed(beam[i][77:52])));
            dpi_lm_fault(i, f);
            @(posedge cvif.clk);
            cvif.tbl_we <= 1'b1;  cvif.tbl_addr <= i;  cvif.tbl_wdata <= beam[i];
            cvif.tbl_inject <= f ? 3'(1 << $urandom_range(2)) : 3'd0;
        end
        @(posedge cvif.clk);
        cvif.tbl_we <= 1'b0;
        cvif.tbl_inject <= 3'd0;
        if (!with_faults) cfg.fault_beams.delete();
        repeat (4) @(posedge cvif.clk);
    endtask

    task wait_idle();
        int quiet = 0, guard = 0;
        while (quiet < 200 && guard < 2_000_000) begin
            @(posedge cvif.clk);
            quiet = env.sb.idle() ? quiet + 1 : 0;
            guard++;
        end
    endtask

    virtual task stimulus(); endtask

    task run_phase(uvm_phase phase);
        phase.raise_objection(this);
        configure();
        stimulus();
        wait_idle();
        // the reliability counters of the DUT must agree with the model
        begin
            string nm[8] = '{"lost_cols", "gaps", "reorder", "frames", "bad_frames", "lost_frames",
                             "tbl_fault", "points"};
            bit [31:0] dv[8];
            dv = '{cvif.cnt_lost_cols, cvif.cnt_gaps, cvif.cnt_reorder, cvif.cnt_frames,
                   cvif.cnt_bad_frames, cvif.cnt_lost_frames, cvif.cnt_tbl_fault, cvif.cnt_points};
            foreach (dv[i])
                if (dv[i] !== dpi_lm_stat(i))
                    `uvm_error("TEST", $sformatf("cnt_%s: DUT %0d, model %0d", nm[i], dv[i], dpi_lm_stat(i)))
            `uvm_info("REL", $sformatf("lost_cols=%0d gaps=%0d reorder=%0d frames=%0d bad_frames=%0d lost_frames=%0d tbl_fault=%0d",
                      dv[0], dv[1], dv[2], dv[3], dv[4], dv[5], dv[6]), UVM_NONE)
            if ((cvif.cnt_tbl_fault != 0) !== cvif.fault)
                `uvm_error("TEST", "the sticky fault flag does not agree with the fault counter")
        end
        // the DUT event counters must agree with the model
        if (cvif.cnt_pkt_ok !== env.sb.exp_ok || cvif.cnt_crc_err !== env.sb.exp_crc ||
            cvif.cnt_len_err !== env.sb.exp_len || cvif.cnt_type_err !== env.sb.exp_type)
            `uvm_error("TEST", $sformatf("DUT counters ok=%0d crc=%0d len=%0d type=%0d, expected %0d %0d %0d %0d",
                       cvif.cnt_pkt_ok, cvif.cnt_crc_err, cvif.cnt_len_err, cvif.cnt_type_err,
                       env.sb.exp_ok, env.sb.exp_crc, env.sb.exp_len, env.sb.exp_type))
        phase.drop_objection(this);
    endtask

    function void report_phase(uvm_phase phase);
        uvm_report_server srv = uvm_report_server::get_server();
        if (srv.get_severity_count(UVM_ERROR) + srv.get_severity_count(UVM_FATAL) == 0)
            `uvm_info("RESULT", "TEST PASSED", UVM_NONE)
        else
            `uvm_info("RESULT", "TEST FAILED", UVM_NONE)
    endfunction
endclass
