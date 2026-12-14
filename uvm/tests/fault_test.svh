// Fault injection: wrong parity in the beam table. Then repair.
class fault_test extends lidar_base_test;
    `uvm_component_utils(fault_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    function void tune();
        int n = 1;
        cfg.ready_pct = 75;  cfg.gap_pct = 10;  cfg.crc_en = 1;
        void'($value$plusargs("NFAULT=%d", n));
        cfg.fault_beams.push_back(0);                               // first beam
        if (n > 1) cfg.fault_beams.push_back(-1);                   // last beam, set below
        for (int i = 2; i < n; i++) cfg.fault_beams.push_back(-2);  // random beams
    endfunction
    task run_phase(uvm_phase phase);
        foreach (cfg.fault_beams[i]) begin
            if (cfg.fault_beams[i] == -1) cfg.fault_beams[i] = cfg.ppc - 1;
            if (cfg.fault_beams[i] == -2) cfg.fault_beams[i] = $urandom_range(cfg.ppc - 1);
        end
        super.run_phase(phase);
    endtask
    task stimulus();
        rand_seq s = rand_seq::type_id::create("s");
        int unsigned n_before;
        s.cfg = cfg;  s.n_pkts = 12;
        s.start(env.in_agt.sqr);
        wait_idle();
        n_before = dpi_lm_stat(6);
        if (n_before == 0)        `uvm_error("TEST", "no table fault was seen")
        if (cvif.fault !== 1'b1) `uvm_error("TEST", "the fault flag is not set")
        // repair: write the table again with good parity
        write_tables(0);
        s = rand_seq::type_id::create("s2");
        s.cfg = cfg;  s.n_pkts = 8;
        s.start(env.in_agt.sqr);
        wait_idle();
        if (dpi_lm_stat(6) != n_before) `uvm_error("TEST", "faults continued after the repair")
    endtask
endclass
