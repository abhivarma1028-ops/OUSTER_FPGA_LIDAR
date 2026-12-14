// Synthetic packets: corner-case ranges and columns, CRC on, errors, back-pressure.
class random_test extends lidar_base_test;
    `uvm_component_utils(random_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    function void tune(); cfg.ready_pct = 70;  cfg.gap_pct = 15;  cfg.crc_en = 1; endfunction
    task stimulus();
        rand_seq s = rand_seq::type_id::create("s");
        s.cfg = cfg;
        void'($value$plusargs("NPKT=%d", s.n_pkts));
        s.start(env.in_agt.sqr);
    endtask
endclass
