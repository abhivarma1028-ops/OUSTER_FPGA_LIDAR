// The sink is almost stalled.
class slow_sink_test extends random_test;
    `uvm_component_utils(slow_sink_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    function void tune(); cfg.ready_pct = 6;  cfg.gap_pct = 0;  cfg.crc_en = 1; endfunction
    task stimulus();
        rand_seq s = rand_seq::type_id::create("s");
        s.cfg = cfg;  s.n_pkts = 8;
        s.start(env.in_agt.sqr);
    endtask
endclass
