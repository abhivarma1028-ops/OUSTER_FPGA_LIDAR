// Maximum rate: good synthetic packets, no gaps, sink always ready.
class burst_test extends random_test;
    `uvm_component_utils(burst_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    function void tune(); cfg.ready_pct = 100;  cfg.gap_pct = 0;  cfg.crc_en = 1; endfunction
    task stimulus();
        rand_seq s = rand_seq::type_id::create("s");
        s.cfg = cfg;  s.n_pkts = 30;
        s.w_good = 100;  s.w_cut = 0;  s.w_long = 0;  s.w_type = 0;  s.w_flip = 0;
        s.start(env.in_agt.sqr);
    endtask
endclass
