// Only damaged packets for a long time, then good packets.
class all_bad_test extends random_test;
    `uvm_component_utils(all_bad_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    task stimulus();
        rand_seq s = rand_seq::type_id::create("s");
        s.cfg = cfg;  s.n_pkts = 40;
        s.w_good = 0;  s.w_cut = 40;  s.w_long = 20;  s.w_type = 20;  s.w_flip = 20;
        s.start(env.in_agt.sqr);
        s = rand_seq::type_id::create("s2");
        s.cfg = cfg;  s.n_pkts = 4;
        s.w_good = 100;  s.w_cut = 0;  s.w_long = 0;  s.w_type = 0;  s.w_flip = 0;
        s.start(env.in_agt.sqr);
    endtask
endclass
