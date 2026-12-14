// Every order of two packet kinds: good, cut, long, wrong type, CRC error.
class transition_test extends random_test;
    `uvm_component_utils(transition_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    task stimulus();
        rand_seq s = rand_seq::type_id::create("s");
        kind_e k[5] = '{K_GOOD, K_CUT, K_LONG, K_BAD_TYPE, K_BIT_FLIP};
        s.cfg = cfg;
        foreach (k[i]) foreach (k[j]) begin
            s.forced.push_back(k[i]);
            s.forced.push_back(k[j]);
        end
        s.n_pkts = s.forced.size();
        s.start(env.in_agt.sqr);
    endtask
endclass
