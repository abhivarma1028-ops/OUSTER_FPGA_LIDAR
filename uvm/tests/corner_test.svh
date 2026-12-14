class corner_test extends lidar_base_test;
    `uvm_component_utils(corner_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    function void tune(); cfg.ready_pct = 85;  cfg.gap_pct = 5; endfunction
    task stimulus();
        corner_seq s = corner_seq::type_id::create("s");
        s.cfg = cfg;
        s.start(env.in_agt.sqr);
    endtask
endclass
