// Real recording, full speed.
class real_data_test extends lidar_base_test;
    `uvm_component_utils(real_data_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    task stimulus();
        file_seq s = file_seq::type_id::create("s");
        s.cfg = cfg;
        s.start(env.in_agt.sqr);
    endtask
endclass
