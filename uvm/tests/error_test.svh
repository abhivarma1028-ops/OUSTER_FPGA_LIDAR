// Real recording with damaged packets.
class error_test extends lidar_base_test;
    `uvm_component_utils(error_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    function void tune(); cfg.ready_pct = 80;  cfg.gap_pct = 10; endfunction
    task stimulus();
        repeat (3) begin
            file_seq s = file_seq::type_id::create("s");
            s.cfg = cfg;
            s.w_good = 45;  s.w_cut = 30;  s.w_long = 10;  s.w_type = 8;  s.w_flip = 7;
            s.start(env.in_agt.sqr);
        end
    endtask
endclass
