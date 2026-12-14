// Real recording with input gaps and output back-pressure.
class backpressure_test extends real_data_test;
    `uvm_component_utils(backpressure_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    function void tune(); cfg.ready_pct = 55;  cfg.gap_pct = 30; endfunction
endclass
