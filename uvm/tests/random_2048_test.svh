// Synthetic packets in the 2048-column mode.
class random_2048_test extends random_test;
    `uvm_component_utils(random_2048_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    function void tune(); super.tune();  cfg.col_shift = 0; endfunction
endclass
