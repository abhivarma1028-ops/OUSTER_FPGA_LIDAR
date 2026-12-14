// Synthetic packets in the 512-column mode.
class random_512_test extends random_test;
    `uvm_component_utils(random_512_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    function void tune(); super.tune();  cfg.col_shift = 2; endfunction
endclass
