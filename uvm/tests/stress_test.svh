// Heavy back-pressure and a slow source, with errors.
class stress_test extends random_test;
    `uvm_component_utils(stress_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    function void tune(); cfg.ready_pct = 25;  cfg.gap_pct = 50;  cfg.crc_en = 1; endfunction
endclass
