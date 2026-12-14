class beat_item extends uvm_sequence_item;
    `uvm_object_utils(beat_item)
    bit [191:0] data;
    bit         last, err;
    function new(string name = "beat_item"); super.new(name); endfunction
endclass
