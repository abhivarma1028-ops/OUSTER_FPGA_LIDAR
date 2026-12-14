class pkt_item extends uvm_sequence_item;
    `uvm_object_utils(pkt_item)
    bit [31:0]        words[$];
    rand kind_e       kind;
    rand int unsigned cut_at;       // words kept by K_CUT
    rand int unsigned extra;        // words added by K_LONG
    rand int unsigned flip_bit;
    int unsigned      base_len;
    constraint c_cut   { cut_at inside {[1:base_len-1]};
                         cut_at dist {[1:8] :/ 2, [9:base_len-9] :/ 5, [base_len-8:base_len-1] :/ 3}; }
    constraint c_extra { extra inside {[1:12]}; }
    constraint c_flip  { flip_bit inside {[32 : 32 * base_len - 1]}; }   // not in the type word
    function new(string name = "pkt_item"); super.new(name); endfunction

    // Apply the error to the base packet.
    function void post_randomize();
        case (kind)
            K_CUT:      words = words[0:cut_at-1];
            K_LONG:     repeat (extra) words.push_back($urandom);
            K_BAD_TYPE: words[0][15:0] = 16'd2;
            K_BIT_FLIP: words[flip_bit / 32][flip_bit % 32] ^= 1'b1;
            default: ;
        endcase
    endfunction
    function string convert2string();
        return $sformatf("%s, %0d words", kind.name(), words.size());
    endfunction
endclass
