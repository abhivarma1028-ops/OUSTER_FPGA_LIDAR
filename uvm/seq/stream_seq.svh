// A coherent stream: columns and frames in order, like a real sensor, then
// packet loss: single packets, bursts, whole frames, repeated and swapped packets.
class stream_seq extends rand_seq;
    `uvm_object_utils(stream_seq)
    int w_drop1 = 5, w_burst = 3, w_frame = 1, w_dup = 2, w_swap = 2, w_ok = 87, w_cut1 = 2;
    function new(string name = "stream_seq"); super.new(name); endfunction

    int col = 0;
    // next packet of the stream
    function pkt_item next_packet();
        pkt_item it = pkt_item::type_id::create("it");
        fill(it, frame, col);
        col += cfg.cpp;
        if (col >= (2048 >> cfg.col_shift)) begin col = 0;  frame++; end
        return it;
    endfunction

    task send(pkt_item it, bit damage = 0);
        start_item(it);
        if (damage) begin
            if (!it.randomize() with { kind == K_CUT; }) `uvm_fatal("SEQ", "randomize failed")
        end
        finish_item(it);
    endtask

    task body();
        int per_frame = (2048 >> cfg.col_shift) / cfg.cpp;
        int n = 0;
        pkt_item a, b;
        while (n < n_pkts) begin
            randcase
                w_ok:    send(next_packet());
                w_drop1: void'(next_packet());
                w_burst: repeat ($urandom_range(5, 2)) void'(next_packet());
                w_frame: repeat ($urandom_range(3 * per_frame, per_frame)) void'(next_packet());
                w_dup:   begin a = next_packet();  b = pkt_item::type_id::create("b");
                               b.words = a.words;  b.base_len = a.base_len;  send(a);  send(b); end
                w_swap:  begin a = next_packet();  b = next_packet();  send(b);  send(a); end
                w_cut1:  send(next_packet(), 1);        // a truncated packet in the stream
            endcase
            n++;
        end
    endtask
endclass
