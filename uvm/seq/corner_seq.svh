// Directed packet lengths: every place where a packet can end early.
class corner_seq extends uvm_sequence #(pkt_item);
    `uvm_object_utils(corner_seq)
    lidar_cfg cfg;
    function new(string name = "corner_seq"); super.new(name); endfunction

    task send(bit [31:0] base[$], int nwords, bit bad_type = 0);
        pkt_item it = pkt_item::type_id::create("it");
        it.words = base[0:nwords-1];
        if (bad_type) it.words[0][15:0] = 16'd0;
        start_item(it);
        finish_item(it);
    endtask

    task body();
        int fd, nw, colw, lens[$];
        bit [31:0] w, base[$];
        fd = $fopen({cfg.vec_dir, "/pkts.txt"}, "r");
        void'($fscanf(fd, "%d", nw));
        repeat (nw) begin void'($fscanf(fd, "%h", w)); base.push_back(w); end
        $fclose(fd);
        colw = 3 + cfg.ppc * cfg.words_per_pixel;
        // number of words kept; the last kept word carries the early TLAST
        lens = '{1, 2, 8, 9, 10, 11, 12, 8 + colw, 8 + colw + 1, 8 + colw + 3,
                 nw - 9, nw - 8, nw - 7, nw - 2, nw - 1};
        foreach (lens[i]) begin
            send(base, nw);                 // good
            send(base, lens[i]);            // cut, after a good packet
            send(base, lens[i]);            // the same cut, after a bad packet
        end
        send(base, nw);
        send(base, 1, 1);                   // one word, not a lidar packet
        send(base, 1, 1);
        send(base, 12, 1);
        send(base, nw);
    endtask
endclass
