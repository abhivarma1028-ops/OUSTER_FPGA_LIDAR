// Packets of a real recording, with optional errors.
class file_seq extends uvm_sequence #(pkt_item);
    `uvm_object_utils(file_seq)
    lidar_cfg cfg;
    int max_pkts = 1000;
    int w_good = 100, w_cut = 0, w_long = 0, w_type = 0, w_flip = 0;
    function new(string name = "file_seq"); super.new(name); endfunction
    task body();
        int fd, nw, n;
        bit [31:0] w;
        fd = $fopen({cfg.vec_dir, "/pkts.txt"}, "r");
        if (fd == 0) `uvm_fatal("SEQ", {"cannot open ", cfg.vec_dir, "/pkts.txt"})
        while (n < max_pkts && $fscanf(fd, "%d", nw) == 1) begin
            pkt_item it = pkt_item::type_id::create("it");
            repeat (nw) begin
                void'($fscanf(fd, "%h", w));
                it.words.push_back(w);
            end
            it.base_len = nw;
            start_item(it);
            if (!it.randomize() with { kind dist {K_GOOD := w_good, K_CUT := w_cut, K_LONG := w_long,
                                                  K_BAD_TYPE := w_type, K_BIT_FLIP := w_flip}; })
                `uvm_fatal("SEQ", "randomize failed")
            finish_item(it);
            n++;
        end
        $fclose(fd);
    endtask
endclass
