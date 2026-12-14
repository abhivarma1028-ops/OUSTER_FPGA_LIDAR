// Synthetic packets: random pixels and columns, correct CRC, then optional errors.
class rand_seq extends uvm_sequence #(pkt_item);
    `uvm_object_utils(rand_seq)
    lidar_cfg cfg;
    int n_pkts = 20;
    int w_good = 60, w_cut = 20, w_long = 8, w_type = 6, w_flip = 6;
    kind_e forced[$];               // if not empty: packet i has kind forced[i]
    bit [15:0] frame = 16'hFFFD;    // walks through the 16-bit wrap
    int scramble_pct = 4;           // packets with random column numbers (several gaps in one packet)
    function new(string name = "rand_seq"); super.new(name); endfunction

    function bit [31:0] extreme32();
        bit [31:0] v = $urandom;
        randcase
            2: v[15:0]  = 16'h0000;
            2: v[15:0]  = 16'hFFFF;
            6: ;
        endcase
        randcase
            2: v[31:16] = 16'h0000;
            2: v[31:16] = 16'hFFFF;
            6: ;
        endcase
        return v;
    endfunction

    function bit [31:0] rand_range_word();
        bit [18:0] r;
        randcase
            15: r = 0;
             5: r = 19'h7FFFF;
             5: r = 19'd1;
            25: r = $urandom_range(999, 1);
            25: r = $urandom_range(49_999, 1000);
            25: r = $urandom_range(524_286, 50_000);
        endcase
        begin
            bit [7:0] refl = $urandom;
            bit [4:0] fl = ($urandom_range(3) == 0) ? 5'($urandom) : 5'd0;
            randcase
                1: refl = 8'd0;
                1: refl = 8'd255;
                6: ;
            endcase
            return {refl, fl, r};
        end
    endfunction

    // Fill a packet: header, columns col0.., random pixels, correct CRC.
    function void fill(pkt_item it, bit [15:0] fr, int col0);
        bit [63:0] crc;
        bit scramble = ($urandom_range(99) < scramble_pct);
        it.words.push_back({fr, 16'd1});
        repeat (7) it.words.push_back($urandom);
        for (int c = 0; c < cfg.cpp; c++) begin
            it.words.push_back($urandom);                                   // timestamp
            it.words.push_back($urandom);
            it.words.push_back({15'd0, ($urandom_range(5) != 0),
                                scramble ? 16'($urandom_range((2048 >> cfg.col_shift) - 1)) : 16'(col0 + c)});
            for (int p = 0; p < cfg.ppc; p++) begin
                case (cfg.profile)
                    0: begin
                        it.words.push_back(rand_range_word());
                        it.words.push_back(rand_range_word());
                        it.words.push_back(extreme32());
                        it.words.push_back(extreme32());
                    end
                    1: begin
                        it.words.push_back(rand_range_word());
                        it.words.push_back(extreme32());
                        it.words.push_back(extreme32());
                    end
                    default: begin
                        bit [31:0] v = $urandom;
                        randcase
                            2: v[14:0] = 15'd0;                 // no return
                            1: v[14:0] = 15'h7FFF;              // maximum range
                            1: v[23:16] = 8'd0;
                            1: v[23:16] = 8'd255;
                            1: v[31:24] = 8'd0;
                            6: ;
                        endcase
                        it.words.push_back(v);
                    end
                endcase
            end
        end
        repeat (6) it.words.push_back(32'd0);
        dpi_lm_clear();
        foreach (it.words[i]) dpi_lm_push(it.words[i]);
        crc = dpi_lm_crc(it.words.size());
        it.words.push_back(crc[31:0]);
        it.words.push_back(crc[63:32]);
        it.base_len = it.words.size();
    endfunction

    task body();
        repeat (n_pkts) begin
            pkt_item it = pkt_item::type_id::create("it");
            int col0;
            case ($urandom_range(3))
                0: col0 = 0;
                1: col0 = (2048 >> cfg.col_shift) - cfg.cpp;
                default: col0 = $urandom_range((2048 >> cfg.col_shift) - cfg.cpp);
            endcase
            randcase
                5: ;                            // same frame
                4: frame++;                     // next frame (and the 16-bit wrap)
                1: frame = $urandom;            // jump
            endcase
            fill(it, frame, col0);
            start_item(it);
            if (forced.size() != 0) begin
                kind_e k = forced.pop_front();
                if (!it.randomize() with { kind == k; }) `uvm_fatal("SEQ", "randomize failed")
            end else if (!it.randomize() with { kind dist {K_GOOD := w_good, K_CUT := w_cut, K_LONG := w_long,
                                                  K_BAD_TYPE := w_type, K_BIT_FLIP := w_flip}; })
                `uvm_fatal("SEQ", "randomize failed")
            finish_item(it);
        end
    endtask
endclass
