// Reset in the middle of packets. The DUT must restart cleanly each time.
class reset_test extends lidar_base_test;
    `uvm_component_utils(reset_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    function void tune(); cfg.ready_pct = 80;  cfg.gap_pct = 10;  cfg.crc_en = 1; endfunction
    task stimulus();
        rand_seq s = rand_seq::type_id::create("s");
        int n_resets = 14;
        s.cfg = cfg;
        s.n_pkts = 60;
        fork
            s.start(env.in_agt.sqr);
        join_none
        repeat (n_resets) begin
            // let some packets pass, wait for an empty scoreboard, then cut one
            repeat ($urandom_range(2 * cfg.exp_words, cfg.exp_words / 4)) @(posedge cvif.clk);
            while (env.sb.exp_q.size() != 0) @(posedge cvif.clk);
            repeat ($urandom_range(cfg.exp_words / 2, 1)) begin
                @(posedge cvif.clk);
                if (env.sb.exp_q.size() != 0) break;
            end
            while (env.sb.exp_q.size() != 0) @(posedge cvif.clk);
            cvif.rst_req <= 1'b1;
            @(posedge cvif.clk);
            env.sb.reset_flush();
            repeat ($urandom_range(6, 1)) @(posedge cvif.clk);
            cvif.rst_req <= 1'b0;
        end
        wait fork;
    endtask
endclass
