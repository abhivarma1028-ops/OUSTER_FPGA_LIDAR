// Link watchdog: the link goes down without data and comes back with data.
class watchdog_test extends lidar_base_test;
    `uvm_component_utils(watchdog_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    function void tune(); cfg.ready_pct = 100;  cfg.gap_pct = 20;  cfg.crc_en = 1;  cfg.wd_timeout = 400; endfunction
    task burst(int n);
        rand_seq s = rand_seq::type_id::create("s");
        s.cfg = cfg;  s.n_pkts = n;
        s.start(env.in_agt.sqr);
    endtask
    task stimulus();
        if (cvif.link_up !== 1'b0) `uvm_error("TEST", "the link is up before the first word")
        repeat (3) begin
            int unsigned losses = cvif.cnt_link_loss;
            burst(3);
            @(posedge cvif.clk);
            if (cvif.link_up !== 1'b1) `uvm_error("TEST", "the link is not up after data")
            if (cvif.cnt_link_loss !== losses) `uvm_error("TEST", "a link loss was counted during traffic")
            repeat (cfg.wd_timeout - 20) @(posedge cvif.clk);
            if (cvif.link_up !== 1'b1) `uvm_error("TEST", "the link went down before the timeout")
            repeat (40) @(posedge cvif.clk);
            if (cvif.link_up !== 1'b0) `uvm_error("TEST", "the link did not go down after the timeout")
            if (cvif.cnt_link_loss !== losses + 1) `uvm_error("TEST", "the link loss was not counted once")
            repeat ($urandom_range(1500, 100)) @(posedge cvif.clk);
            if (cvif.cnt_link_loss !== losses + 1) `uvm_error("TEST", "a second loss was counted while the link was down")
        end
        burst(2);
    endtask
endclass
