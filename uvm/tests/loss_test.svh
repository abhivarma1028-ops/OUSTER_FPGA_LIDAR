// Packet loss on a coherent stream. Use a small sensor so that whole frames fit.
class loss_test extends lidar_base_test;
    `uvm_component_utils(loss_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    function void tune(); cfg.ready_pct = 90;  cfg.gap_pct = 5;  cfg.crc_en = 1; endfunction
    task stimulus();
        stream_seq s = stream_seq::type_id::create("s");
        s.cfg = cfg;  s.n_pkts = 600;
        void'($value$plusargs("NPKT=%d", s.n_pkts));
        s.start(env.in_agt.sqr);
    endtask
endclass
