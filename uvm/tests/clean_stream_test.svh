// A clean stream: no loss. The monitor must count nothing.
class clean_stream_test extends loss_test;
    `uvm_component_utils(clean_stream_test)
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    task stimulus();
        stream_seq s = stream_seq::type_id::create("s");
        s.cfg = cfg;  s.n_pkts = 300;
        s.frame = 16'hFFFE;         // goes through the frame id wrap
        s.scramble_pct = 0;
        s.w_drop1 = 0;  s.w_burst = 0;  s.w_frame = 0;  s.w_dup = 0;  s.w_swap = 0;  s.w_cut1 = 0;
        s.start(env.in_agt.sqr);
        wait_idle();
        for (int i = 0; i < 6; i++)
            if (i != 3 && dpi_lm_stat(i) != 0)
                `uvm_error("TEST", $sformatf("clean stream, but reliability counter %0d = %0d", i, dpi_lm_stat(i)))
        if (dpi_lm_stat(3) == 0) `uvm_error("TEST", "no frame ended in a clean stream")
    endtask
endclass
