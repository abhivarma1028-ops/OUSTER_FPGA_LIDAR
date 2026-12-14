class in_driver extends uvm_driver #(pkt_item);
    `uvm_component_utils(in_driver)
    in_vif_t  vif;
    lidar_cfg cfg;
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    task run_phase(uvm_phase phase);
        int t0;
        vif.tvalid <= 1'b0;
        vif.tlast  <= 1'b0;
        vif.tuser  <= 1'b0;
        wait (vif.rst_n === 1'b1);
        forever begin
            seq_item_port.get_next_item(req);
            t0 = 0;
            foreach (req.words[i]) begin
                while ($urandom_range(99) < cfg.gap_pct) begin
                    vif.tvalid <= 1'b0;
                    @(posedge vif.clk); t0++;
                end
                vif.tvalid <= 1'b1;
                vif.tdata  <= req.words[i];
                vif.tlast  <= (i == req.words.size() - 1);
                do begin @(posedge vif.clk); t0++; end while (vif.tready !== 1'b1);
            end
            vif.tvalid <= 1'b0;
            vif.tlast  <= 1'b0;
            // real sensor rate: idle until pkt_period clocks after this packet started
            while (t0 < cfg.pkt_period) begin @(posedge vif.clk); t0++; end
            seq_item_port.item_done();
        end
    endtask
endclass
