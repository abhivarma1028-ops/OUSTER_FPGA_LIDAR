class in_driver extends uvm_driver #(pkt_item);
    `uvm_component_utils(in_driver)
    in_vif_t  vif;
    lidar_cfg cfg;
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    task run_phase(uvm_phase phase);
        vif.tvalid <= 1'b0;
        vif.tlast  <= 1'b0;
        vif.tuser  <= 1'b0;
        wait (vif.rst_n === 1'b1);
        forever begin
            seq_item_port.get_next_item(req);
            foreach (req.words[i]) begin
                while ($urandom_range(99) < cfg.gap_pct) begin
                    vif.tvalid <= 1'b0;
                    @(posedge vif.clk);
                end
                vif.tvalid <= 1'b1;
                vif.tdata  <= req.words[i];
                vif.tlast  <= (i == req.words.size() - 1);
                do @(posedge vif.clk); while (vif.tready !== 1'b1);
            end
            vif.tvalid <= 1'b0;
            vif.tlast  <= 1'b0;
            seq_item_port.item_done();
        end
    endtask
endclass
