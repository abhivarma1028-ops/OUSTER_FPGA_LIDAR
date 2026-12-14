class in_monitor extends uvm_monitor;
    `uvm_component_utils(in_monitor)
    in_vif_t vif;
    uvm_analysis_port #(pkt_item) ap;
    function new(string name, uvm_component parent);
        super.new(name, parent);
        ap = new("ap", this);
    endfunction
    task run_phase(uvm_phase phase);
        pkt_item p = pkt_item::type_id::create("p");
        forever begin
            @(posedge vif.clk);
            if (vif.rst_n !== 1'b1) p.words.delete();      // reset: the partial packet is lost
            else if (vif.tvalid === 1'b1 && vif.tready === 1'b1) begin
                p.words.push_back(vif.tdata);
                if (vif.tlast) begin
                    ap.write(p);
                    p = pkt_item::type_id::create("p");
                end
            end
        end
    endtask
endclass
