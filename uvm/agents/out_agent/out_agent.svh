class out_agent extends uvm_agent;
    `uvm_component_utils(out_agent)
    out_vif_t vif;
    lidar_cfg cfg;
    uvm_analysis_port #(beat_item) ap;
    function new(string name, uvm_component parent);
        super.new(name, parent);
        ap = new("ap", this);
    endfunction
    function void build_phase(uvm_phase phase);
        if (!uvm_config_db #(lidar_cfg)::get(this, "", "cfg", cfg)) `uvm_fatal("CFG", "no cfg")
        if (!uvm_config_db #(out_vif_t)::get(this, "", "out_vif", vif)) `uvm_fatal("VIF", "no out_vif")
    endfunction
    task run_phase(uvm_phase phase);
        fork
            // TREADY: random, with some long stalls
            forever begin
                if (cfg.ready_pct < 100 && $urandom_range(999) < 2) begin
                    vif.tready <= 1'b0;
                    repeat ($urandom_range(60, 10)) @(posedge vif.clk);
                end
                vif.tready <= ($urandom_range(99) < cfg.ready_pct);
                @(posedge vif.clk);
            end
            forever begin
                @(posedge vif.clk);
                if (vif.rst_n === 1'b1 && vif.tvalid === 1'b1 && vif.tready === 1'b1) begin
                    beat_item b = beat_item::type_id::create("b");
                    b.data = vif.tdata;  b.last = vif.tlast;  b.err = vif.tuser;
                    ap.write(b);
                end
            end
        join
    endtask
endclass
