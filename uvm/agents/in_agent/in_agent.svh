class in_agent extends uvm_agent;
    `uvm_component_utils(in_agent)
    in_driver                 drv;
    in_monitor                mon;
    uvm_sequencer #(pkt_item) sqr;
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    function void build_phase(uvm_phase phase);
        lidar_cfg cfg;
        in_vif_t  vif;
        if (!uvm_config_db #(lidar_cfg)::get(this, "", "cfg", cfg)) `uvm_fatal("CFG", "no cfg")
        if (!uvm_config_db #(in_vif_t)::get(this, "", "in_vif", vif)) `uvm_fatal("VIF", "no in_vif")
        drv = in_driver::type_id::create("drv", this);
        mon = in_monitor::type_id::create("mon", this);
        sqr = uvm_sequencer #(pkt_item)::type_id::create("sqr", this);
        drv.vif = vif;  drv.cfg = cfg;  mon.vif = vif;
    endfunction
    function void connect_phase(uvm_phase phase);
        drv.seq_item_port.connect(sqr.seq_item_export);
    endfunction
endclass
