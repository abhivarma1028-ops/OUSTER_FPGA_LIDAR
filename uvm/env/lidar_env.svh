class lidar_env extends uvm_env;
    `uvm_component_utils(lidar_env)
    in_agent         in_agt;
    out_agent        out_agt;
    lidar_scoreboard sb;
    lidar_coverage   cov;
    function new(string name, uvm_component parent); super.new(name, parent); endfunction
    function void build_phase(uvm_phase phase);
        in_agt  = in_agent::type_id::create("in_agt", this);
        out_agt = out_agent::type_id::create("out_agt", this);
        sb      = lidar_scoreboard::type_id::create("sb", this);
        cov     = lidar_coverage::type_id::create("cov", this);
    endfunction
    function void connect_phase(uvm_phase phase);
        in_agt.mon.ap.connect(sb.in_imp);
        in_agt.mon.ap.connect(cov.in_imp);
        out_agt.ap.connect(sb.out_imp);
        out_agt.ap.connect(cov.out_imp);
    endfunction
endclass
