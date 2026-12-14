// Shared types of the lidar UVM environment.
typedef virtual axis_if #(32)  in_vif_t;
typedef virtual axis_if #(192) out_vif_t;
typedef virtual cfg_if         cfg_vif_t;
typedef enum {K_GOOD, K_CUT, K_LONG, K_BAD_TYPE, K_BIT_FLIP} kind_e;

// Two analysis inputs: packets from the input monitor, beats from the output monitor.
`uvm_analysis_imp_decl(_in)
`uvm_analysis_imp_decl(_out)
