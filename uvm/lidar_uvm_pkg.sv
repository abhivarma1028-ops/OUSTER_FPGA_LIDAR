// lidar_uvm_pkg - the UVM environment of lidar_core, one class per file.
//
//   env/                 configuration, scoreboard (C model + coverage), coverage, environment
//   agents/in_agent/     UDP payload in: sequence item, driver, monitor, agent
//   agents/out_agent/    point records out: item, slave agent (TREADY + monitor)
//   seq/                 sequences
//   tests/               one file per test
//   tb/                  top module, interfaces, assertions (not part of this package)
// See architecture.html for the block diagram.
package lidar_uvm_pkg;
    import uvm_pkg::*;
    `include "uvm_macros.svh"

    // ---- shared ----
    `include "env/lidar_dpi.svh"
    `include "env/lidar_types.svh"
    `include "env/lidar_cfg.svh"

    // ---- input agent ----
    `include "agents/in_agent/pkt_item.svh"
    `include "agents/in_agent/in_driver.svh"
    `include "agents/in_agent/in_monitor.svh"
    `include "agents/in_agent/in_agent.svh"

    // ---- output agent ----
    `include "agents/out_agent/beat_item.svh"
    `include "agents/out_agent/out_agent.svh"

    // ---- checking ----
    `include "env/lidar_scoreboard.svh"
    `include "env/lidar_coverage.svh"
    `include "env/lidar_env.svh"

    // ---- sequences ----
    `include "seq/file_seq.svh"
    `include "seq/rand_seq.svh"
    `include "seq/corner_seq.svh"
    `include "seq/stream_seq.svh"

    // ---- tests ----
    `include "tests/lidar_base_test.svh"
    `include "tests/real_data_test.svh"
    `include "tests/backpressure_test.svh"
    `include "tests/error_test.svh"
    `include "tests/random_test.svh"
    `include "tests/corner_test.svh"
    `include "tests/random_2048_test.svh"
    `include "tests/reset_test.svh"
    `include "tests/burst_test.svh"
    `include "tests/stress_test.svh"
    `include "tests/slow_sink_test.svh"
    `include "tests/all_bad_test.svh"
    `include "tests/transition_test.svh"
    `include "tests/random_512_test.svh"
    `include "tests/loss_test.svh"
    `include "tests/clean_stream_test.svh"
    `include "tests/fault_test.svh"
    `include "tests/watchdog_test.svh"
endpackage
