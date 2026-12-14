# Lidar point-cloud processor on the AMD Kria KR260

The FPGA receives Ouster OS-1-128 lidar UDP packets and sends 3D points (X, Y, Z) to the ARM through DMA.
The design is SystemVerilog RTL on the KR260 (Zynq UltraScale+ xck26). It was verified in simulation and then run on the board with real sensor data.

```
UDP payload ─► AXI DMA (MM2S) ─► packet parser ─► XYZ engine ─► zone monitor ─► packer ─► AXI DMA (S2MM) ─► DDR ─► ARM app
                                  CRC-64, length   fixed point    8 boxes, alarm   192 → 64 bit
                                  sequence check   6-stage DSP
                  AXI4-Lite registers: configuration, beam tables, 14 counters, interrupts
```

## Results

| Item | Result |
|---|---|
| Board run (KR260, real Urban Drive data) | 640 packets (10 frames), 2,621,440 records, **0 mismatches** against the C model, all 13 hardware counters equal the model |
| Speed on the board | 5,331 packets/s = 8.3 × the sensor rate (limited by software polling, one packet per DMA) |
| Accuracy against the Ouster SDK | Parsed fields exact. XYZ worst error **0.050 mm** (point count equal in 10 of 10 frames) |
| Proof run | A board program without the C model gives byte-identical output |
| Timing, full system | 100 MHz board build: WNS +5.582 ns, 0 failing endpoints |
| Timing, lidar block alone | 250 MHz: 42 of 42 floorplan × strategy runs met (best +0.641 ns). 300 MHz: 7 of 7 met without a floorplan |
| Verification | cocotb 9 + 9 tests; UVM 74 of 74 runs, 3.7 M beats compared, 372 of 372 coverage bins, 13 assertions; SV waveform testbench with 23 assertions |
| Bug found by verification | The UVM reset test found that the parser accepted input during reset. Fixed |
| Power | Clock gate on the board: −19 mW. Lower ARM clock (266 MHz): −558 mW (−13.7 %) at the full real-time rate |
| On-chip debug | ILA build captured on the board (back-pressure, clock gate) |

Every build and measurement, with the failures, is in [`docs/results_log.md`](docs/results_log.md).

## Layout

| Path | Content |
|---|---|
| `rtl/` | Parser (`lidar_pkt_parser.sv`, 3 packet profiles, `crc64_w32.sv`), `xyz_engine.sv` (DSP48E2 pipeline, `dsp_mac_27x24.sv`), `zone_monitor.sv`, reliability (`lidar_seq_mon.sv`, `lidar_link_wd.sv`), `lidar_core.sv`, AXI layer (`lidar_csr.sv`, `lidar_in_ctrl.sv`, `pt_axis_pack.sv`, `axis_skid.sv`, `lidar_axi_top.sv`, `lidar_axi_wrap.v`), `lidar_clk_gate.sv` |
| `golden/` | Bit-exact C reference model and its DPI-C layer for UVM |
| `sim/`, `sim_axi/` | cocotb + Verilator tests: RTL against the C model, then the AXI top level |
| `uvm/` | UVM environment for QuestaSim: 2 agents, DPI-C scoreboard, coverage, assertions, 17 tests. Diagram: `uvm/architecture.html` |
| `tb/` | Plain SystemVerilog testbench for waveforms (`make gui`) |
| `sim_dsp/`, `sim_skid/` | Unit tests for the DSP multiply-add and the skid buffer |
| `sw/` | C++ application for the ARM, with a mock for tests on a PC. See `sw/README.md` |
| `tools/` | Python: pcap reader and tables (`lidar.py`), SDK check, precision sweep, test vectors, board pack, point-cloud viewers, ILA waveforms. `tools/board/`: power sweep scripts |
| `vivado/` | Block design, out-of-context timing, strategy and floorplan sweeps, power, ILA scripts. See `vivado/README.md` |
| `board/` | Device-tree overlays and scripts to package and load the bitstream with `xmutil` |
| `docs/` | Results log, board flow, and HTML pages on DRC, register slice, clocks, low power and ILA (`docs/optimization/`). 3D viewers: `docs/board_view/`, `docs/workshop_view/` |
| `data/` | Small SDK test recordings. See `data/README.md` for the large recording |

## Run

Tools used: Verilator 5, cocotb 2, Python 3 (numpy), QuestaSim 2021.2 (UVM and `tb/`), Vivado 2025.2.

1. Download the Urban Drive recording. The steps are in [`data/README.md`](data/README.md).
2. Run the tests:

```bash
make -C golden                      # C model
make -C sim                         # cocotb, lidar core (9 tests)
make -C sim_axi                     # cocotb, AXI top level (9 tests)
make -C sw test                     # C++ app against a hardware mock
make -C tb                          # SystemVerilog testbench, QuestaSim
make -C uvm regress                 # full UVM regression and coverage, QuestaSim
make -C uvm run TEST=error_test VEC=crc SEED=3
python3 tools/check_vs_sdk.py <pcap> <json>   # C model against the Ouster SDK (pip install ouster-sdk)
```

3. Build for the board: follow [`docs/kr260_board_flow.md`](docs/kr260_board_flow.md). Set `XILINX_VIVADO` before you use the scripts. The scripts expect the repository at `~/lidar-fpga`. If you use a different location, change `LIDAR_DIR`.

## Data and licences

- Ouster Urban Drive sample data: CC BY-NC-SA 2.0. It is not in this repository.
- `data/sdk_tests/`: from the ouster-sdk repository, BSD-3-Clause.
- The packet layout and the XYZ math follow the public Ouster sensor documentation and the ouster-sdk source.
