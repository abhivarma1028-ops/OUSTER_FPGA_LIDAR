# Lidar point-cloud processor on the AMD Kria KR260

**Author:** Abhishek Varma

## Introduction

A lidar sensor turns a laser beam around 10 times each second. It measures the distance to everything around it. The Ouster OS-1-128 has 128 laser beams. It sends its measurements as UDP packets, 640 packets each second. A packet does not contain 3D points. It contains raw distances, one for each beam and each angle. A computer must turn each distance into a point (X, Y, Z) before it can use the data for mapping, safety zones or object detection.

This project does that work in hardware. An FPGA on the AMD Kria KR260 board receives the raw Ouster packets. It checks each packet (CRC-64, length, lost packets). It calculates X, Y and Z for every pixel in fixed point. It counts the points in 8 safety zones. Then it sends the points to the ARM processor through DMA.

The design is SystemVerilog RTL. A bit-exact C model, cocotb tests and a UVM environment verify it. It ran on a real KR260 with a real Ouster recording: **2.6 million point records, 0 mismatches**. The points agree with the official Ouster SDK to within **0.05 mm**.

**Presentation (45 slides, 8 sections):** [Check the full project presentation](https://claude.ai/artifact/2e2K9ziPH4W5RWkyX6QJgk). Use the arrow keys to change slides. Click a picture to see it full size.

### The input: one Ouster packet

![One Ouster OS-1-128 packet: header, 16 columns and footer; each column has 128 pixels; each pixel is 4 words](img/ouster_packet.svg)

The FPGA reads this packet 32 bits at a time: 8,256 words for each packet.

### The output: the point cloud that the FPGA made

| Demo 1: 360° viewer (real street drive) | Demo 2: workshop zone monitor |
|---|---|
| [![Point cloud computed by the FPGA on the KR260](img/fpga_point_cloud.png)](https://claude.ai/artifact/7FSz8TWNvLMmjG5TfzpzvD) | [![Workshop scan with 3D safety zones](img/workshop_zones.png)](https://claude.ai/artifact/TJZMv1SFCyLdgAmdHdxmRM) |
| One frame of the Ouster "Urban Drive" recording: 123,345 points from the board. Turn the view 360° with the arrow keys. | A laser scan of a workshop, made into Ouster packets, with a person who walks in. A zone turns red when the person enters it. |
| **[Check live: Demo 1](https://claude.ai/artifact/7FSz8TWNvLMmjG5TfzpzvD)** | **[Check live: Demo 2](https://claude.ai/artifact/TJZMv1SFCyLdgAmdHdxmRM)** |

### How the data flows

```
UDP payload ─► AXI DMA (MM2S) ─► packet parser ─► XYZ engine ─► zone monitor ─► packer ─► AXI DMA (S2MM) ─► DDR ─► ARM app
                                  CRC-64, length   fixed point    8 boxes, alarm   192 → 64 bit
                                  sequence check   8-stage DSP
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
| Power, real traffic in simulation (SAIF) | One full frame (64 real packets at 640 packets/s) in QuestaSim → SAIF → Vivado: lidar core 13 mW → **8 mW (−38 %)** with the low-power RTL |
| Power, board | Clock gate on the board: −19 mW. Lower ARM clock (266 MHz): −558 mW (−13.7 %) at the full real-time rate |
| On-chip debug | ILA build captured on the board (back-pressure, clock gate) |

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

3. Build for the board: use the scripts in `vivado/` (see `vivado/README.md`) and `board/scripts/`. Set `XILINX_VIVADO` before you use the scripts. The scripts expect the repository at `~/lidar-fpga`. If you use a different location, change `LIDAR_DIR`.

## Data and licences

- Ouster Urban Drive sample data: CC BY-NC-SA 2.0. It is not in this repository.
- `data/sdk_tests/`: from the ouster-sdk repository, BSD-3-Clause.
- The packet layout and the XYZ math follow the public Ouster sensor documentation and the ouster-sdk source.
