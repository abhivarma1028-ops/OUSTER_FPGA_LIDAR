# lidar_app - ARM software for the lidar FPGA block

C++17 program for the Kria KR260 (64-bit ARM Linux, run as root). It does this:

1. Reads a pack file (configuration, tables, UDP payloads).
2. Resets the AXI DMA. Soft-resets and configures the lidar block with the same
   register sequence as `sim_axi/test_lidar_axi.py`. Checks ID and VERSION.
3. For each packet: arms S2MM, copies the payload to the TX buffer, starts MM2S,
   waits for both, then compares every point record with the C model (`golden/lidar_model.c`).
4. At the end: compares the hardware counters with the model state. Prints `RESULT: PASS` or `FAIL` (exit code 0 or 1).

## Build

    make          # board build, system g++ (also builds natively on the KR260)
    make mock     # PC build with a software stand-in for the hardware
    make test     # mock build + 64-packet pack + clean / --inject-fault / --drop runs

## Run on the board

    sudo ./lidar_app --pack urban.bin --buf-phys 0x70000000 --buf-size 0x4000000

Make the pack on the PC: `python3 tools/make_board_pack.py urban.bin` (640 packets, Urban Drive).
The buffer region must be reserved in the device tree (`reserved-memory`, `no-map`) so that Linux does not use it.
The TX buffer is the first 1 MiB. The RX buffer is the rest.

## PS-PL port width (board only)

On the KR260 the boot firmware leaves M_AXI_HPM0_FPD at 128 bits. The PL design uses 32 bits.
Until this is changed, every register read returns 0. At start the board backend maps physical
0xFD615000 (AFI_FS), prints the value, clears bits [9:8] if they are set, and prints the value again.
The mock does not do this. `--no-afi-fix` skips it. If ID reads 0, the app prints a hint.

## Options

| Option | Meaning |
|---|---|
| `--pack FILE` | pack file (required) |
| `--buf-phys`, `--buf-size` | DMA buffer region (default 0x70000000, 64 MiB) |
| `--csr-base`, `--dma-base` | lidar registers (0xA0000000), AXI DMA (0xA0010000) |
| `--packets N` | use the first N packets |
| `--period CLOCKS` | REPLAY_PERIOD, clocks between packet starts |
| `--wd-timeout CLOCKS` | link watchdog timeout |
| `--out FILE` | valid points as little-endian float32 x, y, z (metres) and reflectivity |
| `--inject-fault BEAM` | store wrong parity for that beam; the model is told too |
| `--drop N` | do not send every Nth packet |
| `--timeout MS` | DMA wait per packet (2000) |
| `--no-afi-fix` | skip the AFI_FS fix (board only) |
| `--dump-regs` | print all registers at start and end |
| `--model-fault BEAM` | debug: only the model sees a fault, so the run must FAIL |

## Pack format (version 1, little-endian)

    u32 magic 0x314B504C ("LPK1")   u32 version = 1
    i32 profile, ppc, cpp, crc_en, col_shift, n_q4, bx_q4, bz_q4
    u32 n_packets                   u32 expected_words
    i32 A[ppc], B[ppc], S[ppc]      per beam, Q2.24
    i32 ce[2048], se[2048]          encoder tables, Q2.24
    n_packets x { u32 length, payload }

## Files

`main.cpp` control flow. `hw.hpp` the interface to the hardware. `devmem_hw.hpp` + `devmem.hpp` + `axi_dma.hpp` real board.
`mock_hw.hpp` mock. `lidar_regs.hpp` register map. `pack.hpp` pack reader. `pkt_class.hpp` which counter a packet moves.

## What the mock does and does not prove

The mock replaces the register block and the DMA with software. Its registers follow `rtl/lidar_csr.sv`
(ID, VERSION, bit masks, table writes, counters). It builds its model configuration only from the
register writes of the app. Its records come from the same C model that the app uses as reference.

It proves: the control flow, the register sequence and table packing, the compare logic, the counters check, the option handling, the output file.
It does NOT prove: the FPGA, the AXI DMA setup, timing, cache or address problems, `/dev/mem` access, or that the RTL matches the model.
The mock and the app share `lm_packet` and `pkt_class.hpp`, so they cannot find a model error.
Throughput printed by the mock is software speed. Do not quote it as a hardware number.
