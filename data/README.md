# Data

## In this repository

`sdk_tests/`: small test recordings from the [ouster-sdk](https://github.com/ouster-lidar/ouster-sdk) repository (`tests/pcaps/`), BSD-3-Clause licence. The cocotb and UVM tests use them.

## Download before you run the tests

`urban_drive/`: Ouster OS-1-128 "Urban Drive" sample recording (FW 3.0.1, 1024x10, about 2.2 GB). Licence: CC BY-NC-SA 2.0 (attribution, non-commercial). It is not in this repository because of its size and its licence.

1. Get the recording from the Ouster Studio sample library. The share links for all sample recordings are in the ouster-sdk file `docs/getting-started/download_data.rst`.
2. Put these 2 files in `data/urban_drive/`:
   - `OS-1-128_v3.0.1_1024x10_20230216_142857-000.pcap`
   - `OS-1-128_v3.0.1_1024x10_20230216_142857.json`

`uvm/vec/` holds small excerpts of these recordings, made by `tools/make_vectors.py`. They have the same licence as their source.
