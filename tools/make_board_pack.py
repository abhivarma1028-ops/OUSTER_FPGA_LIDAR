#!/usr/bin/env python3
"""Make one binary "pack" file for the ARM application sw/lidar_app.

The board then needs no JSON or pcap parser.

Usage:
    make_board_pack.py <out.bin> [<pcap> <json> [packets [skip [crc_en]]]]

Defaults: Urban Drive recording, 640 packets (10 frames), skip 0, crc_en 0.

Pack format, version 1. All values are little-endian, no padding.

    offset  size       field
    0       u32        magic 0x314B504C (bytes "LPK1")
    4       u32        version = 1
    8       i32 x 8    profile, ppc, cpp, crc_en, col_shift, n_q4, bx_q4, bz_q4
    40      u32        n_packets
    44      u32        expected_words (32-bit words in one correct packet)
    48      i32[ppc]   A  per beam, Q2.24
            i32[ppc]   B  per beam, Q2.24
            i32[ppc]   S  per beam, Q2.24
            i32[2048]  ce encoder table, Q2.24
            i32[2048]  se encoder table, Q2.24
            n_packets x { u32 length in bytes, then the UDP payload }

The values come from tools/lidar.py Config, the same code the testbenches use.
"""
import os
import struct
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lidar  # noqa: E402

MAGIC = 0x314B504C
VERSION = 1
URBAN = os.path.join(lidar.ROOT, "data", "urban_drive", "OS-1-128_v3.0.1_1024x10_20230216_142857")


def build_pack(pcap, json_path, packets=640, skip=0, crc_en=0):
    """Return the pack as bytes."""
    cfg = lidar.Config(json_path, crc_en=bool(crc_en))
    pkts = [p for _, p in lidar.udp_payloads(pcap, port=cfg.lidar_port, limit=packets + skip)][skip:]
    out = bytearray()
    out += struct.pack("<II", MAGIC, VERSION)
    out += struct.pack("<8i", cfg.profile, cfg.ppc, cfg.cpp, cfg.crc_en, cfg.col_shift,
                       cfg.n_q4, cfg.bx_q4, cfg.bz_q4)
    out += struct.pack("<II", len(pkts), cfg.expected_words)
    for tab in (cfg.A, cfg.B, cfg.S):
        out += struct.pack("<%di" % cfg.ppc, *tab)
    out += struct.pack("<2048i", *cfg.ce)
    out += struct.pack("<2048i", *cfg.se)
    for p in pkts:
        out += struct.pack("<I", len(p)) + p
    return bytes(out), len(pkts)


def main(argv):
    if len(argv) < 2:
        print(__doc__)
        return 2
    out = argv[1]
    pcap = argv[2] if len(argv) > 2 else URBAN + "-000.pcap"
    js = argv[3] if len(argv) > 3 else URBAN + ".json"
    packets = int(argv[4]) if len(argv) > 4 else 640
    skip = int(argv[5]) if len(argv) > 5 else 0
    crc_en = int(argv[6]) if len(argv) > 6 else 0
    data, n = build_pack(pcap, js, packets, skip, crc_en)
    with open(out, "wb") as f:
        f.write(data)
    print("wrote %s: %d packets, %d bytes" % (out, n, len(data)))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
