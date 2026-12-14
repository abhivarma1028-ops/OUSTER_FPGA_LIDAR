#!/usr/bin/env python3
"""Write stimulus files for the UVM testbench from a recording.

usage: make_vectors.py <out_dir> <pcap> <json> <packets> [skip] [crc_en] [port]
Files: cfg.txt (one line: profile ppc cpp crc_en col_shift n_q4 bx_q4 bz_q4),
       beam.mem (per beam {S,B,A}, hex), pkts.txt (word count, then hex words).
"""
import os
import struct
import sys

import lidar


def main():
    out, pcap, meta, n = sys.argv[1], sys.argv[2], sys.argv[3], int(sys.argv[4])
    skip = int(sys.argv[5]) if len(sys.argv) > 5 else 0
    crc_en = int(sys.argv[6]) if len(sys.argv) > 6 else 0
    port = int(sys.argv[7]) if len(sys.argv) > 7 else 7502
    cfg = lidar.Config(meta, crc_en=crc_en)
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "cfg.txt"), "w") as f:
        f.write("%d %d %d %d %d %d %d %d\n" % (cfg.profile, cfg.ppc, cfg.cpp, cfg.crc_en,
                                               cfg.col_shift, cfg.n_q4, cfg.bx_q4, cfg.bz_q4))
    with open(os.path.join(out, "beam.mem"), "w") as f:
        for w in cfg.table_words():
            f.write("%020x\n" % w)
    pk = [p for _, p in lidar.udp_payloads(pcap, port=port or None, limit=n + skip)][skip:]
    with open(os.path.join(out, "pkts.txt"), "w") as f:
        for p in pk:
            nw = len(p) // 4
            f.write("%d\n" % nw)
            f.write("\n".join("%08x" % w for w in struct.unpack("<%dI" % nw, p[: nw * 4])))
            f.write("\n")
    print(out, cfg.profile_name, len(pk), "packets")


if __name__ == "__main__":
    main()
