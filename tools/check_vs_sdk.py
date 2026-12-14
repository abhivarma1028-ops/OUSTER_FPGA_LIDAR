#!/usr/bin/env python3
"""Compare the C reference model with the Ouster SDK on a recording.

The SDK computes XYZ in double precision. The model (and the RTL, which
matches the model bit for bit) uses fixed point. This script reports the
largest difference, and checks every parsed field for an exact match.

usage: check_vs_sdk.py <pcap> <json> [frames] [crc_en]
"""
import struct
import sys

import numpy as np
from ouster.sdk import open_source
from ouster.sdk.core import ChanField, XYZLut

import lidar


def model_frames(pcap, cfg, max_frames, port):
    """Run the C model. Yield (frame_id, dict of arrays) per frame."""
    m = lidar.Model(cfg)
    h, w = cfg.ppc, cfg.width
    nret = 2 if cfg.profile == 0 else 1
    cur, fr, done = None, None, 0
    for _, pl in lidar.udp_payloads(pcap, port=port):
        fid = struct.unpack_from("<H", pl, 2)[0]
        if fid != cur:
            if fr is not None:
                yield cur, fr
                done += 1
                if done >= max_frames:
                    return
            cur = fid
            fr = {k: np.zeros((nret, h, w), dtype=np.int64)
                  for k in ("x", "y", "z", "range", "refl", "signal", "nir", "seen")}
        n, beats = m.packet_raw(pl)
        a = np.frombuffer(beats, dtype=np.uint32, count=n * 7).reshape(n, 7)
        w0, w1, w2, w3, w4, w5 = (a[:, i] for i in range(6))
        ok = ((w5 >> 22) & 1) == 0
        col, ret, beam = (w5 & 0x7FF)[ok], ((w5 >> 11) & 1)[ok], ((w5 >> 12) & 0xFF)[ok]
        cv = ((w5 >> 21) & 1)[ok]
        fr["x"][ret, beam, col] = w0.astype(np.int32)[ok]
        fr["y"][ret, beam, col] = w1.astype(np.int32)[ok]
        fr["z"][ret, beam, col] = w2.astype(np.int32)[ok]
        fr["range"][ret, beam, col] = (w3 & 0x7FFFF)[ok]
        fr["refl"][ret, beam, col] = (w3 >> 24)[ok]
        fr["signal"][ret, beam, col] = (w4 & 0xFFFF)[ok]
        fr["nir"][ret, beam, col] = (w4 >> 16)[ok]
        fr["seen"][ret, beam, col] = cv
    if fr is not None:
        yield cur, fr


def main():
    pcap, meta = sys.argv[1], sys.argv[2]
    max_frames = int(sys.argv[3]) if len(sys.argv) > 3 else 10
    crc_en = int(sys.argv[4]) if len(sys.argv) > 4 else 0
    cfg = lidar.Config(meta, crc_en=crc_en)
    src = open_source(pcap, meta=[meta])
    info = src.sensor_info[0]
    lut = XYZLut(info)
    port = info.config.udp_port_lidar or None
    ours = {}
    for fid, fr in model_frames(pcap, cfg, max_frames + 1, port):
        ours.setdefault(fid, fr)

    names = [(ChanField.RANGE, "range", 0), (ChanField.REFLECTIVITY, "refl", 0),
             (ChanField.SIGNAL, "signal", 0), (ChanField.NEAR_IR, "nir", 0)]
    if cfg.profile == 0:
        names += [(ChanField.RANGE2, "range", 1), (ChanField.REFLECTIVITY2, "refl", 1),
                  (ChanField.SIGNAL2, "signal", 1)]
    worst, npts, nframes, field_bad = 0.0, 0, 0, 0
    sum_sq = 0.0
    for fs in src:
        scan = fs[0]
        if scan is None or scan.frame_id not in ours:
            continue
        fr = ours[scan.frame_id]
        nframes += 1
        for chan, key, ret in names:
            if not scan.has_field(chan):
                continue
            ref = scan.field(chan).astype(np.int64)
            seen = fr["seen"][ret] == 1
            field_bad += int(np.count_nonzero(ref[seen] != fr[key][ret][seen]))
        for ret, chan in enumerate([ChanField.RANGE, ChanField.RANGE2][: fr["x"].shape[0]]):
            rng = scan.field(chan)
            xyz = lut(rng).reshape(cfg.ppc, cfg.width, 3) * 1000.0     # mm
            seen = (fr["seen"][ret] == 1) & (rng != 0)
            for i, k in enumerate("xyz"):
                d = fr[k][ret][seen] / 16.0 - xyz[..., i][seen]
                if d.size:
                    worst = max(worst, float(np.abs(d).max()))
                    sum_sq += float((d * d).sum())
            npts += int(np.count_nonzero(seen))
        if nframes >= max_frames:
            break
    rms = (sum_sq / max(1, 3 * npts)) ** 0.5
    print(f"profile            : {cfg.profile_name}")
    print(f"frames compared    : {nframes}")
    print(f"points compared    : {npts}")
    print(f"field mismatches   : {field_bad}   (range, reflectivity, signal, near-IR; exact compare)")
    print(f"XYZ worst error    : {worst:.4f} mm   (fixed point against SDK double)")
    print(f"XYZ RMS error      : {rms:.4f} mm")
    ok = field_bad == 0 and npts > 0 and worst < 0.25
    print("RESULT             :", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
