#!/usr/bin/env python3
"""Precision study: XYZ error against the Ouster SDK (double precision) as a
function of the fixed-point word lengths. This is the data behind the choice
of Q2.24 coefficients and 1/16 mm lengths in rtl/xyz_engine.sv.

usage: precision_sweep.py <pcap> <json> [frames]
"""
import json
import math
import sys

import numpy as np
from ouster.sdk import open_source
from ouster.sdk.core import ChanField, XYZLut

import lidar


def fixed_xyz(rng, m, width, cf, rf):
    """The RTL arithmetic with cf coefficient fraction bits and rf length fraction bits."""
    g = lambda k, d=None: next(lidar._find(m, k), d)
    q = lambda v, f: np.floor(np.asarray(v, dtype=np.float64) * (1 << f) + 0.5).astype(np.int64)
    alt = np.radians(g("beam_altitude_angles"))
    az = -np.radians(g("beam_azimuth_angles"))
    b2l, l2s = g("beam_to_lidar_transform"), g("lidar_to_sensor_transform")
    bx, tz = b2l[3], l2s[11]
    a = q(-np.cos(az) * np.cos(alt), cf)[:, None]
    b = q(-np.sin(az) * np.cos(alt), cf)[:, None]
    s = q(np.sin(alt), cf)[:, None]
    k = np.arange(width)
    ce = q(np.cos(2 * np.pi * k / width), cf)[None, :]
    se = q(-np.sin(2 * np.pi * k / width), cf)[None, :]
    half = 1 << (cf - 1)
    rp = (rng.astype(np.int64) << rf) - int(q(bx, rf))
    dx = (ce * a - se * b + half) >> cf
    dy = (se * a + ce * b + half) >> cf
    bxq = int(q(-bx, rf))
    x = (rp * dx + bxq * ce + half) >> cf
    y = (rp * dy + bxq * se + half) >> cf
    z = (rp * s + (int(q(tz, rf)) << cf) + half) >> cf
    return np.stack([x, y, z], axis=-1) / float(1 << rf)


def main():
    pcap, meta = sys.argv[1], sys.argv[2]
    frames = int(sys.argv[3]) if len(sys.argv) > 3 else 3
    m = json.load(open(meta))
    src = open_source(pcap, meta=[meta])
    info = src.sensor_info[0]
    lut = XYZLut(info)
    h, w = info.format.pixels_per_column, info.format.columns_per_frame
    scans = []
    for fs in src:
        if fs[0] is not None and fs[0].complete():
            scans.append(fs[0].field(ChanField.RANGE).copy())
        if len(scans) >= frames:
            break
    rng = np.stack(scans)
    ref = np.stack([lut(r).reshape(h, w, 3) * 1000.0 for r in scans])
    mask = rng != 0
    print(f"{int(mask.sum())} points, range up to {rng.max() / 1000:.1f} m")
    print("coef bits | length LSB | worst error mm | RMS error mm | largest multiplier")
    for cf, rf in [(12, 0), (14, 0), (16, 0), (16, 4), (18, 4), (20, 4), (22, 4), (24, 4), (24, 6), (26, 6)]:
        err = np.stack([fixed_xyz(r, m, w, cf, rf) for r in scans]) - ref
        e = err[mask]
        mult = f"{19 + rf + 1} x {cf + 3}"
        mark = "   <- RTL" if (cf, rf) == (24, 4) else ""
        print(f"  Q2.{cf:<5} | 1/{1 << rf:<4} mm | {np.abs(e).max():14.4f} | {math.sqrt((e * e).mean()):12.4f} | {mult}{mark}")


if __name__ == "__main__":
    main()
