#!/usr/bin/env python3
"""Board output vs Ouster SDK: side-by-side top view, and data for the 3D viewer.

The board app writes one float32[4] (x, y, z in metres, reflectivity) per valid record, in record order.
The C model is bit-exact with the FPGA (0 mismatches on the board), so the model tells, for every board
point, its frame, beam and column. That lets us pair each board point with the SDK point of the same pixel.

usage: board_view.py <points_board.bin> [frame_index]   (writes PNG + docs/board_view/cloud.bin)
"""
import struct, sys, os
import numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from ouster.sdk import open_source
from ouster.sdk.core import ChanField, XYZLut
import lidar

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
URBAN = ROOT + "/data/urban_drive/OS-1-128_v3.0.1_1024x10_20230216_142857"

def main():
    board = np.fromfile(sys.argv[1], dtype=np.float32).reshape(-1, 4)
    want = int(sys.argv[2]) if len(sys.argv) > 2 else 1
    cfg = lidar.Config(URBAN + ".json", crc_en=False)
    m = lidar.Model(cfg)
    fids, beams, cols, rets = [], [], [], []
    for _, pl in lidar.udp_payloads(URBAN + "-000.pcap", port=cfg.lidar_port, limit=640):
        fid = struct.unpack_from("<H", pl, 2)[0]
        n, beats = m.packet_raw(pl)
        a = np.frombuffer(beats, dtype=np.uint32, count=n * 7).reshape(n, 7)
        w5 = a[:, 5]
        v = ((w5 >> 20) & 1) == 1                      # same "point valid" bit the board app uses
        k = int(v.sum())
        fids += [fid] * k
        beams.append(((w5 >> 12) & 0xFF)[v]); cols.append((w5 & 0x7FF)[v]); rets.append(((w5 >> 11) & 1)[v])
    fids = np.array(fids); beams = np.concatenate(beams); cols = np.concatenate(cols); rets = np.concatenate(rets)
    assert len(fids) == len(board), (len(fids), len(board))
    order = list(dict.fromkeys(fids.tolist()))
    fid = order[want]
    sel = (fids == fid) & (rets == 0)
    bp, bb, bc = board[sel], beams[sel], cols[sel]

    src = open_source(URBAN + "-000.pcap", meta=[URBAN + ".json"])
    lut = XYZLut(src.sensor_info[0])
    for fs in src:
        if fs[0] is not None and fs[0].frame_id == fid:
            scan = fs[0]; break
    rng = scan.field(ChanField.RANGE)
    xyz = lut(rng).reshape(cfg.ppc, cfg.width, 3)
    refl = scan.field(ChanField.REFLECTIVITY)
    sdk_mask = rng != 0
    sp = np.column_stack([xyz[sdk_mask], refl[sdk_mask]])
    pair = xyz[bb, bc]                                  # SDK point of the same pixel
    err = np.abs(bp[:, :3] - pair).max(axis=1) * 1000   # mm
    print(f"frame id {fid}: board {len(bp):,} points, SDK {len(sp):,} points, "
          f"worst |board - SDK| {err.max():.3f} mm, mean {err.mean():.3f} mm")

    fig, ax = plt.subplots(1, 3, figsize=(21, 7.4), facecolor="black")
    def top(a, p, c, title, cmap="turbo", vmax=60):
        a.set_facecolor("black"); a.set_xticks([]); a.set_yticks([]); a.set_aspect("equal")
        mm = (np.abs(p[:, 0]) < 60) & (np.abs(p[:, 1]) < 60)
        sc = a.scatter(p[mm, 0], p[mm, 1], s=0.15 if cmap == "turbo" else 0.6, c=c[mm], cmap=cmap, vmin=0, vmax=vmax)
        a.set_xlim(-60, 60); a.set_ylim(-60, 60); a.set_title(title, color="w", fontsize=12)
        return sc
    top(ax[0], bp, bp[:, 3], f"FPGA on the KR260 (fixed point)\n{len(bp):,} points")
    top(ax[1], sp, sp[:, 3], f"Ouster SDK (double precision, reference)\n{len(sp):,} points")
    sc = top(ax[2], bp, err, f"Difference per point, same pixel\nworst {err.max():.3f} mm, mean {err.mean():.3f} mm",
             cmap="magma", vmax=0.05)
    cb = fig.colorbar(sc, ax=ax[2], fraction=0.04); cb.set_label("mm", color="w"); cb.ax.tick_params(colors="w")
    fig.suptitle(f"Top view, frame {fid}, 120 m x 120 m, colour = reflectivity (left, middle)", color="w", fontsize=14, y=0.995)
    plt.tight_layout(rect=(0, 0, 1, 0.95))
    out = ROOT + "/docs/optimization/board_100MHz/06_topview_fpga_vs_sdk.png"
    plt.savefig(out, dpi=100, facecolor="black"); print("wrote", out)

    # 3D viewer data: int16 centimetres x, y, z + uint8 reflectivity + uint8 beam
    os.makedirs(ROOT + "/docs/board_view", exist_ok=True)
    q = np.round(bp[:, :3] * 100).clip(-32768, 32767).astype("<i2")
    rec = np.zeros(len(bp), dtype=[("x", "<i2"), ("y", "<i2"), ("z", "<i2"), ("r", "u1"), ("b", "u1")])
    rec["x"], rec["y"], rec["z"] = q[:, 0], q[:, 1], q[:, 2]
    rec["r"] = bp[:, 3].clip(0, 255).astype("u1"); rec["b"] = bb.astype("u1")
    rec.tofile(ROOT + "/docs/board_view/cloud.bin")
    print("wrote docs/board_view/cloud.bin", len(bp), "points, frame", fid,
          f"worst {err.max():.3f} mm", file=open(ROOT + "/docs/board_view/cloud.txt", "w"))

if __name__ == "__main__":
    main()
