#!/usr/bin/env python3
"""Data for the workshop 3D viewer, from the board's output (workshop_points.bin).

The C model labels every board point with its frame, beam and column (the board matched the model on all
6,553,600 records). Frame 25 has no person: it is the base cloud. Every other frame is stored as the base
plus the pixels that changed (the person, and the wall pixels the person hides).
Zone counts per frame are counted from the board's points with the zone_monitor rules.
"""
import base64, json, os, struct, sys
import numpy as np
import lidar

ROOT = lidar.ROOT
URBAN = ROOT + "/data/urban_drive/OS-1-128_v3.0.1_1024x10_20230216_142857"
WS = ROOT + "/data/workshop"

board = np.fromfile(sys.argv[1], dtype=np.float32).reshape(-1, 4)
cfg = lidar.Config(URBAN + ".json")
m = lidar.Model(cfg)
F, PIX = [], []
for _, pl in lidar.udp_payloads(WS + "/workshop.pcap", port=7502):
    n, beats = m.packet_raw(pl)
    w5 = np.frombuffer(beats, dtype=np.uint32, count=n * 7).reshape(n, 7)[:, 5]
    v = ((w5 >> 20) & 1) == 1
    F.append(np.full(int(v.sum()), int(w5[0] >> 24)))
    PIX.append((((w5 >> 12) & 0xFF) * 1024 + (w5 & 0x7FF))[v])
F, PIX = np.concatenate(F), np.concatenate(PIX)
assert len(F) == len(board), (len(F), len(board))
frames = sorted(set(F.tolist()))
q = lambda p: np.round(p[:, :3] * 100).astype("<i2")       # cm

base_sel = F == frames[-1]
bpix, bpts = PIX[base_sel], board[base_sel]
bmap = {int(p): i for i, p in enumerate(bpix)}

zones = []
for line in open(WS + "/workshop_zones.txt"):
    t = line.split("#")[0].split()
    if t:
        zones.append({"name": t[0], "lo": [float(t[1]), float(t[3]), float(t[5])],
                      "hi": [float(t[2]), float(t[4]), float(t[6])], "th": int(t[7])})
Z16 = [(np.round(np.array(z["lo"]) * 16000), np.round(np.array(z["hi"]) * 16000)) for z in zones]

out = {"frames": [], "zones": zones}
blob = bytearray()
def put(a):
    off = len(blob); blob.extend(a.tobytes()); return off
rec = np.zeros(len(bpts), dtype=[("x", "<i2"), ("y", "<i2"), ("z", "<i2"), ("r", "u1"), ("p", "u1")])
qq = q(bpts); rec["x"], rec["y"], rec["z"], rec["r"] = qq[:, 0], qq[:, 1], qq[:, 2], np.clip(bpts[:, 3], 0, 255)
out["base"] = {"off": put(rec), "n": len(rec)}
for f in frames:
    sel = F == f
    pix, pts = PIX[sel], board[sel]
    fx = np.round(pts[:, :3] * 16000)                       # record units, for the zone counts
    counts = [int(np.all((fx >= lo) & (fx <= hi), axis=1).sum()) for lo, hi in Z16]
    alarm = [bool(z["th"] and c >= z["th"]) for z, c in zip(zones, counts)]
    present = set(pix.tolist())
    hide = [i for p, i in bmap.items() if p not in present]
    add = []
    for p, pt in zip(pix.tolist(), pts):
        i = bmap.get(p)
        if i is None or np.any(np.abs(bpts[i, :3] - pt[:3]) > 1e-4):
            add.append(pt)
            if i is not None: hide.append(i)
    add = np.array(add, np.float32).reshape(-1, 4)
    ar = np.zeros(len(add), dtype=rec.dtype)
    if len(add):
        aq = q(add); ar["x"], ar["y"], ar["z"], ar["r"] = aq[:, 0], aq[:, 1], aq[:, 2], np.clip(add[:, 3], 0, 255)
    out["frames"].append({"fid": int(f), "n": int(sel.sum()), "counts": counts, "alarm": alarm,
                          "hide": {"off": put(np.array(sorted(hide), "<u4")), "n": len(hide)},
                          "add": {"off": put(ar), "n": len(ar)}})
    print(f"frame {f:2d}: {sel.sum():6d} pts, changed {len(ar):5d}, counts {counts}, alarms {[z['name'] for z, a in zip(zones, alarm) if a]}")
scene = json.load(open(WS + "/workshop_scene.json"))
out["path"] = scene["path"]; out["sensor_world"] = scene["sensor_world"]
tpl = open(ROOT + "/docs/workshop_view/template.html").read()
html = tpl.replace("@META@", json.dumps(out)).replace("@DATA@", base64.b64encode(bytes(blob)).decode())
open(ROOT + "/docs/workshop_view/index.html", "w").write(html)
print("blob", len(blob) // 1024, "KB; html", len(html) // 1024, "KB")
