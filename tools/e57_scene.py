#!/usr/bin/env python3
"""Turn a terrestrial laser scan (E57) into real Ouster OS-1-128 lidar packets, with a person walking.

A virtual OS-1-128 (the Urban Drive sensor's metadata JSON: beam angles, beam offset, profile
RNG19_RFL8_SIG16_NIR16_DUAL) stands in the scanned room. For every frame the script finds, for each
of the 128 x 1024 pixels, the nearest surface along that pixel's ray (a z-buffer over the scan points
and the person's points), and writes the range in mm, a reflectivity from the scan intensity, a
signal and a near-IR value. The packets copy the header layout of a real frame from the Urban Drive
recording; only frame ids and pixel data change. Output: a pcap (UDP 7502, readable by the Ouster
SDK) and a board pack for lidar_app, plus a zone file for the 3D zone monitor.

The geometry is the inverse of golden/lidar_model.c (lm_xyz), so the FPGA's XYZ of a pixel lands on
the scan surface that the pixel's ray hits (within the pixel's angular size).

usage: e57_scene.py <scan.e57> <out_dir> [frames]
"""
import json
import math
import os
import struct
import sys

import numpy as np

import lidar
import make_board_pack

ROOT = lidar.ROOT
URBAN = os.path.join(ROOT, "data", "urban_drive", "OS-1-128_v3.0.1_1024x10_20230216_142857")
SENSOR_WORLD = np.array([0.0854249, -2.08696249, 1.69649235])   # scan 0 position (from the E57 pose)

# Zones in WORLD metres (floor z = 0): name, x, y, z ranges, threshold above the empty-room count.
ZONES_WORLD = [
    ("machine_A", (-2.8, -0.7), (-2.6, -1.62), (0.15, 2.0), 25),   # operator area, front of the left table
    ("machine_B", (0.8, 2.6), (-2.6, -1.72), (0.15, 2.0), 25),     # operator area, front of the right table
    ("sensor_1m", (-0.92, 1.08), (-3.09, -1.09), (0.15, 2.2), 25), # 1 m keep-out square around the sensor
    ("whole_room", (-5.5, 3.6), (-4.5, 2.9), (0.15, 3.0), 0),      # counts only, no alarm (threshold 0)
]


def load_scan(path):
    import pye57
    e = pye57.E57(path)
    parts = []
    for i in range(e.scan_count):
        d = e.read_scan(i, intensity=True, colors=True, ignore_missing_fields=True, transform=True)
        x = d["cartesianX"]
        m = np.isfinite(x) & (x != 0)
        rgb = np.stack([d["colorRed"][m], d["colorGreen"][m], d["colorBlue"][m]], 1).astype(np.float32)
        parts.append((np.stack([x[m], d["cartesianY"][m], d["cartesianZ"][m]], 1), d["intensity"][m].astype(np.float32), rgb))
    P = np.concatenate([p[0] for p in parts])
    I = np.concatenate([p[1] for p in parts])
    G = np.concatenate([p[2] for p in parts]).mean(1)
    return P, I, G


def person_points(cx, cy, heading, rng):
    """A simple standing person: legs, torso, arms, head. About 1.75 m tall. Surface points, metres."""
    pts = []
    def cyl(x0, y0, rx, ry, z0, z1, n):
        a = rng.uniform(0, 2 * np.pi, n)
        z = rng.uniform(z0, z1, n)
        pts.append(np.stack([x0 + rx * np.cos(a), y0 + ry * np.sin(a), z], 1))
    cyl(0, -0.10, 0.08, 0.08, 0.0, 0.85, 20000)     # legs
    cyl(0, 0.10, 0.08, 0.08, 0.0, 0.85, 20000)
    cyl(0, 0, 0.13, 0.21, 0.85, 1.45, 40000)        # torso
    cyl(0, -0.27, 0.05, 0.05, 0.80, 1.42, 8000)     # arms
    cyl(0, 0.27, 0.05, 0.05, 0.80, 1.42, 8000)
    u = rng.normal(size=(15000, 3)); u /= np.linalg.norm(u, axis=1, keepdims=True)
    pts.append(u * 0.11 + [0, 0, 1.60])             # head
    p = np.concatenate(pts)
    c, s = math.cos(heading), math.sin(heading)
    p = p @ np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]])
    return p + [cx, cy, 0.0]


def walk_path(frames):
    """Positions (x, y, heading) of the person per frame: in from the right, stop at machine A, leave."""
    keys = [(2.9, -3.3), (1.2, -3.0), (-0.6, -2.85), (-1.7, -2.15), (-1.7, -2.15), (-1.7, -2.15), (-3.4, -3.4)]
    t = np.linspace(0, len(keys) - 1, frames)
    out = []
    for v in t:
        i = min(int(v), len(keys) - 2)
        f = v - i
        x = keys[i][0] + f * (keys[i + 1][0] - keys[i][0])
        y = keys[i][1] + f * (keys[i + 1][1] - keys[i][1])
        dx, dy = keys[i + 1][0] - keys[i][0], keys[i + 1][1] - keys[i][1]
        out.append((x, y, math.atan2(dy, dx) if dx or dy else 0.0))
    return out


class Sensor:
    """Inverse of lm_xyz for one sensor JSON."""

    def __init__(self, json_path):
        self.cfg = cfg = lidar.Config(json_path)
        m = json.load(open(json_path))
        g = lambda k: next(lidar._find(m, k))
        self.alt = np.radians(np.array(g("beam_altitude_angles")))
        self.th = -np.radians(np.array(g("beam_azimuth_angles")))
        self.n = cfg.n_q4 / 16.0 / 1000.0                    # m
        self.bx = -cfg.bx_q4 / 16.0 / 1000.0                 # lidar frame (sign -1 folded in the config)
        self.zoff = cfg.bz_q4 / 16.0 / 1000.0
        self.W, self.H = cfg.width, cfg.ppc
        order = np.argsort(self.alt)
        self.alt_sorted, self.alt_order = self.alt[order], order

    def project(self, P):
        """P: sensor-frame points (m). Returns pixel index (beam*W + col), ray distance t (m); -1 if outside."""
        L = np.stack([-P[:, 0], -P[:, 1], P[:, 2] - self.zoff], 1)
        rho = np.hypot(L[:, 0], L[:, 1])
        el = np.arctan2(L[:, 2], rho - self.bx)
        k = np.clip(np.searchsorted(self.alt_sorted, el), 1, self.H - 1)
        lo, hi = self.alt_sorted[k - 1], self.alt_sorted[k]
        k = np.where(el - lo < hi - el, k - 1, k)
        beam = self.alt_order[k]
        half = 0.5 * np.median(np.diff(self.alt_sorted))
        ok = np.abs(el - self.alt[beam]) <= half
        psi = np.arctan2(L[:, 1], L[:, 0])
        theta = psi - self.th[beam]                           # encoder angle; th_enc = -2*pi*idx/2048
        idx = np.mod(np.round(-theta * 2048 / (2 * np.pi)), 2048).astype(np.int64)
        col = (idx >> self.cfg.col_shift) % self.W
        th_c = -2 * np.pi * (col << self.cfg.col_shift) / 2048.0
        a = th_c + self.th[beam]
        u = np.stack([np.cos(self.alt[beam]) * np.cos(a), np.cos(self.alt[beam]) * np.sin(a), np.sin(self.alt[beam])], 1)
        O = np.stack([self.bx * np.cos(th_c), self.bx * np.sin(th_c), np.zeros_like(th_c)], 1)
        t = np.einsum("ij,ij->i", L - O, u)
        ok &= t > 0.3
        pix = np.where(ok, beam * self.W + col, -1)
        return pix, t


def zbuffer(sensor, P, vals):
    """Nearest point per pixel. vals: (N, k) per-point values. Returns t (H*W, inf = none) and values."""
    pix, t = sensor.project(P)
    m = pix >= 0
    pix, t, vals = pix[m], t[m], vals[m]
    o = np.lexsort((t, pix))                                  # by pixel, nearest first
    pix, t, vals = pix[o], t[o], vals[o]
    first = np.r_[True, pix[1:] != pix[:-1]]
    T = np.full(sensor.W * sensor.H, np.inf)
    V = np.zeros((sensor.W * sensor.H, vals.shape[1]), np.float32)
    T[pix[first]] = t[first]
    V[pix[first]] = vals[first]
    return T, V


def template_frame(n_pkts=64):
    """64 packets of one complete frame of the Urban Drive recording, columns 0..1023 in order."""
    cfg = lidar.Config(URBAN + ".json")
    pk = [p for _, p in lidar.udp_payloads(URBAN + "-000.pcap", port=cfg.lidar_port, limit=400)]
    for s in range(len(pk) - n_pkts):
        cols = [struct.unpack_from("<I", p, 4 * (8 + 2))[0] & 0xFFFF for p in pk[s:s + n_pkts]]
        if cols == list(range(0, 1024, 16)):
            return pk[s:s + n_pkts]
    raise RuntimeError("no complete frame in the first packets")


def build_packets(tmpl, frame_id, rng_mm, refl, sig, nir, H=128, W=1024, cpp=16):
    out = []
    for p, t in enumerate(tmpl):
        a = np.frombuffer(t, dtype="<u4").copy()
        a[0] = (a[0] & 0xFFFF) | ((frame_id & 0xFFFF) << 16)
        for c in range(cpp):
            col = p * cpp + c
            base = 8 + c * (3 + H * 4) + 3
            px = slice(col, None, W)                       # beam-major arrays: pixel = beam*W + col
            w0 = (rng_mm[px] & 0x7FFFF) | (refl[px].astype(np.uint32) << 24)
            a[base + 0:base + 4 * H:4] = w0
            a[base + 1:base + 4 * H:4] = 0                  # no second return
            a[base + 2:base + 4 * H:4] = sig[px]
            a[base + 3:base + 4 * H:4] = nir[px]
        out.append(a.tobytes())
    return out


def write_pcap(path, payloads, port=7502):
    with open(path, "wb") as f:
        f.write(struct.pack("<IHHiIII", 0xA1B2C3D4, 2, 4, 0, 0, 65535, 1))
        for k, pl in enumerate(payloads):
            udp = struct.pack(">HHHH", 7502, port, 8 + len(pl), 0) + pl
            tot = 20 + len(udp)
            ip = bytearray(struct.pack(">BBHHHBBH4s4s", 0x45, 0, tot, k & 0xFFFF, 0, 64, 17, 0,
                                       bytes([192, 168, 1, 50]), bytes([192, 168, 1, 10])))
            cs = sum(struct.unpack(">10H", ip))
            cs = (cs & 0xFFFF) + (cs >> 16); cs = (cs & 0xFFFF) + (cs >> 16)
            ip[10:12] = struct.pack(">H", ~cs & 0xFFFF)
            frame = b"\xff" * 6 + b"\x02\x00\x00\x00\x00\x01" + b"\x08\x00" + bytes(ip) + udp
            ts = 1_700_000_000 + k * 0.0015625                # 640 packets/s
            f.write(struct.pack("<IIII", int(ts), int((ts % 1) * 1e6), len(frame), len(frame)) + frame)


def main():
    scan, out = sys.argv[1], sys.argv[2]
    frames = int(sys.argv[3]) if len(sys.argv) > 3 else 24
    os.makedirs(out, exist_ok=True)
    rng = np.random.default_rng(1)
    sensor = Sensor(URBAN + ".json")
    print("loading", scan)
    P, I, G = load_scan(scan)
    Ps = P - SENSOR_WORLD
    print(f"{len(P):,} scan points; z-buffer of the empty room")
    refl = np.clip(I / 65535.0 * 100.0, 1, 255)
    vals = np.stack([refl, I / 4.0, G * 40.0], 1).astype(np.float32)
    T0, V0 = zbuffer(sensor, Ps, vals)
    tmpl = template_frame()
    payloads, path = [], walk_path(frames)
    for f, (x, y, hd) in enumerate(path):
        pp = person_points(x, y, hd, rng) - SENSOR_WORLD
        pv = np.tile(np.array([[30.0, 9000.0, 4000.0]], np.float32), (len(pp), 1))
        T1, V1 = zbuffer(sensor, pp, pv)
        near = T1 < T0
        T = np.where(near, T1, T0)
        V = np.where(near[:, None], V1, V0)
        hit = np.isfinite(T)
        rmm = np.where(hit, np.round((T + sensor.n) * 1000.0), 0).astype(np.uint32)
        payloads += build_packets(tmpl, 1 + f, rmm, np.where(hit, V[:, 0], 0).astype(np.uint32),
                                  np.where(hit, np.clip(V[:, 1], 0, 65535), 0).astype(np.uint32),
                                  np.where(hit, np.clip(V[:, 2], 0, 65535), 0).astype(np.uint32))
        print(f"frame {1 + f:2d}: person at ({x:5.2f}, {y:5.2f}) m, {int(near.sum()):5d} person pixels, {int(hit.sum()):6d} returns")
    # one extra empty-room frame at the end, so that the last person frame is finished by a new frame id
    rmm = np.where(np.isfinite(T0), np.round((T0 + sensor.n) * 1000.0), 0).astype(np.uint32)
    hit0 = np.isfinite(T0)
    payloads += build_packets(tmpl, 1 + frames, rmm, np.where(hit0, V0[:, 0], 0).astype(np.uint32),
                              np.where(hit0, np.clip(V0[:, 1], 0, 65535), 0).astype(np.uint32),
                              np.where(hit0, np.clip(V0[:, 2], 0, 65535), 0).astype(np.uint32))
    pcap = os.path.join(out, "workshop.pcap")
    write_pcap(pcap, payloads)
    data, n = make_board_pack.build_pack(pcap, URBAN + ".json", packets=len(payloads))
    open(os.path.join(out, "workshop_pack.bin"), "wb").write(data)
    # Reference zone counts per frame (C model records + the zone_monitor rules), to set thresholds
    # above the empty room's own count and to print the expected alarms.
    cfg = lidar.Config(URBAN + ".json")
    model = lidar.Model(cfg)
    s = SENSOR_WORLD
    boxes = [([round((xr[0] - s[0]) * 16000), round((yr[0] - s[1]) * 16000), round((zr[0] - s[2]) * 16000)],
              [round((xr[1] - s[0]) * 16000), round((yr[1] - s[1]) * 16000), round((zr[1] - s[2]) * 16000)])
             for _, xr, yr, zr, _ in ZONES_WORLD]
    counts = {}
    for pl in payloads:
        n, beats = model.packet_raw(pl)
        a = np.frombuffer(beats, dtype=np.uint32, count=n * 7).reshape(n, 7)
        v = ((a[:, 5] >> 20) & 1) == 1
        fid = int(a[0, 5] >> 24)
        xyz = a[v, :3].view(np.int32)
        c = counts.setdefault(fid, [0] * len(boxes))
        for z, (lo, hi) in enumerate(boxes):
            c[z] += int(np.all((xyz >= lo) & (xyz <= hi), axis=1).sum())
    empty = counts[(1 + frames) & 0xFF]
    thresh = [0 if th == 0 else empty[z] + th for z, (_, _, _, _, th) in enumerate(ZONES_WORLD)]
    print("empty-room counts", empty, "-> thresholds", thresh)
    for fid in sorted(counts):
        c = counts[fid]
        al = [ZONES_WORLD[z][0] for z in range(len(c)) if thresh[z] and c[z] >= thresh[z]]
        print(f"  expected frame {fid:2d}: counts {c}  alarms {al}")
    with open(os.path.join(out, "workshop_zones.txt"), "w") as f:
        f.write("# zones in the SENSOR frame, metres: name xmin xmax ymin ymax zmin zmax threshold\n")
        f.write(f"# sensor at world {SENSOR_WORLD.round(3).tolist()} (E57 scan 0 position), floor at world z = 0\n")
        for (name, xr, yr, zr, _), th_z in zip(ZONES_WORLD, thresh):
            f.write(f"{name} {xr[0]-s[0]:.3f} {xr[1]-s[0]:.3f} {yr[0]-s[1]:.3f} {yr[1]-s[1]:.3f} "
                    f"{zr[0]-s[2]:.3f} {zr[1]-s[2]:.3f} {th_z}\n")
    json.dump({"frames": frames, "path": path, "sensor_world": SENSOR_WORLD.tolist()},
              open(os.path.join(out, "workshop_scene.json"), "w"), indent=1)
    print(f"wrote {pcap} ({len(payloads)} packets), workshop_pack.bin, workshop_zones.txt")


if __name__ == "__main__":
    main()
