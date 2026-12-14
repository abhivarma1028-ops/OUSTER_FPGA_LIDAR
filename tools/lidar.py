"""Host-side helpers: pcap reader, table generation from the sensor metadata,
and a ctypes wrapper for the C reference model (golden/lidar_model.c)."""
import ctypes
import json
import math
import os
import struct

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CF = 24
PROFILES = {"RNG19_RFL8_SIG16_NIR16_DUAL": 0, "RNG19_RFL8_SIG16_NIR16": 1, "RNG15_RFL8_NIR8": 2}
WORDS_PER_PIXEL = {0: 4, 1: 3, 2: 1}


def q24(v):
    """Real number to signed Q2.24, round half up."""
    return int(math.floor(v * (1 << CF) + 0.5))


def q4(v):
    return int(math.floor(v * 16 + 0.5))


def _find(obj, key):
    if isinstance(obj, dict):
        for k, v in obj.items():
            if k == key:
                yield v
            yield from _find(v, key)


def udp_payloads(pcap_path, port=None, limit=None):
    """Yield (dst_port, payload) for each unfragmented IPv4 UDP frame of a classic pcap."""
    n = 0
    with open(pcap_path, "rb") as f:
        gh = f.read(24)
        magic = struct.unpack("<I", gh[:4])[0]
        if magic not in (0xA1B2C3D4, 0xA1B23C4D):
            raise ValueError("not a little-endian classic pcap")
        if struct.unpack("<I", gh[20:24])[0] != 1:
            raise ValueError("link type is not Ethernet")
        while True:
            h = f.read(16)
            if len(h) < 16:
                return
            cap = struct.unpack("<I", h[8:12])[0]
            d = f.read(cap)
            if d[12:14] != b"\x08\x00" or d[23] != 17:
                continue
            if struct.unpack(">H", d[20:22])[0] & 0x3FFF:
                raise ValueError("fragmented IP is not supported")
            ihl = (d[14] & 0xF) * 4
            u = 14 + ihl
            dport, ulen = struct.unpack(">HH", d[u + 2:u + 6])
            if port is not None and dport != port:
                continue
            yield dport, d[u + 8:u + ulen]
            n += 1
            if limit is not None and n >= limit:
                return


class LmCfg(ctypes.Structure):
    _fields_ = [("profile", ctypes.c_int32), ("ppc", ctypes.c_int32), ("cpp", ctypes.c_int32),
                ("crc_en", ctypes.c_int32), ("col_shift", ctypes.c_int32),
                ("n_q4", ctypes.c_int32), ("bx_q4", ctypes.c_int32), ("bz_q4", ctypes.c_int32),
                ("A", ctypes.c_int32 * 256), ("B", ctypes.c_int32 * 256),
                ("S", ctypes.c_int32 * 256),
                ("ce", ctypes.c_int32 * 2048), ("se", ctypes.c_int32 * 2048),
                ("fault", ctypes.c_uint8 * 256)]


class LmState(ctypes.Structure):
    _fields_ = [("have", ctypes.c_int32), ("frame_bad", ctypes.c_int32),
                ("prev_meas", ctypes.c_uint32), ("prev_frame", ctypes.c_uint32),
                ("lost_cols", ctypes.c_uint32), ("gaps", ctypes.c_uint32),
                ("reorder", ctypes.c_uint32), ("frames", ctypes.c_uint32),
                ("bad_frames", ctypes.c_uint32), ("lost_frames", ctypes.c_uint32),
                ("tbl_fault", ctypes.c_uint32), ("points", ctypes.c_uint32)]


class LmBeat(ctypes.Structure):
    _fields_ = [("w", ctypes.c_uint32 * 6), ("last", ctypes.c_uint8), ("err", ctypes.c_uint8)]


def enc_table():
    """Encoder table for 2048 steps. th_enc = 2*pi - k*2*pi/2048."""
    ce = [q24(math.cos(2 * math.pi * k / 2048)) for k in range(2048)]
    se = [q24(-math.sin(2 * math.pi * k / 2048)) for k in range(2048)]
    return ce, se


def write_enc_rom(path):
    ce, se = enc_table()
    mask = (1 << 26) - 1
    with open(path, "w") as f:
        for c, s in zip(ce, se):
            f.write("%013x\n" % (((s & mask) << 26) | (c & mask)))


class Config:
    """Everything the core needs, derived from the sensor metadata JSON."""

    def __init__(self, json_path, crc_en=False, sensor_frame=True):
        m = json.load(open(json_path))
        g = lambda k, d=None: next(_find(m, k), d)
        self.profile_name = g("udp_profile_lidar")
        self.profile = PROFILES[self.profile_name]
        self.ppc = g("pixels_per_column")
        self.cpp = g("columns_per_packet")
        self.width = g("columns_per_frame")
        self.col_shift = {2048: 0, 1024: 1, 512: 2}[self.width]
        self.crc_en = int(crc_en)
        self.lidar_port = g("udp_port_lidar", 7502)
        alt = g("beam_altitude_angles")
        az = g("beam_azimuth_angles")
        b2l = g("beam_to_lidar_transform")
        if b2l:
            bx, bz = b2l[3], b2l[11]
        else:  # older firmware gives only the distance
            bx, bz = g("lidar_origin_to_beam_origin_mm"), 0.0
        n = bx if bz == 0 else math.hypot(bx, bz)
        # The lidar-to-sensor transform of every OS sensor is a 180 degree turn
        # about Z plus a Z offset. The host folds it into the tables.
        sign, tz = 1.0, 0.0
        if sensor_frame:
            l2s = g("lidar_to_sensor_transform")
            rot = [l2s[0], l2s[1], l2s[2], l2s[4], l2s[5], l2s[6], l2s[8], l2s[9], l2s[10]]
            if rot != [-1, 0, 0, 0, -1, 0, 0, 0, 1] or l2s[3] or l2s[7]:
                raise ValueError("unsupported lidar_to_sensor_transform")
            sign, tz = -1.0, l2s[11]
        self.n_q4 = q4(n)
        self.bx_q4 = q4(sign * bx)
        self.bz_q4 = q4(bz + tz)
        self.A, self.B, self.S = [], [], []
        for i in range(self.ppc):
            th = -az[i] * math.pi / 180.0
            ph = alt[i] * math.pi / 180.0
            self.A.append(q24(sign * math.cos(th) * math.cos(ph)))
            self.B.append(q24(sign * math.sin(th) * math.cos(ph)))
            self.S.append(q24(math.sin(ph)))
        self.ce, self.se = enc_table()
        self.expected_words = 8 + self.cpp * (3 + self.ppc * WORDS_PER_PIXEL[self.profile]) + 8

    def table_words(self):
        """Beam table write data, {S, B, A}, 78 bits each."""
        mask = (1 << 26) - 1
        return [((s & mask) << 52) | ((b & mask) << 26) | (a & mask)
                for a, b, s in zip(self.A, self.B, self.S)]

    def c_struct(self):
        c = LmCfg()
        c.profile, c.ppc, c.cpp, c.crc_en, c.col_shift = (
            self.profile, self.ppc, self.cpp, self.crc_en, self.col_shift)
        c.n_q4, c.bx_q4, c.bz_q4 = self.n_q4, self.bx_q4, self.bz_q4
        for i in range(self.ppc):
            c.A[i], c.B[i], c.S[i] = self.A[i], self.B[i], self.S[i]
        for k in range(2048):
            c.ce[k], c.se[k] = self.ce[k], self.se[k]
        return c


class Model:
    """The C reference model."""

    def __init__(self, cfg):
        so = os.path.join(ROOT, "golden", "liblidar_model.so")
        self.lib = ctypes.CDLL(so)
        self.lib.lm_crc64.restype = ctypes.c_uint64
        self.lib.lm_crc64.argtypes = [ctypes.c_char_p, ctypes.c_size_t]
        self.lib.lm_packet.restype = ctypes.c_int
        self.cfg = cfg
        self.c = cfg.c_struct()
        self.state = LmState()
        self.buf = (LmBeat * (2 * cfg.ppc * cfg.cpp + 1))()

    def set_crc_en(self, en):
        self.c.crc_en = int(en)

    def reset(self):
        """DUT reset: the lost-packet monitor and the counters restart."""
        self.state = LmState()

    def set_fault(self, beam, on=True):
        self.c.fault[beam] = int(on)

    def crc64(self, data):
        return self.lib.lm_crc64(bytes(data), len(data))

    def packet(self, payload):
        """Return a list of (192-bit data, last, err) for one UDP payload."""
        payload = bytes(payload)
        n = self.lib.lm_packet(ctypes.byref(self.c), ctypes.byref(self.state), payload, ctypes.c_size_t(len(payload)), self.buf)
        out = []
        for i in range(n):
            b = self.buf[i]
            v = 0
            for k in range(6):
                v |= b.w[k] << (32 * k)
            out.append((v, b.last, b.err))
        return out

    def packet_raw(self, payload):
        payload = bytes(payload)
        n = self.lib.lm_packet(ctypes.byref(self.c), ctypes.byref(self.state), payload, ctypes.c_size_t(len(payload)), self.buf)
        return n, self.buf
