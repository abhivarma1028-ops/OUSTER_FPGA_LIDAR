"""cocotb tests: lidar_core RTL against the C reference model, on real
Ouster recordings and on damaged packets."""
import os
import random
import struct

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, Timer

import lidar

DATA = os.path.join(lidar.ROOT, "data")
URBAN = (os.path.join(DATA, "urban_drive", "OS-1-128_v3.0.1_1024x10_20230216_142857-000.pcap"),
         os.path.join(DATA, "urban_drive", "OS-1-128_v3.0.1_1024x10_20230216_142857.json"))
CRC = (os.path.join(DATA, "sdk_tests", "crc_test.pcap"), os.path.join(DATA, "sdk_tests", "crc_test.json"))
LB = (os.path.join(DATA, "sdk_tests", "OS-1-128_v2.3.0_1024x10_lb_n3.pcap"),
      os.path.join(DATA, "sdk_tests", "OS-1-128_v2.3.0_1024x10.json"))
SINGLE = (os.path.join(DATA, "sdk_tests", "shot_limiting_test.pcap"),
          os.path.join(DATA, "sdk_tests", "shot_limiting_test.json"))


def packets(rec, n, port=7502, skip=0):
    out = [p for _, p in lidar.udp_payloads(rec[0], port=port, limit=n + skip)]
    return out[skip:]


async def setup(dut, cfg, wd_timeout=0, inject=None):
    """Reset, apply the configuration, load the beam table.
    inject: {beam: parity flip mask} stores wrong parity for those beams."""
    inject = inject or {}
    cocotb.start_soon(Clock(dut.clk, 5, unit="ns").start())
    dut.rst_n.value = 0
    dut.s_axis_tvalid.value = 0
    dut.s_axis_tlast.value = 0
    dut.s_axis_tdata.value = 0
    dut.m_axis_tready.value = 0
    dut.tbl_we.value = 0
    dut.tbl_inject.value = 0
    dut.cfg_wd_timeout.value = wd_timeout
    dut.cfg_profile.value = cfg.profile
    dut.cfg_ppc.value = cfg.ppc
    dut.cfg_cpp.value = cfg.cpp
    dut.cfg_crc_en.value = cfg.crc_en
    dut.cfg_col_shift.value = cfg.col_shift
    dut.cfg_n_q4.value = cfg.n_q4
    dut.cfg_bx_q4.value = cfg.bx_q4 & 0xFFFFF
    dut.cfg_bz_q4.value = cfg.bz_q4 & 0xFFFFF
    for _ in range(4):
        await FallingEdge(dut.clk)
    dut.rst_n.value = 1
    for i, w in enumerate(cfg.table_words()):
        dut.tbl_we.value = 1
        dut.tbl_addr.value = i
        dut.tbl_wdata.value = w
        dut.tbl_inject.value = inject.get(i, 0)
        await FallingEdge(dut.clk)
    dut.tbl_we.value = 0
    dut.tbl_inject.value = 0
    await FallingEdge(dut.clk)


async def run(dut, pkts, p_valid=1.0, p_ready=1.0, seed=1, idle_end=40):
    """Send the packets. Return the list of (data, last, user) beats seen."""
    rng = random.Random(seed)
    words = []
    for p in pkts:
        nw = len(p) // 4
        ws = struct.unpack("<%dI" % nw, p[: nw * 4])
        words += [(w, i == nw - 1) for i, w in enumerate(ws)]
    got, i, idle = [], 0, 0
    while idle < idle_end:
        await FallingEdge(dut.clk)
        send = i < len(words) and rng.random() < p_valid
        dut.s_axis_tvalid.value = int(send)
        if send:
            dut.s_axis_tdata.value = words[i][0]
            dut.s_axis_tlast.value = int(words[i][1])
        ready = rng.random() < p_ready
        dut.m_axis_tready.value = int(ready)
        await Timer(1, unit="ns")
        active = False
        if send and int(dut.s_axis_tready.value):
            i += 1
            active = True
        if ready and int(dut.m_axis_tvalid.value):
            got.append((int(dut.m_axis_tdata.value), int(dut.m_axis_tlast.value),
                        int(dut.m_axis_tuser.value)))
            active = True
        idle = 0 if (active or i < len(words)) else idle + 1
    dut.s_axis_tvalid.value = 0
    return got


def expect(model, pkts):
    out = []
    for p in pkts:
        out += model.packet(p)
    return out


STATS = ["lost_cols", "gaps", "reorder", "frames", "bad_frames", "lost_frames", "tbl_fault", "points"]


def compare_stats(dut, model):
    """The reliability counters of the DUT against the model."""
    for name in STATS:
        rtl = int(getattr(dut, "cnt_" + name).value)
        ref = getattr(model.state, name)
        assert rtl == ref, f"cnt_{name}: RTL {rtl}, model {ref}"
    dut._log.info("counters match: " + ", ".join(f"{n}={getattr(model.state, n)}" for n in STATS))


def compare(dut, got, exp):
    assert len(got) == len(exp), f"beat count: RTL {len(got)}, model {len(exp)}"
    for k, (g, e) in enumerate(zip(got, exp)):
        assert g == e, f"beat {k}: RTL {g[0]:048x} last={g[1]} err={g[2]}, model {e[0]:048x} last={e[1]} err={e[2]}"
    dut._log.info("%d beats match the reference model", len(got))


@cocotb.test()
async def dual_return_real_data(dut):
    """Urban Drive recording, dual return, full speed."""
    cfg = lidar.Config(URBAN[1])
    await setup(dut, cfg)
    pkts = packets(URBAN, 4, skip=100)
    got = await run(dut, pkts)
    model = lidar.Model(cfg)
    compare(dut, got, expect(model, pkts))
    compare_stats(dut, model)
    assert int(dut.cnt_pkt_ok.value) == 4


@cocotb.test()
async def dual_return_backpressure(dut):
    """Same data with random input gaps and random output back-pressure."""
    cfg = lidar.Config(URBAN[1])
    await setup(dut, cfg)
    pkts = packets(URBAN, 2, skip=300)
    got = await run(dut, pkts, p_valid=0.7, p_ready=0.5, seed=7)
    compare(dut, got, expect(lidar.Model(cfg), pkts))


@cocotb.test()
async def single_return_crc(dut):
    """Single-return profile with the CRC check on."""
    cfg = lidar.Config(SINGLE[1], crc_en=True)
    await setup(dut, cfg)
    pkts = packets(SINGLE, 1, port=None)
    got = await run(dut, pkts, p_ready=0.8, seed=3)
    exp = expect(lidar.Model(cfg), pkts)
    assert exp[-1][2] == 0, "the recorded packet has a good CRC"
    compare(dut, got, exp)
    assert int(dut.cnt_pkt_ok.value) == 1 and int(dut.cnt_crc_err.value) == 0


@cocotb.test()
async def low_data_profile_crc(dut):
    """Low-data profile at one pixel per clock, CRC on, one packet corrupted."""
    cfg = lidar.Config(CRC[1], crc_en=True)
    await setup(dut, cfg)
    pkts = packets(CRC, 6)
    bad = bytearray(pkts[2])
    bad[5000] ^= 0x10                       # one flipped bit
    pkts[2] = bytes(bad)
    got = await run(dut, pkts)
    exp = expect(lidar.Model(cfg), pkts)
    assert sum(e[2] for e in exp) == 1
    compare(dut, got, exp)
    assert int(dut.cnt_pkt_ok.value) == 5 and int(dut.cnt_crc_err.value) == 1


@cocotb.test()
async def damaged_packets(dut):
    """Truncated, too-long and wrong-type packets. The core must recover."""
    cfg = lidar.Config(LB[1])
    await setup(dut, cfg)
    good = packets(LB, 8)
    n = len(good[0])
    imu = b"\x00" * 48                                      # not a lidar packet
    wrong_type = b"\x02\x00" + good[1][2:]
    pkts = [
        good[0],
        good[1][:4],                    # cut in the first word
        good[1][:20],                   # cut in the packet header
        good[1][:32 + 8],               # cut in a column header
        good[1][:32 + 12 + 4 * 57],     # cut in the pixels
        good[2],
        good[3][: n - 32],              # cut at the last pixel
        good[3][: n - 28],              # cut in the footer
        good[3][: n - 4],               # one word short
        good[4],
        good[5] + b"\xAA" * 16,         # too long
        imu,
        wrong_type,
        b"\x02\x00\x00\x00",            # wrong type, one word
        good[6],
        good[7],
    ]
    model = lidar.Model(cfg)
    exp = expect(model, pkts)
    got = await run(dut, pkts, p_valid=0.9, p_ready=0.8, seed=11)
    compare(dut, got, exp)
    assert int(dut.cnt_pkt_ok.value) == 5
    assert int(dut.cnt_len_err.value) == 8
    assert int(dut.cnt_type_err.value) == 3


@cocotb.test()
async def random_cuts(dut):
    """Packets cut at random lengths, mixed with good packets."""
    cfg = lidar.Config(LB[1])
    await setup(dut, cfg)
    good = packets(LB, 12, skip=20)
    rng = random.Random(5)
    pkts = []
    for g in good:
        r = rng.random()
        if r < 0.4:
            pkts.append(g[: 4 * rng.randrange(1, len(g) // 4)])
        elif r < 0.5:
            pkts.append(g + bytes(4 * rng.randrange(1, 9)))
        else:
            pkts.append(g)
    got = await run(dut, pkts, p_valid=0.8, p_ready=0.6, seed=13)
    model = lidar.Model(cfg)
    compare(dut, got, expect(model, pkts))
    compare_stats(dut, model)


@cocotb.test()
async def lost_packets(dut):
    """Real recording with packets removed: single loss, burst loss, loss
    across a frame boundary, a repeated packet and swapped packets."""
    cfg = lidar.Config(LB[1])
    await setup(dut, cfg)
    p = packets(LB, 150)                # 64 packets per frame
    drop = {5, 20, 21, 22, 62, 63, 64, 65, 100}
    pkts = [x for i, x in enumerate(p) if i not in drop]
    pkts.insert(30, pkts[30])           # repeated packet
    pkts[80], pkts[81] = pkts[81], pkts[80]     # swapped packets
    got = await run(dut, pkts)
    model = lidar.Model(cfg)
    compare(dut, got, expect(model, pkts))
    compare_stats(dut, model)
    s = model.state
    assert s.lost_cols >= 16 * len(drop) and s.gaps >= 5 and s.reorder >= 2 and s.bad_frames >= 2


@cocotb.test()
async def table_fault(dut):
    """Wrong parity in three beam table entries. Those beams give no points;
    all other beams are correct. A rewrite of the table repairs it."""
    cfg = lidar.Config(URBAN[1])
    faults = {0: 0b001, 57: 0b010, 127: 0b100}
    await setup(dut, cfg, inject=faults)
    pkts = packets(URBAN, 2, skip=500)
    model = lidar.Model(cfg)
    for b in faults:
        model.set_fault(b)
    exp = expect(model, pkts)
    got = await run(dut, pkts, p_ready=0.8, seed=21)
    compare(dut, got, exp)
    compare_stats(dut, model)
    assert model.state.tbl_fault > 0 and int(dut.st_fault.value) == 1
    for d, _, _ in got:                 # no valid point from a damaged beam
        beam = (d >> (160 + 12)) & 0xFF
        if beam in faults:
            assert (d >> (160 + 20)) & 1 == 0 and d & ((1 << 96) - 1) == 0
    # repair: write the table again with good parity
    for i, w in enumerate(cfg.table_words()):
        dut.tbl_we.value = 1
        dut.tbl_addr.value = i
        dut.tbl_wdata.value = w
        await FallingEdge(dut.clk)
    dut.tbl_we.value = 0
    for b in faults:
        model.set_fault(b, False)
    before = model.state.tbl_fault
    pkts = packets(URBAN, 1, skip=600)
    got = await run(dut, pkts)
    compare(dut, got, expect(model, pkts))
    assert model.state.tbl_fault == before and int(dut.cnt_tbl_fault.value) == before


@cocotb.test()
async def link_watchdog(dut):
    """The link goes down after the timeout without data and comes back with data."""
    cfg = lidar.Config(LB[1])
    await setup(dut, cfg, wd_timeout=300)
    assert int(dut.st_link_up.value) == 0, "not armed before the first word"
    pkts = packets(LB, 2)
    await run(dut, pkts[:1], idle_end=100)
    assert int(dut.st_link_up.value) == 1 and int(dut.cnt_link_loss.value) == 0
    for _ in range(320):
        await FallingEdge(dut.clk)
    assert int(dut.st_link_up.value) == 0 and int(dut.cnt_link_loss.value) == 1
    for _ in range(1000):               # no second event while the link stays down
        await FallingEdge(dut.clk)
    assert int(dut.cnt_link_loss.value) == 1
    await run(dut, pkts[1:], idle_end=50)
    assert int(dut.st_link_up.value) == 1
    # gaps inside a packet that are shorter than the timeout do not trip it
    await run(dut, pkts, p_valid=0.05, seed=4, idle_end=50)
    assert int(dut.cnt_link_loss.value) == 1
