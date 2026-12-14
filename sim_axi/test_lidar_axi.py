"""cocotb tests of lidar_axi_top: the core behind an AXI-Lite register block,
with replay pacing on the input and the 64-bit DMA packer on the output.
The test plays the role of the ARM software and of the two AXI DMAs."""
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

# register map (rtl/lidar_csr.sv)
ID, VERSION, CTRL, CFG, GEOM, N_Q4, BX_Q4, BZ_Q4 = 0x00, 0x04, 0x08, 0x0C, 0x10, 0x14, 0x18, 0x1C
WD_TIMEOUT, IRQ_ENABLE, IRQ_STATUS, STATUS = 0x20, 0x24, 0x28, 0x2C
TBL_ADDR, TBL_DATA0, TBL_DATA1, TBL_DATA2, REPLAY_PERIOD = 0x30, 0x34, 0x38, 0x3C, 0x40
CNT = {n: 0x80 + 4 * i for i, n in enumerate(
    ["pkt_ok", "crc_err", "len_err", "type_err", "points", "link_loss", "lost_cols", "gaps",
     "reorder", "frames", "bad_frames", "lost_frames", "tbl_fault", "pkts_in"])}
IRQ_GAP, IRQ_LINK, IRQ_FAULT, IRQ_CRC, IRQ_LEN, IRQ_ZONE = 1, 2, 4, 8, 16, 32
# zone monitor (rtl/zone_monitor.sv)
ZONE_BASE, ZONE_ALARM, ZONE_FRAMES, ZONE_ALARMED, ZONE_FLUSH, ZONE_COUNT = 0x100, 0x200, 0x204, 0x208, 0x20C, 0x220


def packets(rec, n, skip=0):
    return [p for _, p in lidar.udp_payloads(rec[0], port=7502, limit=n + skip)][skip:]


async def axi_write(dut, addr, data, strb=0xF):
    await FallingEdge(dut.aclk)
    dut.s_axi_awaddr.value = addr
    dut.s_axi_wdata.value = data & 0xFFFFFFFF
    dut.s_axi_wstrb.value = strb
    dut.s_axi_awvalid.value = 1
    dut.s_axi_wvalid.value = 1
    while True:
        await Timer(1, unit="ns")
        done = int(dut.s_axi_awready.value) and int(dut.s_axi_wready.value)
        await FallingEdge(dut.aclk)
        if done:
            break
    dut.s_axi_awvalid.value = 0
    dut.s_axi_wvalid.value = 0
    for _ in range(20):
        await Timer(1, unit="ns")
        if int(dut.s_axi_bvalid.value):
            assert int(dut.s_axi_bresp.value) == 0
            await FallingEdge(dut.aclk)
            return
        await FallingEdge(dut.aclk)
    raise AssertionError("no write response")


async def axi_read(dut, addr):
    await FallingEdge(dut.aclk)
    dut.s_axi_araddr.value = addr
    dut.s_axi_arvalid.value = 1
    while True:
        await Timer(1, unit="ns")
        done = int(dut.s_axi_arready.value)
        await FallingEdge(dut.aclk)
        if done:
            break
    dut.s_axi_arvalid.value = 0
    for _ in range(20):
        await Timer(1, unit="ns")
        if int(dut.s_axi_rvalid.value):
            v = int(dut.s_axi_rdata.value)
            await FallingEdge(dut.aclk)
            return v
        await FallingEdge(dut.aclk)
    raise AssertionError("no read data")


async def reset(dut):
    cocotb.start_soon(Clock(dut.aclk, 5, unit="ns").start())
    dut.aresetn.value = 0
    for s in ("s_axi_awvalid", "s_axi_wvalid", "s_axi_arvalid", "s_axis_tvalid", "s_axis_tlast",
              "m_axis_tready", "s_axi_awaddr", "s_axi_araddr", "s_axi_wdata", "s_axis_tdata",
              "s_axi_awprot", "s_axi_arprot"):
        getattr(dut, s).value = 0
    dut.s_axi_wstrb.value = 0xF
    dut.s_axi_bready.value = 1
    dut.s_axi_rready.value = 1
    dut.s_axis_tkeep.value = 0xF
    for _ in range(5):
        await FallingEdge(dut.aclk)
    dut.aresetn.value = 1
    for _ in range(3):
        await FallingEdge(dut.aclk)


async def load_tables(dut, cfg, inject=None):
    inject = inject or {}
    for i, w in enumerate(cfg.table_words()):
        await axi_write(dut, TBL_ADDR, i | (inject.get(i, 0) << 16))
        await axi_write(dut, TBL_DATA0, w & 0xFFFFFFFF)
        await axi_write(dut, TBL_DATA1, (w >> 32) & 0xFFFFFFFF)
        await axi_write(dut, TBL_DATA2, w >> 64)


async def configure(dut, cfg, inject=None, enable=True):
    """What the ARM application does at start-up."""
    await axi_write(dut, CFG, cfg.profile | (cfg.col_shift << 2) | (cfg.crc_en << 4))
    await axi_write(dut, GEOM, cfg.ppc | (cfg.cpp << 16))
    await axi_write(dut, N_Q4, cfg.n_q4)
    await axi_write(dut, BX_Q4, cfg.bx_q4 & 0xFFFFF)
    await axi_write(dut, BZ_Q4, cfg.bz_q4 & 0xFFFFF)
    await load_tables(dut, cfg, inject)
    if enable:
        await axi_write(dut, CTRL, 1)


async def run(dut, pkts, p_valid=1.0, p_ready=1.0, seed=1, idle_end=60, starts=None):
    """Play packets into s_axis (DMA 1) and collect records from m_axis (DMA 2).
    Returns [(192-bit record, last)]. starts: list that gets the clock of each packet start."""
    rng = random.Random(seed)
    words = []
    for p in pkts:
        nw = len(p) // 4
        ws = struct.unpack("<%dI" % nw, p[: nw * 4])
        words += [(w, i == nw - 1, i == 0) for i, w in enumerate(ws)]
    recs, beats, i, idle, clk = [], [], 0, 0, 0
    while idle < idle_end:
        await FallingEdge(dut.aclk)
        clk += 1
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
            if words[i][2] and starts is not None:
                starts.append(clk)
            i += 1
            active = True
        if ready and int(dut.m_axis_tvalid.value):
            assert int(dut.m_axis_tkeep.value) == 0xFF
            beats.append(int(dut.m_axis_tdata.value))
            last = int(dut.m_axis_tlast.value)
            if len(beats) == 3:
                recs.append((beats[0] | (beats[1] << 64) | (beats[2] << 128), last))
                beats = []
            else:
                assert not last, "TLAST in the middle of a record"
            active = True
        idle = 0 if (active or i < len(words)) else idle + 1
    dut.s_axis_tvalid.value = 0
    assert not beats, "an incomplete record at the end"
    return recs


def expect(model, pkts):
    out = []
    for p in pkts:
        out += [(d, last) for d, last, _ in model.packet(p)]
    return out


def compare(dut, got, exp):
    assert len(got) == len(exp), f"record count: RTL {len(got)}, model {len(exp)}"
    for k, (g, e) in enumerate(zip(got, exp)):
        assert g == e, f"record {k}: RTL {g[0]:048x} last={g[1]}, model {e[0]:048x} last={e[1]}"
    dut._log.info("%d records match the reference model", len(got))


async def compare_counters(dut, model, **extra):
    for n in ["lost_cols", "gaps", "reorder", "frames", "bad_frames", "lost_frames", "tbl_fault", "points"]:
        v = await axi_read(dut, CNT[n])
        assert v == getattr(model.state, n), f"{n}: register {v}, model {getattr(model.state, n)}"
    for n, want in extra.items():
        v = await axi_read(dut, CNT[n])
        assert v == want, f"{n}: register {v}, expected {want}"


@cocotb.test()
async def registers(dut):
    """ID, version, reset values, read-back of every writable register."""
    await reset(dut)
    assert await axi_read(dut, ID) == 0x4C494441
    assert await axi_read(dut, VERSION) == 0x00020000
    assert await axi_read(dut, CTRL) == 0
    assert await axi_read(dut, GEOM) == 128 | (16 << 16)
    assert await axi_read(dut, CFG) == 1 << 2
    for addr, val, mask in [(CFG, 0x1E, 0x1F), (GEOM, 37 | (9 << 16), 0x3F01FF), (N_Q4, 0xBEEF, 0xFFFF),
                            (BX_Q4, 0xABCDE, 0xFFFFF), (BZ_Q4, 0x12345, 0xFFFFF),
                            (WD_TIMEOUT, 0xDEADBEEF, 0xFFFFFFFF), (IRQ_ENABLE, 0x35, 0x3F),
                            (TBL_ADDR, 0x50077, 0x700FF), (TBL_DATA0, 0xA5A5A5A5, 0xFFFFFFFF),
                            (TBL_DATA1, 0x5A5A5A5A, 0xFFFFFFFF), (REPLAY_PERIOD, 123456, 0xFFFFFFFF)]:
        await axi_write(dut, addr, val)
        got = await axi_read(dut, addr)
        assert got == val & mask, f"register {addr:#x}: wrote {val:#x}, read {got:#x}"
    assert await axi_read(dut, 0x3F0) == 0, "an unused address reads 0"
    # a partial write (not all byte strobes) changes nothing
    await axi_write(dut, N_Q4, 0x1111, strb=0x3)
    assert await axi_read(dut, N_Q4) == 0xBEEF


@cocotb.test()
async def real_data_through_axi(dut):
    """The full board data path: registers, table load, real packets in, records out."""
    cfg = lidar.Config(URBAN[1])
    await reset(dut)
    await configure(dut, cfg)
    pkts = packets(URBAN, 3, skip=800)
    model = lidar.Model(cfg)
    got = await run(dut, pkts, p_valid=0.9, p_ready=0.7, seed=2)
    compare(dut, got, expect(model, pkts))
    await compare_counters(dut, model, pkt_ok=3, pkts_in=3, crc_err=0, len_err=0)
    assert await axi_read(dut, 0xC4) == 122247000750 & 0xFFFFFFFF, "sensor serial number, low word"
    assert await axi_read(dut, IRQ_STATUS) == 0 and int(dut.irq.value) == 0


@cocotb.test()
async def disabled_then_enabled(dut):
    """With CTRL.enable = 0 the input stream waits. Nothing is lost."""
    cfg = lidar.Config(CRC[1], crc_en=True)
    await reset(dut)
    await configure(dut, cfg, enable=False)
    dut.s_axis_tvalid.value = 1
    dut.s_axis_tdata.value = 1
    for _ in range(50):
        await FallingEdge(dut.aclk)
        await Timer(1, unit="ns")
        assert int(dut.s_axis_tready.value) == 0, "input accepted while disabled"
    dut.s_axis_tvalid.value = 0
    await axi_write(dut, CTRL, 1)
    pkts = packets(CRC, 2)
    model = lidar.Model(cfg)
    compare(dut, await run(dut, pkts), expect(model, pkts))
    await compare_counters(dut, model, pkt_ok=2, pkts_in=2)


@cocotb.test()
async def replay_pacing(dut):
    """REPLAY_PERIOD spaces the packet starts. A packet is never stalled in the middle."""
    cfg = lidar.Config(CRC[1], crc_en=True)
    await reset(dut)
    await configure(dut, cfg)
    # A packet is 2112 words. In this format one word is one record, and the
    # 64-bit output takes 3 beats for each record, so a packet needs about 6150 clocks.
    period = 9000
    await axi_write(dut, REPLAY_PERIOD, period)
    pkts = packets(CRC, 5)
    model = lidar.Model(cfg)
    starts = []
    got = await run(dut, pkts, starts=starts)
    compare(dut, got, expect(model, pkts))
    gaps = [b - a for a, b in zip(starts, starts[1:])]
    assert gaps == [period] * 4, f"packet start spacing {gaps}, expected {period}"
    # a period shorter than the packet does not slow the stream and does not cut a packet
    await axi_write(dut, REPLAY_PERIOD, 100)
    starts = []
    got = await run(dut, pkts[:4], starts=starts)
    compare(dut, got, expect(model, pkts[:4]))
    gaps = [b - a for a, b in zip(starts, starts[1:])]
    assert all(6100 < g < 6200 for g in gaps), f"back-to-back spacing {gaps}"


@cocotb.test()
async def interrupts(dut):
    """Each interrupt source sets its status bit. Enable masks. Write-1 clears."""
    cfg = lidar.Config(CRC[1], crc_en=True)
    await reset(dut)
    faults = {b: 1 << (b % 3) for b in range(0, 128, 4)}      # every fourth beam
    await configure(dut, cfg, inject=faults)
    model = lidar.Model(cfg)
    for b in faults:
        model.set_fault(b)
    p = packets(CRC, 12)

    async def status():
        return await axi_read(dut, IRQ_STATUS)

    # table fault, with the interrupt masked
    compare(dut, await run(dut, p[0:1]), expect(model, p[0:1]))
    assert model.state.tbl_fault > 0, "the test packet has no point on a damaged beam"
    st = await status()
    assert st == IRQ_FAULT and int(dut.irq.value) == 0, f"masked: status {st:#x} irq {int(dut.irq.value)}"
    await axi_write(dut, IRQ_ENABLE, 0x1F)
    await FallingEdge(dut.aclk)
    assert int(dut.irq.value) == 1
    assert await axi_read(dut, STATUS) & 2, "sticky fault flag"
    # repair the table, clear the interrupt
    await load_tables(dut, cfg)
    for b in faults:
        model.set_fault(b, False)
    await axi_write(dut, IRQ_STATUS, IRQ_FAULT)
    await FallingEdge(dut.aclk)
    assert await status() == 0 and int(dut.irq.value) == 0

    # CRC error
    bad = bytearray(p[1]); bad[4000] ^= 1
    seq = [bytes(bad)]
    compare(dut, await run(dut, seq), expect(model, seq))
    assert await status() == IRQ_CRC
    # length error (the cut packet also loses its last columns: no gap yet)
    seq = [p[2][:4000]]
    compare(dut, await run(dut, seq), expect(model, seq))
    assert await status() == IRQ_CRC | IRQ_LEN
    # clearing one bit keeps the other
    await axi_write(dut, IRQ_STATUS, IRQ_CRC)
    assert await status() == IRQ_LEN
    await axi_write(dut, IRQ_STATUS, 0x1F)
    # lost packet: p[3] is good, p[4] is dropped, p[5] shows the gap
    seq = [p[5]]
    compare(dut, await run(dut, seq), expect(model, seq))
    assert await status() & IRQ_GAP
    await axi_write(dut, IRQ_STATUS, 0x1F)
    # link loss
    await axi_write(dut, WD_TIMEOUT, 200)
    seq = [p[6]]
    compare(dut, await run(dut, seq, idle_end=20), expect(model, seq))
    assert await axi_read(dut, STATUS) & 1, "link up"
    for _ in range(260):
        await FallingEdge(dut.aclk)
    assert await status() & IRQ_LINK and int(dut.irq.value) == 1
    assert await axi_read(dut, STATUS) & 1 == 0, "link down"
    await compare_counters(dut, model, link_loss=1)
    await axi_write(dut, IRQ_STATUS, 0x1F)
    await FallingEdge(dut.aclk)
    assert int(dut.irq.value) == 0


@cocotb.test()
async def soft_reset(dut):
    """CTRL bit 1 restarts the core: counters go to 0, configuration and tables stay."""
    cfg = lidar.Config(CRC[1], crc_en=True)
    await reset(dut)
    await configure(dut, cfg)
    pkts = packets(CRC, 4)
    model = lidar.Model(cfg)
    compare(dut, await run(dut, pkts[:2]), expect(model, pkts[:2]))
    assert await axi_read(dut, CNT["pkt_ok"]) == 2
    # reset in the middle of a packet
    half = [(w,) for w in struct.unpack("<600I", pkts[2][:2400])]
    for (w,) in half:
        await FallingEdge(dut.aclk)
        dut.s_axis_tvalid.value = 1
        dut.s_axis_tdata.value = w
        dut.s_axis_tlast.value = 0
        dut.m_axis_tready.value = 1
    await FallingEdge(dut.aclk)
    dut.s_axis_tvalid.value = 0
    await axi_write(dut, CTRL, 3)       # enable + soft reset
    for _ in range(4):
        await FallingEdge(dut.aclk)
    assert await axi_read(dut, CTRL) == 1, "the soft reset bit clears itself"
    for n in ("pkt_ok", "points", "pkts_in", "frames"):
        assert await axi_read(dut, CNT[n]) == 0, f"{n} not cleared"
    assert await axi_read(dut, GEOM) == cfg.ppc | (cfg.cpp << 16), "configuration kept"
    model.reset()
    compare(dut, await run(dut, pkts[2:]), expect(model, pkts[2:]))
    await compare_counters(dut, model, pkt_ok=2, pkts_in=2)


# ---------------------------------------------------------------- zone monitor
def s32(v):
    return v - (1 << 32) if v & (1 << 31) else v


def zone_reports(recs, zones):
    """Reference for zone_monitor: one report per finished frame (frame end = new frame id).
    zones: list of (lo(x,y,z), hi(x,y,z), thresh, enable). Returns [(fid, counts, alarm_bits)] and the open counts."""
    reps, cur, cnt = [], None, [0] * len(zones)
    for d, _ in recs:
        w5 = (d >> 160) & 0xFFFFFFFF
        fid = w5 >> 24
        if cur is not None and fid != cur:
            reps.append((cur, cnt, alarms(cnt, zones)))
            cnt = [0] * len(zones)
        cur = fid
        if (w5 >> 20) & 1:
            v = [s32((d >> (32 * a)) & 0xFFFFFFFF) for a in range(3)]
            for z, (lo, hi, _, en) in enumerate(zones):
                if en and all(lo[a] <= v[a] <= hi[a] for a in range(3)):
                    cnt[z] += 1
    return reps, cur, cnt


def alarms(cnt, zones):
    return sum(1 << z for z, (c, (_, _, th, en)) in enumerate(zip(cnt, zones)) if en and th and c >= th)


async def set_zone(dut, z, lo, hi, thresh, en):
    b = ZONE_BASE + 0x20 * z
    for k, v in enumerate([lo[0], hi[0], lo[1], hi[1], lo[2], hi[2]]):
        await axi_write(dut, b + 4 * k, v & 0xFFFFFFFF)
    await axi_write(dut, b + 0x18, thresh)
    await axi_write(dut, b + 0x1C, int(en))


async def check_report(dut, fid, cnt, zones, frames):
    a = await axi_read(dut, ZONE_ALARM)
    want = alarms(cnt, zones)
    for z in range(len(zones)):
        got = await axi_read(dut, ZONE_COUNT + 4 * z)
        assert got == cnt[z], f"zone {z}: count register {got}, model {cnt[z]}"
    assert a == want | ((fid & 0xFF) << 16), f"ZONE_ALARM {a:#x}, model {want | ((fid & 0xFF) << 16):#x}"
    assert await axi_read(dut, ZONE_FRAMES) == frames
    dut._log.info("frame %d: counts %s alarms %#04x", fid, cnt, want)
    return want


@cocotb.test()
async def zone_registers(dut):
    """Every zone register reads back; results are 0 after reset; unused zone offsets read 0."""
    await reset(dut)
    rng = random.Random(5)
    vals = {}
    for z in range(8):
        for k in range(6):
            v = rng.getrandbits(32)
            vals[ZONE_BASE + 0x20 * z + 4 * k] = v
            await axi_write(dut, ZONE_BASE + 0x20 * z + 4 * k, v)
        vals[ZONE_BASE + 0x20 * z + 0x18] = rng.getrandbits(24)
        await axi_write(dut, ZONE_BASE + 0x20 * z + 0x18, vals[ZONE_BASE + 0x20 * z + 0x18] | 0xAB000000)
        vals[ZONE_BASE + 0x20 * z + 0x1C] = z & 1
        await axi_write(dut, ZONE_BASE + 0x20 * z + 0x1C, (z & 1) | 0xFFFFFFFE)
    for a, v in vals.items():
        got = await axi_read(dut, a)
        assert got == v, f"zone register {a:#x}: wrote {v:#x}, read {got:#x}"
    for a in [ZONE_ALARM, ZONE_FRAMES, ZONE_ALARMED] + [ZONE_COUNT + 4 * z for z in range(8)]:
        assert await axi_read(dut, a) == 0, f"{a:#x} is not 0 after reset"
    # a flush before any record reports nothing
    await axi_write(dut, ZONE_FLUSH, 1)
    assert await axi_read(dut, ZONE_FRAMES) == 0
    # a soft reset keeps the zone configuration (it lives on the bus reset)
    await axi_write(dut, CTRL, 2)
    assert await axi_read(dut, ZONE_BASE) == vals[ZONE_BASE]


@cocotb.test()
async def zone_alarm_real_data(dut):
    """Real packets across a frame boundary: counts, alarms, frame id, IRQ bit 5, flush, inclusive edges."""
    cfg = lidar.Config(URBAN[1])
    allp = packets(URBAN, 140)
    fids = [struct.unpack_from("<H", p, 2)[0] for p in allp]
    k = next(i for i in range(1, len(fids)) if fids[i] != fids[i - 1])   # first packet of the next frame
    pa, pb = allp[k - 4:k], allp[k:k + 3]
    model = lidar.Model(cfg)
    ea = expect(model, pa)
    eb1 = expect(model, pb[:1])
    ebr = expect(model, pb[1:])
    # one real point, to test the inclusive box edges
    edge = next(d for d, _ in ea if (d >> 180) & 1)
    ev = [s32((edge >> (32 * a)) & 0xFFFFFFFF) for a in range(3)]
    M = 16 * 1000                                   # 1 m in record units
    zones = [
        (tuple(v - 10 * M for v in ev), tuple(v + 10 * M for v in ev), 50, True),   # around real points: alarm
        ((200 * M, 200 * M, 200 * M), (201 * M, 201 * M, 201 * M), 1, True),   # empty: no alarm
        ((-(1 << 31), -(1 << 31), -(1 << 31)), ((1 << 31) - 1,) * 3, 1, False),  # everything, disabled
        ((-(1 << 31), -(1 << 31), -(1 << 31)), ((1 << 31) - 1,) * 3, 0xFFFFFF, True),  # count below threshold
        ((-(1 << 31), -(1 << 31), -(1 << 31)), ((1 << 31) - 1,) * 3, 0, True),   # threshold 0 = never alarm
        (tuple(ev), tuple(ev), 1, True),                                   # min = max = one point
        ((-30 * M, -30 * M, -1 * M), (0, 30 * M, 0), 1, True),             # behind, low
        ((-5 * M, 0, -10 * M), (5 * M, 40 * M, 10 * M), 10, True),         # left side
    ]
    await reset(dut)
    await configure(dut, cfg)
    for z, (lo, hi, th, en) in enumerate(zones):
        await set_zone(dut, z, lo, hi, th, en)
    await axi_write(dut, IRQ_ENABLE, IRQ_ZONE)

    reps, _, _ = zone_reports(ea + eb1, zones)
    got = await run(dut, pa + pb[:1], p_valid=0.95, p_ready=0.8, seed=7)
    compare(dut, got, ea + eb1)
    assert len(reps) == 1
    fid, cnt, want = reps[0]
    assert cnt[5] >= 1, "the edge zone must hold the point on its border"
    a = await check_report(dut, fid, cnt, zones, frames=1)
    assert a & 1 and not a & 0b11110, "zone 0 alarms, zones 1-4 do not"
    assert await axi_read(dut, IRQ_STATUS) & IRQ_ZONE and int(dut.irq.value) == 1
    assert await axi_read(dut, ZONE_ALARMED) == 1
    await axi_write(dut, IRQ_STATUS, IRQ_ZONE)

    # the rest of frame B, then FLUSH ends it
    got = await run(dut, pb[1:], seed=8)
    compare(dut, got, ebr)
    _, fid_b, cnt_b = zone_reports(ea + eb1 + ebr, zones)
    await axi_write(dut, ZONE_FLUSH, 1)
    for _ in range(4):
        await FallingEdge(dut.aclk)
    a = await check_report(dut, fid_b, cnt_b, zones, frames=2)
    assert (await axi_read(dut, ZONE_ALARMED)) == 1 + (a != 0)


# ---------------------------------------------------------------- low power
LOW_POWER = int(os.environ.get("LOW_POWER", "0"))
CG = bool(LOW_POWER & 4)          # the core clock gate is built in


async def core_edges(dut, clocks):
    """Count rising edges of the core clock during a number of aclk clocks."""
    n = 0
    prev = int(dut.core_clk.value)
    for _ in range(clocks):
        for _ in range(2):
            await Timer(2500, unit="ps")
            v = int(dut.core_clk.value)
            n += (v == 1 and prev == 0)
            prev = v
    return n


@cocotb.test()
async def clock_gate(dut):
    """CTRL.clk_off stops the core clock when the core is stopped and empty (LOW_POWER bit 2).
    Without the clock gate the bit is stored but changes nothing. In both cases the data is exact."""
    STATUS_GATED = 4
    cfg = lidar.Config(CRC[1], crc_en=True)
    await reset(dut)
    await configure(dut, cfg)
    await axi_write(dut, WD_TIMEOUT, 200)
    pkts = packets(CRC, 6)
    model = lidar.Model(cfg)
    compare(dut, await run(dut, pkts[:2], p_ready=0.6), expect(model, pkts[:2]))

    # 1. stop + clock off: after the core is empty, the clock stops
    await axi_write(dut, CTRL, 4)
    assert await axi_read(dut, CTRL) == 4, "clk_off reads back"
    for _ in range(40):
        await FallingEdge(dut.aclk)
    gated = bool(await axi_read(dut, STATUS) & STATUS_GATED)
    assert gated == CG, f"STATUS gated bit {gated}, clock gate built in: {CG}"
    edges = await core_edges(dut, 100)
    assert (edges == 0) if CG else (edges == 100), f"{edges} core clock edges in 100 clocks"
    # the counters can be read while the core sleeps
    await compare_counters(dut, model, pkt_ok=2, pkts_in=2)
    # the link watchdog (in the core) does not count while the clock is off
    for _ in range(400):
        await FallingEdge(dut.aclk)
    assert await axi_read(dut, CNT["link_loss"]) == (0 if CG else 1)

    # 2. soft reset while asleep: the clock comes back for the reset, then stops again
    await axi_write(dut, CTRL, 4 | 2)
    for _ in range(40):
        await FallingEdge(dut.aclk)
    for n in ("pkt_ok", "points", "pkts_in", "link_loss"):
        assert await axi_read(dut, CNT[n]) == 0, f"{n} not cleared by the soft reset while asleep"
    assert bool(await axi_read(dut, STATUS) & STATUS_GATED) == CG, "asleep again after the reset"
    model.reset()

    # 3. wake up, write the table again (the table RAM is in the core), run
    await axi_write(dut, CTRL, 0)
    assert await axi_read(dut, STATUS) & STATUS_GATED == 0, "clock on after clk_off = 0"
    await load_tables(dut, cfg)
    await axi_write(dut, WD_TIMEOUT, 0)
    await axi_write(dut, CTRL, 1)
    compare(dut, await run(dut, pkts[2:3], p_valid=0.8), expect(model, pkts[2:3]))

    # 4. stop in the middle of a packet with clk_off = 1: the core is not empty, the clock stays on
    words = struct.unpack("<%dI" % (len(pkts[3]) // 4), pkts[3])
    dut.m_axis_tready.value = 1
    i = 0
    while i < 700:                      # the parser may hold the input for a clock: wait for ready
        await FallingEdge(dut.aclk)
        dut.s_axis_tvalid.value = 1
        dut.s_axis_tdata.value = words[i]
        dut.s_axis_tlast.value = 0
        await Timer(1, unit="ns")
        i += int(dut.s_axis_tready.value)
    await FallingEdge(dut.aclk)
    dut.s_axis_tvalid.value = 0
    got = []
    await axi_write(dut, CTRL, 4)
    for _ in range(60):
        await FallingEdge(dut.aclk)
    assert await axi_read(dut, STATUS) & STATUS_GATED == 0, "clock stopped with half a packet inside"
    # go on: the rest of the packet and two more, all exact
    await axi_write(dut, CTRL, 1)
    rest = struct.pack("<%dI" % (len(words) - 700), *words[700:])
    # the records of the first 700 words already left the core; run() collects the rest
    exp = expect(model, pkts[3:6])
    got = await run(dut, [rest] + pkts[4:6])
    assert len(got) <= len(exp) and got == exp[len(exp) - len(got):], "records after the restart"
    await compare_counters(dut, model, pkt_ok=4, pkts_in=4)
