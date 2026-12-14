// lidar_app - ARM application for the lidar FPGA block.
// It configures the block, plays the packets of a pack file through the DMA,
// and checks every point record and every counter against the C model.
//
// Build: "make" (board) or "make mock" (PC test, no hardware).
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "lidar_regs.hpp"
#include "pkt_class.hpp"
#include "zone.hpp"

#ifdef LIDAR_MOCK
#include "mock_hw.hpp"
#else
#include "devmem_hw.hpp"
#endif

struct Options {
    std::string pack, out, zones;
    uint64_t buf_phys = 0, buf_size = 0x200000;     // buf_phys 0: buffer from "heap"
    std::string heap = "huge";
    uint64_t csr_base = 0xA0000000, dma_base = 0xA0010000;
    long packets = -1;           // -1: all packets of the pack
    uint32_t period = 0, wd_timeout = 0;
    long inject_beam = -1, drop = 0, model_fault = -1;
    bool dump_regs = false, no_afi_fix = false;
    int timeout_ms = 2000;
    int sleep_s = 0;             // after the run: core clock off for this many seconds (power measurement)
    bool precompute = false;     // run the C model for all packets before the timed loop
};

static void usage() {
    std::puts(
        "usage: lidar_app --pack FILE [options]\n"
        "  --pack FILE         pack file from tools/make_board_pack.py (required)\n"
        "  --heap NAME         huge (default): one 2 MiB hugepage below 4 GiB; other: /dev/dma_heap/NAME\n"
        "  --buf-phys ADDR     use a fixed physical address through /dev/mem instead of the heap\n"
        "  --buf-size BYTES    DMA buffer size               (default 0x200000)\n"
        "  --csr-base ADDR     lidar register block          (default 0xA0000000)\n"
        "  --dma-base ADDR     AXI DMA registers             (default 0xA0010000)\n"
        "  --packets N         use only the first N packets\n"
        "  --period CLOCKS     REPLAY_PERIOD: clocks between packet starts (0 = no pacing)\n"
        "  --wd-timeout CLKS   link watchdog timeout (0 = off)\n"
        "  --out FILE          write valid points: float32 x,y,z in metres + reflectivity\n"
        "  --zones FILE        3D zone monitor (bitstream VERSION 2): zones in metres, see sw/zone.hpp\n"
        "  --inject-fault BEAM store wrong parity for this beam (fault detection demo)\n"
        "  --drop N            do not send every Nth packet (lost-packet demo)\n"
        "  --model-fault BEAM  debug: tell only the model about a fault (the run must FAIL)\n"
        "  --timeout MS        DMA wait timeout per packet (default 2000)\n"
        "  --no-afi-fix        do not set the PS-PL port to 32 bit (AFI_FS 0xFD615000)\n"
        "  --dump-regs         print all registers at start and end\n"
        "  --sleep SECONDS     after the run: stop the core and its clock (CTRL.clk_off, LOW_POWER bit 2)\n"
        "  --precompute        run the C model for all packets BEFORE the timed loop: the loop then does only\n"
        "                      DMA + a byte compare (every record is still checked; the model's CPU time is\n"
        "                      not in the throughput, as in a product that has no model)\n"
        "                      for this time, to measure the board power; then start the clock again");
}

static bool parse(int argc, char** argv, Options& o) {
    for (int i = 1; i < argc; i++) {
        std::string a = argv[i];
        auto val = [&]() -> const char* {
            if (i + 1 >= argc) { std::fprintf(stderr, "option %s needs a value\n", a.c_str()); std::exit(2); }
            return argv[++i];
        };
        if (a == "--pack") o.pack = val();
        else if (a == "--out") o.out = val();
        else if (a == "--buf-phys") o.buf_phys = std::strtoull(val(), nullptr, 0);
        else if (a == "--heap") o.heap = val();
        else if (a == "--buf-size") o.buf_size = std::strtoull(val(), nullptr, 0);
        else if (a == "--csr-base") o.csr_base = std::strtoull(val(), nullptr, 0);
        else if (a == "--dma-base") o.dma_base = std::strtoull(val(), nullptr, 0);
        else if (a == "--zones") o.zones = val();
        else if (a == "--packets") o.packets = std::strtol(val(), nullptr, 0);
        else if (a == "--period") o.period = (uint32_t)std::strtoul(val(), nullptr, 0);
        else if (a == "--wd-timeout") o.wd_timeout = (uint32_t)std::strtoul(val(), nullptr, 0);
        else if (a == "--inject-fault") o.inject_beam = std::strtol(val(), nullptr, 0);
        else if (a == "--model-fault") o.model_fault = std::strtol(val(), nullptr, 0);
        else if (a == "--drop") o.drop = std::strtol(val(), nullptr, 0);
        else if (a == "--timeout") o.timeout_ms = (int)std::strtol(val(), nullptr, 0);
        else if (a == "--no-afi-fix") o.no_afi_fix = true;
        else if (a == "--dump-regs") o.dump_regs = true;
        else if (a == "--sleep") o.sleep_s = (int)std::strtol(val(), nullptr, 0);
        else if (a == "--precompute") o.precompute = true;
        else return false;
    }
    return !o.pack.empty();
}

static void dump_regs(Hw& hw, const char* title) {
    std::printf("--- registers (%s) ---\n", title);
    for (uint32_t off = 0; off <= 0x40; off += 4) {
        if (off == reg::TBL_DATA2) continue;            // write-only
        std::printf("  [0x%03x] 0x%08x\n", off, hw.rd(off));
    }
    for (int i = 0; i < C_COUNT; i++)
        std::printf("  [0x%03x] %-11s %u\n", counter_addr(i), counter_name(i), hw.rd(counter_addr(i)));
    for (uint32_t off = reg::HDR_INIT_ID; off <= reg::COL_TS_HI; off += 4)
        std::printf("  [0x%03x] 0x%08x\n", off, hw.rd(off));
}

// Same register sequence as sim_axi/test_lidar_axi.py: configure() and load_tables().
static bool configure(Hw& hw, const lm_cfg_t& c, const Options& o) {
    hw.wr(reg::CTRL, reg::CTRL_SOFT_RESET);                           // enable off, counters to 0
    hw.wr(reg::CFG, (uint32_t)(c.profile | (c.col_shift << 2) | (c.crc_en << 4)));
    hw.wr(reg::GEOM, (uint32_t)(c.ppc | (c.cpp << 16)));
    hw.wr(reg::N_Q4, (uint32_t)c.n_q4);
    hw.wr(reg::BX_Q4, (uint32_t)c.bx_q4 & 0xFFFFF);
    hw.wr(reg::BZ_Q4, (uint32_t)c.bz_q4 & 0xFFFFF);
    for (int i = 0; i < c.ppc; i++) {
        uint32_t inj = (i == o.inject_beam) ? 1u : 0u;                // wrong parity for this beam
        TblWords w = table_word(c.A[i], c.B[i], c.S[i]);
        hw.wr(reg::TBL_ADDR, (uint32_t)i | (inj << 16));
        hw.wr(reg::TBL_DATA0, w.d0);
        hw.wr(reg::TBL_DATA1, w.d1);
        hw.wr(reg::TBL_DATA2, w.d2);                                  // this write stores the entry
    }
    if (o.wd_timeout) hw.wr(reg::WD_TIMEOUT, o.wd_timeout);
    hw.wr(reg::REPLAY_PERIOD, o.period);   // always: 0 must also clear a pacing value left by an earlier run
    // read back the registers that hold the configuration
    struct { uint32_t off, want; const char* n; } chk[] = {
        {reg::CFG, (uint32_t)(c.profile | (c.col_shift << 2) | (c.crc_en << 4)), "CFG"},
        {reg::GEOM, (uint32_t)(c.ppc | (c.cpp << 16)), "GEOM"},
        {reg::N_Q4, (uint32_t)c.n_q4 & 0xFFFF, "N_Q4"},
        {reg::BX_Q4, (uint32_t)c.bx_q4 & 0xFFFFF, "BX_Q4"},
        {reg::BZ_Q4, (uint32_t)c.bz_q4 & 0xFFFFF, "BZ_Q4"},
    };
    bool ok = true;
    for (auto& k : chk) {
        uint32_t got = hw.rd(k.off);
        if (got != k.want) {
            std::fprintf(stderr, "ERROR: %s read back 0x%x, wrote 0x%x\n", k.n, got, k.want);
            ok = false;
        }
    }
    hw.wr(reg::CTRL, reg::CTRL_ENABLE);
    return ok;
}

int main(int argc, char** argv) {
    Options o;
    if (!parse(argc, argv, o)) { usage(); return 2; }
    try {
        Pack pk = load_pack(o.pack);
        lm_cfg_t& cfg = pk.cfg;
        if (o.inject_beam >= cfg.ppc) { std::fprintf(stderr, "ERROR: beam %ld is not below ppc %d\n", o.inject_beam, cfg.ppc); return 2; }
        if (o.inject_beam >= 0) cfg.fault[o.inject_beam] = 1;           // tell the model
        if (o.model_fault >= 0 && o.model_fault < 256) cfg.fault[o.model_fault] = 1;

#ifdef LIDAR_MOCK
        std::unique_ptr<Hw> hwp(new MockHw(cfg));
        std::puts("*** MOCK backend: software only, this does not test the FPGA ***");
#else
        std::unique_ptr<Hw> hwp(new DevMemHw(o.csr_base, o.dma_base, o.buf_phys, o.buf_size, !o.no_afi_fix, o.heap));
#endif
        Hw& hw = *hwp;

        uint32_t id = hw.rd(reg::ID), ver = hw.rd(reg::VERSION);
        if (id != reg::ID_VALUE || (ver != reg::VERSION_VALUE && ver != 0x00020000u)) {
            std::fprintf(stderr, "ERROR: wrong block. ID=0x%08x (want 0x%08x), VERSION=0x%08x (want 0x%08x).\n"
                         "%sCheck --csr-base, the bitstream and the clock/reset of the block.\n",
                         id, reg::ID_VALUE, ver, reg::VERSION_VALUE,
                         id == 0 ? "ID reads 0: the PS-PL port may still be 128 bit (AFI_FS 0xFD615000 bits 9:8); do not use --no-afi-fix.\n" : "");
            return 1;
        }
        std::printf("lidar block: ID=0x%08x VERSION=0x%08x\n", id, ver);

        hw.dma_reset();
        if (!configure(hw, cfg, o)) return 1;
        std::vector<Zone> zones;
        if (!o.zones.empty()) {
            if (ver < 0x00020000u) { std::fprintf(stderr, "ERROR: this bitstream has no zone monitor (VERSION 0x%08x)\n", ver); return 1; }
            zones = load_zones(o.zones);
            write_zones(hw, zones);
            std::printf("zone monitor: %zu zones loaded\n", zones.size());
        }
        ZoneModel zm(zones);
        uint32_t zseen = 0;
        long zone_bad = 0, zone_alarm_frames = 0;
        auto zone_poll = [&]() {
            uint32_t f = hw.rd(zreg::FRAMES);
            if (f == zseen) return;
            ZoneReport h = read_report(hw, zones.size());
            if (f != zseen + 1 || zm.reports.size() < f) {
                zone_bad++;
                std::printf("zone: FPGA finished %u frames, model %zu\n", f, zm.reports.size());
            } else if (!same_report(h, zm.reports[f - 1], zones.size())) {
                zone_bad++;
                print_report("zone MISMATCH FPGA ", h, zones);
                print_report("zone MISMATCH model", zm.reports[f - 1], zones);
            }
            if (h.alarm) zone_alarm_frames++;
            print_report("zone FPGA", h, zones);
            zseen = f;
        };
        if (o.dump_regs) dump_regs(hw, "after configuration");

        size_t nrec_max = 2 * (size_t)cfg.ppc * cfg.cpp + 1;
        uint32_t rx_max = (uint32_t)((nrec_max + 1) * 24);
        if (rx_max > hw.rx_capacity()) { std::fprintf(stderr, "ERROR: RX buffer is smaller than one packet (%u bytes)\n", rx_max); return 1; }
        std::vector<lm_beat_t> beats(nrec_max);
        std::vector<uint8_t> rx(rx_max);
        lm_state_t st;
        std::memset(&st, 0, sizeof st);

        size_t total = pk.packets.size();
        if (o.packets >= 0 && (size_t)o.packets < total) total = (size_t)o.packets;

        FILE* fout = nullptr;
        if (!o.out.empty() && !(fout = std::fopen(o.out.c_str(), "wb"))) { std::fprintf(stderr, "ERROR: cannot write %s\n", o.out.c_str()); return 1; }

        long sent = 0, dropped = 0, dma_fail = 0, rec_total = 0, rec_bad = 0, count_bad = 0, shown = 0;
        uint32_t exp_cls[4] = {0, 0, 0, 0};
        double hw_s = 0;

        // --precompute: the expected records of every packet, made before the clock starts
        std::vector<std::vector<lm_beat_t>> pre;
        std::vector<int> pren;
        if (o.precompute) {
            if (!zones.empty()) { std::fprintf(stderr, "ERROR: --precompute does not work with --zones\n"); return 1; }
            pre.resize(total); pren.assign(total, 0);
            for (size_t i = 0; i < total; i++) {
                if (o.drop > 0 && (long)(i + 1) % o.drop == 0) continue;
                const std::vector<uint8_t>& pl = pk.packets[i];
                size_t len = pl.size() & ~(size_t)3;
                exp_cls[classify_packet(cfg, pl.data(), len)]++;
                int n = lm_packet(&cfg, &st, pl.data(), len, beats.data());
                pren[i] = n;
                if (n > 0) pre[i].assign(beats.begin(), beats.begin() + n);
            }
            std::printf("precompute: C model done for %zu packets before the timed run\n", total);
        }
        auto t_all = std::chrono::steady_clock::now();

        for (size_t i = 0; i < total; i++) {
            if (o.drop > 0 && (long)(i + 1) % o.drop == 0) { dropped++; continue; }
            const std::vector<uint8_t>& pl = pk.packets[i];
            size_t len = pl.size() & ~(size_t)3;                       // the stream is 32 bit
            int n;
            const lm_beat_t* bp;
            if (o.precompute) { n = pren[i]; bp = pre[i].data(); }
            else {
                exp_cls[classify_packet(cfg, pl.data(), len)]++;
                n = lm_packet(&cfg, &st, pl.data(), len, beats.data());   // expected result
                bp = beats.data();
            }
            bool want_rx = n > 0;                                      // a non-lidar packet gives no output

            auto t0 = std::chrono::steady_clock::now();
            if (want_rx) hw.s2mm_arm(rx_max);
            hw.mm2s_send(pl.data(), len);
            std::string err;
            bool ok = hw.wait(want_rx, o.timeout_ms, err);
            uint32_t got_bytes = ok && want_rx ? hw.rx_bytes() : 0;
            if (ok && want_rx && got_bytes) hw.rx_read(rx.data(), got_bytes < rx_max ? got_bytes : rx_max);
            hw_s += std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
            sent++;

            if (!ok) {
                std::printf("packet %zu: DMA failure: %s\n", i, err.c_str());
                if (++dma_fail >= 3) { std::puts("too many DMA failures, stop"); break; }
                hw.dma_reset();                                        // restart the DMA, config stays
                continue;
            }
            if (want_rx && got_bytes >= rx_max)
                std::printf("packet %zu: RX buffer full, packet longer than expected\n", i);
            long nrec = got_bytes / 24;
            if (nrec != n) {
                count_bad++;
                std::printf("packet %zu: record count: FPGA %ld, model %d (%u bytes)\n", i, nrec, n, got_bytes);
            }
            for (long r = 0; r < (nrec < n ? nrec : n); r++) {
                uint32_t w[6];
                std::memcpy(w, &rx[(size_t)r * 24], 24);
                rec_total++;
                if (std::memcmp(w, bp[r].w, 24) != 0) {
                    rec_bad++;
                    if (shown++ < 5) {
                        std::printf("MISMATCH packet %zu record %ld\n", i, r);
                        for (int k = 0; k < 6; k++)
                            std::printf("  word %d: FPGA 0x%08x  model 0x%08x%s\n", k, w[k], bp[r].w[k], w[k] != bp[r].w[k] ? "  <--" : "");
                    }
                }
                if (fout && (w[5] >> 20 & 1)) {                        // point valid
                    float f[4] = {(float)((int32_t)w[0]) / 16000.0f, (float)((int32_t)w[1]) / 16000.0f,
                                  (float)((int32_t)w[2]) / 16000.0f, (float)(w[3] >> 24)};
                    std::fwrite(f, sizeof f, 1, fout);
                }
            }
            if (!zones.empty()) {                                      // reference from the model's records
                for (int r = 0; r < n; r++) zm.feed(bp[r].w);
                zone_poll();
            }
        }
        if (!zones.empty()) {
            hw.wr(zreg::FLUSH, 1);                                     // end the last frame
            zm.flush();
            zone_poll();
            if (zm.reports.size() != zseen) { zone_bad++; std::printf("zone: report count FPGA %u, model %zu\n", zseen, zm.reports.size()); }
            std::printf("zone monitor: %u frames, %ld with an alarm, %ld report mismatches (FPGA ALARMED register %u)\n",
                        zseen, zone_alarm_frames, zone_bad, hw.rd(zreg::ALARMED));
        }
        double total_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_all).count();
        if (fout) std::fclose(fout);

        // ---- counters ----
        uint32_t reg_cnt[C_COUNT];
        for (int i = 0; i < C_COUNT; i++) reg_cnt[i] = hw.rd(counter_addr(i));
        uint32_t want[C_COUNT];
        std::memset(want, 0, sizeof want);
        want[C_PKT_OK] = exp_cls[PK_OK]; want[C_CRC_ERR] = exp_cls[PK_CRC];
        want[C_LEN_ERR] = exp_cls[PK_LEN]; want[C_TYPE_ERR] = exp_cls[PK_TYPE];
        want[C_POINTS] = st.points; want[C_LOST_COLS] = st.lost_cols; want[C_GAPS] = st.gaps;
        want[C_REORDER] = st.reorder; want[C_FRAMES] = st.frames; want[C_BAD_FRAMES] = st.bad_frames;
        want[C_LOST_FRAMES] = st.lost_frames; want[C_TBL_FAULT] = st.tbl_fault;
        want[C_PKTS_IN] = (uint32_t)sent;
        bool cnt_ok = true;
        std::puts("\ncounter        register       model");
        for (int i = 0; i < C_COUNT; i++) {
            if (i == C_LINK_LOSS) continue;                            // depends on real timing, not checked
            bool eq = reg_cnt[i] == want[i];
            cnt_ok = cnt_ok && eq;
            std::printf("%-12s %10u  %10u  %s\n", counter_name(i), reg_cnt[i], want[i], eq ? "ok" : "DIFFERENT");
        }
        if (o.dump_regs) dump_regs(hw, "at the end");

        std::printf("\npackets sent %ld (dropped %ld), records compared %ld, record mismatches %ld, "
                    "count mismatches %ld, DMA failures %ld\n", sent, dropped, rec_total, rec_bad, count_bad, dma_fail);
        if (hw_s > 0)
            std::printf("throughput%s: %.1f packets/s, %.0f points/s (DMA+wait time %.3f s, total %.3f s)\n",
                        hw.is_mock() ? " (mock: software speed, not hardware)" : "",
                        (double)sent / hw_s, (double)st.points / hw_s, hw_s, total_s);

        if (o.sleep_s > 0) {
            // Low-power demo: enable = 0 and clk_off = 1. The core clock stops when the core is empty.
            hw.wr(reg::CTRL, reg::CTRL_CLK_OFF);
            uint32_t stv = 0;
            for (int i = 0; i < 100 && !(stv & reg::STATUS_CLK_GATED); i++) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                stv = hw.rd(reg::STATUS);
            }
            if (stv & reg::STATUS_CLK_GATED)
                std::printf("\nsleep: core clock OFF (STATUS 0x%08x) for %d s; read the power now "
                            "(other shell: sudo platformstats -p)\n", stv, o.sleep_s);
            else
                std::printf("\nsleep: core stopped, but the core clock is still ON (STATUS 0x%08x): "
                            "this bitstream has no clock gate (LOW_POWER bit 2). Waiting %d s anyway\n",
                            stv, o.sleep_s);
            std::fflush(stdout);
            std::this_thread::sleep_for(std::chrono::seconds(o.sleep_s));
            hw.wr(reg::CTRL, 0);                                        // clock on again, still stopped
            std::printf("sleep: done, STATUS 0x%08x\n", hw.rd(reg::STATUS));
        }

        bool pass = cnt_ok && rec_bad == 0 && count_bad == 0 && dma_fail == 0 && sent > 0 && zone_bad == 0;
        std::printf("RESULT: %s\n", pass ? "PASS" : "FAIL");
        return pass ? 0 : 1;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "ERROR: %s\n", e.what());
        return 1;
    }
}
