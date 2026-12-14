// hw_only - proof program: the FPGA makes the points, not software.
// This program is linked WITHOUT the C model (no model.o): it contains no CRC code, no parser,
// no trigonometry and no XYZ math. It only: writes the configuration registers, moves each packet
// to the FPGA by DMA, moves the result back, and writes the FPGA's X, Y, Z words to a file.
// The file is then checked on the PC against the Ouster SDK (tools/board_view.py).
//
// Build: make hwonly (static arm64). Run: sudo ./lidar_hw_only --pack lidar_pack.bin --out points_hw.bin
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "devmem_hw.hpp"
#include "lidar_regs.hpp"
#include "pack.hpp"   // reads the pack file; only uses the lm_cfg_t struct, no model function

int main(int argc, char** argv) {
    std::string pack, out = "points_hw.bin";
    for (int i = 1; i + 1 < argc; i += 2) {
        std::string a = argv[i];
        if (a == "--pack") pack = argv[i + 1];
        else if (a == "--out") out = argv[i + 1];
    }
    if (pack.empty()) { std::puts("usage: lidar_hw_only --pack FILE [--out FILE]"); return 2; }
    try {
        Pack pk = load_pack(pack);
        const lm_cfg_t& c = pk.cfg;
        DevMemHw hw(0xA0000000, 0xA0010000, 0, 0x200000, true, "huge");
        if (hw.rd(reg::ID) != reg::ID_VALUE) { std::puts("ERROR: lidar block not found"); return 1; }

        // Configuration: sensor geometry and the 128-beam calibration table (from the sensor json).
        hw.wr(reg::CTRL, reg::CTRL_SOFT_RESET);
        hw.wr(reg::CFG, (uint32_t)(c.profile | (c.col_shift << 2) | (c.crc_en << 4)));
        hw.wr(reg::GEOM, (uint32_t)(c.ppc | (c.cpp << 16)));
        hw.wr(reg::N_Q4, (uint32_t)c.n_q4);
        hw.wr(reg::BX_Q4, (uint32_t)c.bx_q4 & 0xFFFFF);
        hw.wr(reg::BZ_Q4, (uint32_t)c.bz_q4 & 0xFFFFF);
        for (int i = 0; i < c.ppc; i++) {
            TblWords w = table_word(c.A[i], c.B[i], c.S[i]);
            hw.wr(reg::TBL_ADDR, (uint32_t)i);
            hw.wr(reg::TBL_DATA0, w.d0);
            hw.wr(reg::TBL_DATA1, w.d1);
            hw.wr(reg::TBL_DATA2, w.d2);
        }
        hw.wr(reg::CTRL, reg::CTRL_ENABLE);
        hw.dma_reset();

        FILE* f = std::fopen(out.c_str(), "wb");
        if (!f) { std::printf("ERROR: cannot write %s\n", out.c_str()); return 1; }
        const uint32_t rx_max = (uint32_t)((2 * c.ppc * c.cpp + 2) * 24);
        std::vector<uint8_t> rx(rx_max);
        long records = 0, points = 0, fails = 0;
        auto t0 = std::chrono::steady_clock::now();
        for (const auto& p : pk.packets) {
            size_t len = p.size() & ~(size_t)3;
            hw.s2mm_arm(rx_max);
            hw.mm2s_send(p.data(), len);
            std::string err;
            if (!hw.wait(true, 2000, err)) { std::printf("DMA failure: %s\n", err.c_str()); if (++fails >= 3) break; hw.dma_reset(); continue; }
            uint32_t n = hw.rx_bytes();
            hw.rx_read(rx.data(), n < rx_max ? n : rx_max);
            for (uint32_t r = 0; r + 24 <= n; r += 24) {
                uint32_t w[6];
                std::memcpy(w, &rx[r], 24);
                records++;
                if (w[5] >> 20 & 1) {                    // FPGA "point valid" flag
                    float v[4] = {(float)(int32_t)w[0] / 16000.0f, (float)(int32_t)w[1] / 16000.0f,
                                  (float)(int32_t)w[2] / 16000.0f, (float)(w[3] >> 24)};   // unit change only
                    std::fwrite(v, sizeof v, 1, f);
                    points++;
                }
            }
        }
        double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        std::fclose(f);
        std::printf("packets %zu, records from FPGA %ld, points written %ld, DMA failures %ld, %.3f s\n",
                    pk.packets.size(), records, points, fails, s);
        std::puts("FPGA counters (hardware registers, never written by software):");
        for (int i = 0; i < C_COUNT; i++) std::printf("  %-11s %u\n", counter_name(i), hw.rd(counter_addr(i)));
        std::printf("wrote %s -> check it on the PC against the Ouster SDK\n", out.c_str());
        return fails ? 1 : 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "ERROR: %s\n", e.what());
        return 1;
    }
}
