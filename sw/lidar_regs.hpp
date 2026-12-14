// lidar_regs.hpp - register map of rtl/lidar_csr.sv and the beam table words.
#pragma once
#include <cstdint>

namespace reg {
constexpr uint32_t ID = 0x00, VERSION = 0x04, CTRL = 0x08, CFG = 0x0C, GEOM = 0x10;
constexpr uint32_t N_Q4 = 0x14, BX_Q4 = 0x18, BZ_Q4 = 0x1C, WD_TIMEOUT = 0x20;
constexpr uint32_t IRQ_ENABLE = 0x24, IRQ_STATUS = 0x28, STATUS = 0x2C;
constexpr uint32_t TBL_ADDR = 0x30, TBL_DATA0 = 0x34, TBL_DATA1 = 0x38, TBL_DATA2 = 0x3C;
constexpr uint32_t REPLAY_PERIOD = 0x40;
constexpr uint32_t CNT_BASE = 0x80;      // 14 counters, 4 bytes each
constexpr uint32_t HDR_INIT_ID = 0xC0, PROD_SN_LO = 0xC4, PROD_SN_HI_ALERT = 0xC8;
constexpr uint32_t HDR_STATUS = 0xCC, COL_TS_LO = 0xD0, COL_TS_HI = 0xD4;

constexpr uint32_t ID_VALUE = 0x4C494441, VERSION_VALUE = 0x00010000;
constexpr uint32_t CTRL_ENABLE = 1, CTRL_SOFT_RESET = 2;
constexpr uint32_t CTRL_CLK_OFF = 4;        // LOW_POWER bit 2: stop the core clock when stopped and empty
constexpr uint32_t STATUS_CLK_GATED = 4;    // the core clock is off
}  // namespace reg

enum Counter {
    C_PKT_OK, C_CRC_ERR, C_LEN_ERR, C_TYPE_ERR, C_POINTS, C_LINK_LOSS, C_LOST_COLS,
    C_GAPS, C_REORDER, C_FRAMES, C_BAD_FRAMES, C_LOST_FRAMES, C_TBL_FAULT, C_PKTS_IN,
    C_COUNT
};
inline const char* counter_name(int i) {
    static const char* n[C_COUNT] = {"PKT_OK", "CRC_ERR", "LEN_ERR", "TYPE_ERR", "POINTS",
                                     "LINK_LOSS", "LOST_COLS", "GAPS", "REORDER", "FRAMES",
                                     "BAD_FRAMES", "LOST_FRAMES", "TBL_FAULT", "PKTS_IN"};
    return n[i];
}
inline uint32_t counter_addr(int i) { return reg::CNT_BASE + 4u * (uint32_t)i; }

// Beam table entry {S, B, A}: three 26-bit fields, 78 bits, split in three writes.
struct TblWords { uint32_t d0, d1, d2; };
inline TblWords table_word(int32_t a, int32_t b, int32_t s) {
    const uint64_t m = (1ull << 26) - 1;
    uint64_t lo = (uint64_t)((uint32_t)a & m) | (((uint64_t)((uint32_t)b & m)) << 26) |
                  (((uint64_t)((uint32_t)s & m)) << 52);      // bits 63:0 (S low 12 bits here)
    uint32_t hi = (uint32_t)(((uint32_t)s & m) >> 12);        // bits 77:64
    return {(uint32_t)lo, (uint32_t)(lo >> 32), hi};
}
