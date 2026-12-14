// pkt_class.hpp - which event counter a packet moves (from rtl/lidar_pkt_parser.sv).
// Used by the app (expected values) and by the mock (register values).
#pragma once
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "pack.hpp"

enum PktClass { PK_OK, PK_CRC, PK_LEN, PK_TYPE };

inline PktClass classify_packet(const lm_cfg_t& cfg, const uint8_t* b, size_t len) {
    size_t nw = len / 4;
    uint32_t w0 = 0;
    if (nw) std::memcpy(&w0, b, 4);
    if (nw == 0 || (w0 & 0xFFFF) != 1) return PK_TYPE;
    if ((int)nw != lm_expected_words(&cfg)) return PK_LEN;
    if (cfg.crc_en) {
        uint64_t got = 0;
        std::memcpy(&got, b + len - 8, 8);
        if (got != lm_crc64(b, len - 8)) return PK_CRC;
    }
    return PK_OK;
}
