// pack.hpp - reader for the board pack file made by tools/make_board_pack.py.
//
// Pack format, version 1. Little-endian, no padding:
//   u32 magic 0x314B504C ("LPK1")      u32 version = 1
//   i32 profile, ppc, cpp, crc_en, col_shift, n_q4, bx_q4, bz_q4
//   u32 n_packets                       u32 expected_words
//   i32 A[ppc], B[ppc], S[ppc]          per beam, Q2.24
//   i32 ce[2048], se[2048]              encoder tables, Q2.24
//   n_packets x { u32 length, payload bytes }
#pragma once
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

extern "C" {
#include "../golden/lidar_model.h"
}

struct Pack {
    lm_cfg_t cfg;                              // for the C model (no faults set)
    uint32_t expected_words = 0;
    std::vector<std::vector<uint8_t>> packets;
};

inline Pack load_pack(const std::string& path) {
    FILE* f = std::fopen(path.c_str(), "rb");
    if (!f) throw std::runtime_error("cannot open pack file " + path);
    std::vector<uint8_t> d;
    uint8_t tmp[65536];
    size_t n;
    while ((n = std::fread(tmp, 1, sizeof tmp, f)) > 0) d.insert(d.end(), tmp, tmp + n);
    std::fclose(f);

    size_t pos = 0;
    auto need = [&](size_t k) {
        if (pos + k > d.size()) throw std::runtime_error("pack file is too short");
    };
    auto u32 = [&]() { need(4); uint32_t v; std::memcpy(&v, &d[pos], 4); pos += 4; return v; };
    // (the pack is little-endian; this code assumes a little-endian host, as x86 and ARM Linux are)

    Pack p;
    std::memset(&p.cfg, 0, sizeof p.cfg);
    if (u32() != 0x314B504Cu) throw std::runtime_error("bad pack magic");
    if (u32() != 1u) throw std::runtime_error("unsupported pack version");
    p.cfg.profile = (int32_t)u32();
    p.cfg.ppc = (int32_t)u32();
    p.cfg.cpp = (int32_t)u32();
    p.cfg.crc_en = (int32_t)u32();
    p.cfg.col_shift = (int32_t)u32();
    p.cfg.n_q4 = (int32_t)u32();
    p.cfg.bx_q4 = (int32_t)u32();
    p.cfg.bz_q4 = (int32_t)u32();
    uint32_t np = u32();
    p.expected_words = u32();
    if (p.cfg.ppc < 1 || p.cfg.ppc > 256) throw std::runtime_error("pixels per column must be 1..256");
    if (p.cfg.cpp < 1 || p.cfg.cpp > 63) throw std::runtime_error("columns per packet must be 1..63");
    for (int i = 0; i < p.cfg.ppc; i++) p.cfg.A[i] = (int32_t)u32();
    for (int i = 0; i < p.cfg.ppc; i++) p.cfg.B[i] = (int32_t)u32();
    for (int i = 0; i < p.cfg.ppc; i++) p.cfg.S[i] = (int32_t)u32();
    for (int i = 0; i < 2048; i++) p.cfg.ce[i] = (int32_t)u32();
    for (int i = 0; i < 2048; i++) p.cfg.se[i] = (int32_t)u32();
    for (uint32_t i = 0; i < np; i++) {
        uint32_t len = u32();
        need(len);
        p.packets.emplace_back(d.begin() + pos, d.begin() + pos + len);
        pos += len;
    }
    return p;
}
