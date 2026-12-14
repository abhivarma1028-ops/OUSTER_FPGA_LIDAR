// zone.hpp - 3D zone monitor: zone file, register access, and a software reference
// (same rules as rtl/zone_monitor.sv) to check the FPGA's reports.
//
// Zone file: one zone per line, metres in the sensor frame, '#' starts a comment:
//   name  xmin xmax  ymin ymax  zmin zmax  threshold_points
#pragma once
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "hw.hpp"

namespace zreg {
constexpr uint32_t BASE = 0x100, ALARM = 0x200, FRAMES = 0x204, ALARMED = 0x208, FLUSH = 0x20C, COUNT = 0x220;
constexpr int MAX_ZONES = 8;
}

struct Zone {
    std::string name;
    int32_t lo[3], hi[3];     // 1/16 mm, the unit of the point record
    uint32_t thresh;
};

struct ZoneReport {
    uint32_t fid = 0, alarm = 0;
    uint32_t count[zreg::MAX_ZONES] = {};
};

inline std::vector<Zone> load_zones(const std::string& path) {
    std::ifstream f(path);
    if (!f) throw std::runtime_error("cannot open zone file " + path);
    std::vector<Zone> zs;
    std::string line;
    auto q = [](double m) { return (int32_t)std::lround(m * 16000.0); };
    while (std::getline(f, line)) {
        line = line.substr(0, line.find('#'));
        std::istringstream s(line);
        Zone z;
        double v[6];
        if (!(s >> z.name)) continue;
        for (double& x : v)
            if (!(s >> x)) throw std::runtime_error("zone file: bad line: " + line);
        if (!(s >> z.thresh)) throw std::runtime_error("zone file: no threshold: " + line);
        for (int a = 0; a < 3; a++) { z.lo[a] = q(v[2 * a]); z.hi[a] = q(v[2 * a + 1]); }
        zs.push_back(z);
    }
    if (zs.empty() || zs.size() > (size_t)zreg::MAX_ZONES) throw std::runtime_error("zone file: need 1..8 zones");
    return zs;
}

inline void write_zones(Hw& hw, const std::vector<Zone>& zs) {
    for (int z = 0; z < zreg::MAX_ZONES; z++) {
        uint32_t b = zreg::BASE + 0x20u * (uint32_t)z;
        bool used = z < (int)zs.size();
        for (int a = 0; a < 3; a++) {
            hw.wr(b + 8u * (uint32_t)a, used ? (uint32_t)zs[z].lo[a] : 0u);
            hw.wr(b + 8u * (uint32_t)a + 4u, used ? (uint32_t)zs[z].hi[a] : 0u);
        }
        hw.wr(b + 0x18, used ? zs[z].thresh : 0u);
        hw.wr(b + 0x1C, used ? 1u : 0u);
    }
}

inline ZoneReport read_report(Hw& hw, size_t nz) {
    ZoneReport r;
    uint32_t a = hw.rd(zreg::ALARM);
    r.alarm = a & 0xFF;
    r.fid = (a >> 16) & 0xFF;
    for (size_t z = 0; z < nz; z++) r.count[z] = hw.rd(zreg::COUNT + 4u * (uint32_t)z);
    return r;
}

// Software reference. feed() takes the records in stream order; a frame ends at the first record
// of a new frame id (word 5 [31:24]); flush() ends the open frame.
class ZoneModel {
public:
    explicit ZoneModel(const std::vector<Zone>& zs) : zs_(zs) {}
    void feed(const uint32_t w[6]) {
        uint32_t fid = w[5] >> 24;
        if (started_ && fid != cur_) finish();
        started_ = true;
        cur_ = fid;
        if (!(w[5] >> 20 & 1)) return;
        int32_t v[3] = {(int32_t)w[0], (int32_t)w[1], (int32_t)w[2]};
        for (size_t z = 0; z < zs_.size(); z++) {
            bool in = true;
            for (int a = 0; a < 3; a++) in = in && v[a] >= zs_[z].lo[a] && v[a] <= zs_[z].hi[a];
            if (in && cnt_[z] != 0xFFFFFF) cnt_[z]++;
        }
    }
    void flush() { if (started_) finish(); }
    std::vector<ZoneReport> reports;

private:
    void finish() {
        ZoneReport r;
        r.fid = cur_;
        for (size_t z = 0; z < zs_.size(); z++) {
            r.count[z] = cnt_[z];
            if (zs_[z].thresh && cnt_[z] >= zs_[z].thresh) r.alarm |= 1u << z;
            cnt_[z] = 0;
        }
        reports.push_back(r);
    }
    std::vector<Zone> zs_;
    uint32_t cnt_[zreg::MAX_ZONES] = {};
    uint32_t cur_ = 0;
    bool started_ = false;
};

inline bool same_report(const ZoneReport& a, const ZoneReport& b, size_t nz) {
    if (a.fid != b.fid || a.alarm != b.alarm) return false;
    for (size_t z = 0; z < nz; z++) if (a.count[z] != b.count[z]) return false;
    return true;
}

inline void print_report(const char* who, const ZoneReport& r, const std::vector<Zone>& zs) {
    std::printf("%s frame %3u:", who, r.fid);
    for (size_t z = 0; z < zs.size(); z++)
        std::printf("  %s=%u%s", zs[z].name.c_str(), r.count[z], (r.alarm >> z & 1) ? "(ALARM)" : "");
    std::printf("\n");
}
