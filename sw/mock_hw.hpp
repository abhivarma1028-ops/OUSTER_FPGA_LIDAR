// mock_hw.hpp - software stand-in for the lidar block and the AXI DMA (make mock).
//
// The registers follow rtl/lidar_csr.sv: ID, VERSION, read-write registers with
// their bit masks, table writes, counters. The DMA is instant. A packet that is
// sent by MM2S is processed by the C model, and the records go to the RX buffer.
// The model configuration is built ONLY from what the app wrote to the registers.
// The encoder tables are a ROM in the real block, so the mock gets them from the pack.
//
// This proves the app logic. It does not prove the FPGA.
#pragma once
#include <cstring>
#include <vector>

#include "hw.hpp"
#include "lidar_regs.hpp"
#include "pkt_class.hpp"

class MockHw : public Hw {
public:
    explicit MockHw(const lm_cfg_t& rom) {
        std::memset(&cfg_, 0, sizeof cfg_);
        std::memcpy(cfg_.ce, rom.ce, sizeof cfg_.ce);          // encoder ROM
        std::memcpy(cfg_.se, rom.se, sizeof cfg_.se);
        std::memset(&st_, 0, sizeof st_);
        std::memset(cnt_, 0, sizeof cnt_);
        profile_ = 0; col_shift_ = 1; crc_en_ = 0; ppc_ = 128; cpp_ = 16;
        apply_cfg();
        rx_.resize(8u << 20);
    }
    bool is_mock() const override { return true; }

    uint32_t rd(uint32_t off) override {
        if (off >= reg::CNT_BASE && off < reg::CNT_BASE + 4u * C_COUNT) return counters()[(off - reg::CNT_BASE) / 4];
        switch (off) {
            case reg::ID: return reg::ID_VALUE;
            case reg::VERSION: return reg::VERSION_VALUE;
            case reg::CTRL: return enable_;
            case reg::CFG: return (uint32_t)(crc_en_ << 4 | col_shift_ << 2 | profile_);
            case reg::GEOM: return (uint32_t)(cpp_ << 16 | ppc_);
            case reg::N_Q4: return n_q4_;
            case reg::BX_Q4: return (uint32_t)bx_q4_ & 0xFFFFF;
            case reg::BZ_Q4: return (uint32_t)bz_q4_ & 0xFFFFF;
            case reg::WD_TIMEOUT: return wd_;
            case reg::IRQ_ENABLE: return irq_en_;
            case reg::IRQ_STATUS: return irq_st_;
            case reg::STATUS: return (uint32_t)((st_.tbl_fault ? 2 : 0) | (cnt_[C_PKTS_IN] ? 1 : 0));
            case reg::TBL_ADDR: return tbl_addr_ | (tbl_inj_ << 16);
            case reg::TBL_DATA0: return tbl_lo_ & 0xFFFFFFFFu;
            case reg::TBL_DATA1: return (uint32_t)(tbl_lo_ >> 32);
            case reg::REPLAY_PERIOD: return period_;
            default: return 0;       // TBL_DATA2 is write-only; unused addresses read 0
        }
    }
    void wr(uint32_t off, uint32_t v) override {
        switch (off) {
            case reg::CTRL:
                enable_ = v & 1;
                if (v & 2) soft_reset();
                break;
            case reg::CFG: profile_ = v & 3; col_shift_ = (v >> 2) & 3; crc_en_ = (v >> 4) & 1; apply_cfg(); break;
            case reg::GEOM: ppc_ = v & 0x1FF; cpp_ = (v >> 16) & 0x3F; apply_cfg(); break;
            case reg::N_Q4: n_q4_ = v & 0xFFFF; apply_cfg(); break;
            case reg::BX_Q4: bx_q4_ = sext20(v); apply_cfg(); break;
            case reg::BZ_Q4: bz_q4_ = sext20(v); apply_cfg(); break;
            case reg::WD_TIMEOUT: wd_ = v; break;
            case reg::IRQ_ENABLE: irq_en_ = v & 0x1F; break;
            case reg::IRQ_STATUS: irq_st_ &= ~(v & 0x1F); break;
            case reg::TBL_ADDR: tbl_addr_ = v & 0xFF; tbl_inj_ = (v >> 16) & 7; break;
            case reg::TBL_DATA0: tbl_lo_ = (tbl_lo_ & ~0xFFFFFFFFull) | v; break;
            case reg::TBL_DATA1: tbl_lo_ = (tbl_lo_ & 0xFFFFFFFFull) | ((uint64_t)v << 32); break;
            case reg::TBL_DATA2: store_table(v & 0x3FFF); break;   // this write stores the entry
            case reg::REPLAY_PERIOD: period_ = v; break;
            default: break;
        }
    }
    void dma_reset() override { rx_len_ = 0; rx_ready_ = false; armed_ = false; }
    size_t rx_capacity() const override { return rx_.size(); }
    void s2mm_arm(uint32_t max_bytes) override { armed_ = true; arm_max_ = max_bytes; rx_len_ = 0; rx_ready_ = false; }

    void mm2s_send(const uint8_t* p, size_t len) override {
        tx_done_ = true;
        rx_ready_ = false;
        if (!enable_) { tx_done_ = false; return; }               // CTRL.enable = 0: the input waits
        cnt_[C_PKTS_IN]++;
        PktClass k = classify_packet(cfg_, p, len);
        if (k == PK_OK) cnt_[C_PKT_OK]++;
        if (k == PK_CRC) cnt_[C_CRC_ERR]++;
        if (k == PK_LEN) cnt_[C_LEN_ERR]++;
        if (k == PK_TYPE) cnt_[C_TYPE_ERR]++;
        std::vector<lm_beat_t> beats(2 * (size_t)cfg_.ppc * cfg_.cpp + 1);
        int n = lm_packet(&cfg_, &st_, p, len, beats.data());
        size_t bytes = (size_t)n * 24;
        if (n == 0) return;                                       // no output: S2MM never completes
        if (bytes > rx_.size()) bytes = rx_.size() / 24 * 24;
        for (size_t i = 0; i < bytes / 24; i++) std::memcpy(&rx_[i * 24], beats[i].w, 24);
        if (armed_) {
            rx_len_ = (uint32_t)(bytes > arm_max_ ? arm_max_ : bytes);
            rx_ready_ = true;
        }
    }
    bool wait(bool want_rx, int, std::string& err) override {
        if (!tx_done_) { err = "timeout: MM2S not done (mock: block not enabled)"; return false; }
        if (want_rx && !rx_ready_) { err = "timeout: S2MM not done (mock: no records)"; return false; }
        armed_ = false;
        return true;
    }
    uint32_t rx_bytes() override { return rx_len_; }
    void rx_read(void* dst, size_t n) override { std::memcpy(dst, rx_.data(), n); }

private:
    static int32_t sext20(uint32_t v) { v &= 0xFFFFF; return (int32_t)(v ^ 0x80000) - 0x80000; }
    static int32_t sext26(uint32_t v) { v &= 0x3FFFFFF; return (int32_t)(v ^ 0x2000000) - 0x2000000; }
    void apply_cfg() {
        cfg_.profile = profile_; cfg_.col_shift = col_shift_; cfg_.crc_en = crc_en_;
        cfg_.ppc = ppc_; cfg_.cpp = cpp_;
        cfg_.n_q4 = n_q4_; cfg_.bx_q4 = bx_q4_; cfg_.bz_q4 = bz_q4_;
    }
    void store_table(uint32_t d2) {
        uint64_t m = (1ull << 26) - 1;
        // 78-bit word {S, B, A}: A = bits 25:0, B = 51:26, S = 77:52
        uint64_t a = tbl_lo_ & m, b = (tbl_lo_ >> 26) & m;
        uint64_t s = ((tbl_lo_ >> 52) | ((uint64_t)d2 << 12)) & m;
        cfg_.A[tbl_addr_] = sext26((uint32_t)a);
        cfg_.B[tbl_addr_] = sext26((uint32_t)b);
        cfg_.S[tbl_addr_] = sext26((uint32_t)s);
        cfg_.fault[tbl_addr_] = tbl_inj_ != 0;                    // wrong parity stored
    }
    void soft_reset() {                                           // counters restart; config and tables stay
        std::memset(&st_, 0, sizeof st_);
        std::memset(cnt_, 0, sizeof cnt_);
        irq_st_ = 0;
    }
    const uint32_t* counters() {
        cnt_[C_POINTS] = st_.points; cnt_[C_LOST_COLS] = st_.lost_cols; cnt_[C_GAPS] = st_.gaps;
        cnt_[C_REORDER] = st_.reorder; cnt_[C_FRAMES] = st_.frames; cnt_[C_BAD_FRAMES] = st_.bad_frames;
        cnt_[C_LOST_FRAMES] = st_.lost_frames; cnt_[C_TBL_FAULT] = st_.tbl_fault;
        return cnt_;
    }

    lm_cfg_t cfg_;
    lm_state_t st_;
    uint32_t cnt_[C_COUNT];
    int profile_, col_shift_, crc_en_, ppc_, cpp_;
    uint32_t enable_ = 0, n_q4_ = 0, wd_ = 0, irq_en_ = 0, irq_st_ = 0, period_ = 0;
    int32_t bx_q4_ = 0, bz_q4_ = 0;
    uint32_t tbl_addr_ = 0, tbl_inj_ = 0;
    uint64_t tbl_lo_ = 0;
    std::vector<uint8_t> rx_;
    uint32_t rx_len_ = 0, arm_max_ = 0;
    bool rx_ready_ = false, armed_ = false, tx_done_ = false;
};
