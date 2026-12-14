// devmem_hw.hpp - the real board: lidar registers and AXI DMA through /dev/mem;
// the DMA buffer from a dma-heap (default) or a fixed address (dma_buf.hpp).
#pragma once
#include <cstdio>
#include <memory>

#include "dma_buf.hpp"

#include "axi_dma.hpp"
#include "hw.hpp"

class DevMemHw : public Hw {
public:
    static constexpr size_t TX_SIZE = 1u << 20;      // TX buffer: first 1 MiB of the region

    // The boot firmware leaves the PS-to-PL port M_AXI_HPM0_FPD at 128 bits, but the PL
    // design uses 32 bits. Until bits [9:8] of AFI_FS are 0, every register read gives 0.
    static uint64_t afi_fix(uint64_t csr_base, bool enable) {
        if (enable) {
            DevMem afi(0xFD615000, 0x1000);
            uint32_t v = afi.rd32(0);
            std::printf("AFI_FS (0xFD615000) before: 0x%08x\n", v);
            if (v & 0x300) afi.wr32(0, v & ~0x300u);
            std::printf("AFI_FS (0xFD615000) after:  0x%08x\n", afi.rd32(0));
            // Same problem on the DMA port: S_AXI_HP0_FPD (AFIFM2) is 64 bits in the design
            // (PSU__SAXIGP2__DATA_WIDTH = 64), but the boot firmware leaves it at 128 bits.
            // RDCTRL (+0x00) and WRCTRL (+0x14), bits [1:0]: 0 = 128, 1 = 64, 2 = 32.
            DevMem hp0(0xFD380000, 0x1000);
            for (uint32_t off : {0x00u, 0x14u}) {
                uint32_t r = hp0.rd32(off);
                if ((r & 3u) != 1u) hp0.wr32(off, (r & ~3u) | 1u);
                std::printf("HP0 %s (0x%08x): 0x%08x -> 0x%08x (64-bit)\n", off ? "WRCTRL" : "RDCTRL",
                            0xFD380000u + off, r, hp0.rd32(off));
            }
        }
        return csr_base;
    }

    // buf_phys != 0: map that fixed address. heap "huge": one 2 MiB hugepage below 4 GiB (default).
    // Other heap name: /dev/dma_heap/<heap> (fails on the KR260 Ubuntu kernel: pagemap cannot see it).
    DevMemHw(uint64_t csr_base, uint64_t dma_base, uint64_t buf_phys, uint64_t buf_size, bool do_afi_fix = true,
             const std::string& heap = "huge")
        : csr_(afi_fix(csr_base, do_afi_fix), 0x1000), dmam_(dma_base, 0x10000),
          buf_(buf_phys ? (DmaBuf*)new DevMemBuf(buf_phys, buf_size)
               : heap == "huge" ? (DmaBuf*)new HugeBuf(buf_size) : (DmaBuf*)new HeapBuf(heap, buf_size)),
          dma_(dmam_), buf_phys_(buf_->phys()), buf_size_(buf_->size()) {
        if (buf_size < TX_SIZE + (1u << 20)) throw std::runtime_error("buffer region is too small (need > 2 MiB)");
        if (buf_phys_ + buf_size_ > (1ull << 32)) throw std::runtime_error("buffer above 4 GiB: the AXI DMA has 32-bit addresses");
    }
    bool is_mock() const override { return false; }
    uint32_t rd(uint32_t off) override { return csr_.rd32(off); }
    void wr(uint32_t off, uint32_t v) override { csr_.wr32(off, v); }
    void dma_reset() override {
        if (!dma_.reset()) throw std::runtime_error("DMA reset did not finish");
    }
    size_t rx_capacity() const override { return buf_size_ - TX_SIZE; }
    void s2mm_arm(uint32_t max_bytes) override {
        buf_->before_rx(TX_SIZE, max_bytes);
        dma_.s2mm_start(buf_phys_ + TX_SIZE, max_bytes);
    }
    void mm2s_send(const uint8_t* p, size_t len) override {
        if (len > TX_SIZE) throw std::runtime_error("packet larger than the 1 MiB TX buffer");
        buf_->write_bytes(0, p, len);
        dma_.mm2s_start(buf_phys_, (uint32_t)len);
    }
    bool wait(bool want_rx, int timeout_ms, std::string& err) override {
        auto t0 = std::chrono::steady_clock::now();
        bool tx_done = false, rx_done = !want_rx;
        while (!(tx_done && rx_done)) {
            if (!tx_done) {
                int s = dma_.poll(AxiDma::MM2S_DMASR);
                if (s < 0) { err = "MM2S error, DMASR=" + hex(dma_.status(AxiDma::MM2S_DMASR)); return false; }
                tx_done = s == 1;
            }
            if (!rx_done) {
                int s = dma_.poll(AxiDma::S2MM_DMASR);
                if (s < 0) { err = "S2MM error, DMASR=" + hex(dma_.status(AxiDma::S2MM_DMASR)); return false; }
                rx_done = s == 1;
            }
            if (AxiDma::since_ms(t0) > timeout_ms) {
                err = std::string("timeout: ") + (tx_done ? "" : "MM2S not done ") + (rx_done ? "" : "S2MM not done");
                return false;
            }
        }
        return true;
    }
    uint32_t rx_bytes() override { return dma_.s2mm_length(); }
    void rx_read(void* dst, size_t n) override { buf_->read_bytes(TX_SIZE, (uint8_t*)dst, n); }

private:
    static std::string hex(uint32_t v) { char b[16]; std::snprintf(b, sizeof b, "0x%08x", v); return b; }
    DevMem csr_, dmam_;
    std::unique_ptr<DmaBuf> buf_;
    AxiDma dma_;
    uint64_t buf_phys_, buf_size_;
};
