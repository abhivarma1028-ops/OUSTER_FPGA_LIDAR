// axi_dma.hpp - Xilinx AXI DMA in direct register mode (no scatter-gather).
#pragma once
#include <chrono>
#include <cstdint>
#include <string>

#include "devmem.hpp"

class AxiDma {
public:
    static constexpr uint32_t MM2S_DMACR = 0x00, MM2S_DMASR = 0x04, MM2S_SA = 0x18, MM2S_SA_MSB = 0x1C,
                              MM2S_LENGTH = 0x28, S2MM_DMACR = 0x30, S2MM_DMASR = 0x34,
                              S2MM_DA = 0x48, S2MM_DA_MSB = 0x4C, S2MM_LENGTH = 0x58;
    static constexpr uint32_t CR_RUN = 1u << 0, CR_RESET = 1u << 2;
    static constexpr uint32_t SR_HALTED = 1u << 0, SR_IDLE = 1u << 1, SR_IOC = 1u << 12;
    static constexpr uint32_t SR_ERR = (7u << 4) | (1u << 14);   // internal, slave, decode, err irq
    static constexpr uint32_t SR_CLEAR_IRQ = (1u << 12) | (1u << 13) | (1u << 14);

    explicit AxiDma(DevMem& m) : m_(m) {}

    bool reset() {
        m_.wr32(MM2S_DMACR, CR_RESET);
        m_.wr32(S2MM_DMACR, CR_RESET);
        auto t0 = std::chrono::steady_clock::now();
        while (m_.rd32(MM2S_DMACR) & CR_RESET || m_.rd32(S2MM_DMACR) & CR_RESET) {
            if (since_ms(t0) > 100) return false;
        }
        return true;
    }
    void s2mm_start(uint64_t phys, uint32_t len) {
        m_.wr32(S2MM_DMASR, SR_CLEAR_IRQ);
        m_.wr32(S2MM_DMACR, CR_RUN);
        m_.wr32(S2MM_DA, (uint32_t)phys);
        m_.wr32(S2MM_DA_MSB, (uint32_t)(phys >> 32));
        m_.wr32(S2MM_LENGTH, len);                  // writing LENGTH starts the transfer
    }
    void mm2s_start(uint64_t phys, uint32_t len) {
        m_.wr32(MM2S_DMASR, SR_CLEAR_IRQ);
        m_.wr32(MM2S_DMACR, CR_RUN);
        m_.wr32(MM2S_SA, (uint32_t)phys);
        m_.wr32(MM2S_SA_MSB, (uint32_t)(phys >> 32));
        m_.wr32(MM2S_LENGTH, len);
    }
    // Poll one channel. Returns 1 done, 0 not yet, -1 error.
    int poll(uint32_t sr_off) const {
        uint32_t sr = m_.rd32(sr_off);
        if (sr & SR_ERR) return -1;
        return (sr & SR_IOC) ? 1 : 0;
    }
    uint32_t status(uint32_t sr_off) const { return m_.rd32(sr_off); }
    uint32_t s2mm_length() const { return m_.rd32(S2MM_LENGTH); }

    static long since_ms(std::chrono::steady_clock::time_point t0) {
        return (long)std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count();
    }

private:
    DevMem& m_;
};
