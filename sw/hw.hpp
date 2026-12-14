// hw.hpp - the small interface between the application and the hardware.
// Real board: devmem_hw.hpp.  Test on a PC: mock_hw.hpp.
// Only these two files differ. main.cpp is the same for both.
#pragma once
#include <cstddef>
#include <cstdint>
#include <string>

class Hw {
public:
    virtual ~Hw() {}
    virtual bool is_mock() const = 0;
    virtual uint32_t rd(uint32_t csr_off) = 0;                 // lidar register read
    virtual void wr(uint32_t csr_off, uint32_t v) = 0;         // lidar register write
    virtual void dma_reset() = 0;                              // reset both DMA channels
    virtual size_t rx_capacity() const = 0;                    // size of the RX buffer, bytes
    virtual void s2mm_arm(uint32_t max_bytes) = 0;             // ready to receive records
    virtual void mm2s_send(const uint8_t* p, size_t len) = 0;  // copy to TX buffer and start
    // Wait for MM2S, and for S2MM if want_rx. Returns false and sets err on error or timeout.
    virtual bool wait(bool want_rx, int timeout_ms, std::string& err) = 0;
    virtual uint32_t rx_bytes() = 0;                           // bytes received by S2MM
    virtual void rx_read(void* dst, size_t n) = 0;             // copy from the RX buffer
};
