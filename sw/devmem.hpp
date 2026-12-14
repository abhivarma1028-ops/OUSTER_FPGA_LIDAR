// devmem.hpp - map a physical address range through /dev/mem.
#pragma once
#include <fcntl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <cerrno>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>

class DevMem {
public:
    DevMem(uint64_t phys, size_t size) : size_(size) {
        int fd = ::open("/dev/mem", O_RDWR | O_SYNC);
        if (fd < 0) throw std::runtime_error(std::string("cannot open /dev/mem (run as root): ") + std::strerror(errno));
        long page = ::sysconf(_SC_PAGESIZE);
        uint64_t base = phys & ~(uint64_t)(page - 1);
        off_ = (size_t)(phys - base);
        map_len_ = size + off_;
        void* p = ::mmap(nullptr, map_len_, PROT_READ | PROT_WRITE, MAP_SHARED, fd, (off_t)base);
        int e = errno;
        ::close(fd);
        if (p == MAP_FAILED) throw std::runtime_error(std::string("mmap failed: ") + std::strerror(e));
        base_ = (volatile uint8_t*)p;
    }
    ~DevMem() { if (base_) ::munmap((void*)base_, map_len_); }
    DevMem(const DevMem&) = delete;
    DevMem& operator=(const DevMem&) = delete;

    uint32_t rd32(size_t off) const { return *(volatile uint32_t*)(base_ + off_ + off); }
    void wr32(size_t off, uint32_t v) { *(volatile uint32_t*)(base_ + off_ + off) = v; }
    size_t size() const { return size_; }

    // Copy with aligned 32-bit accesses only. The mapping is device-like memory,
    // so memcpy with wide or unaligned accesses is not safe here.
    void write_bytes(size_t off, const uint8_t* src, size_t n) {
        volatile uint32_t* d = (volatile uint32_t*)(base_ + off_ + off);
        size_t i = 0;
        for (; i + 4 <= n; i += 4) { uint32_t w; std::memcpy(&w, src + i, 4); d[i / 4] = w; }
        if (i < n) { uint32_t w = 0; std::memcpy(&w, src + i, n - i); d[i / 4] = w; }
    }
    void read_bytes(size_t off, uint8_t* dst, size_t n) const {
        volatile const uint32_t* s = (volatile const uint32_t*)(base_ + off_ + off);
        size_t i = 0;
        for (; i + 4 <= n; i += 4) { uint32_t w = s[i / 4]; std::memcpy(dst + i, &w, 4); }
        if (i < n) { uint32_t w = s[i / 4]; std::memcpy(dst + i, &w, n - i); }
    }

private:
    volatile uint8_t* base_ = nullptr;
    size_t size_, off_ = 0, map_len_ = 0;
};
