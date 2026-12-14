// dma_buf.hpp - the DMA buffer of the real board, in two forms.
//
//   DevMemBuf : a fixed physical address mapped through /dev/mem (needs memory that Linux does not own).
//   HeapBuf   : a buffer that Linux allocates from a dma-heap (default /dev/dma_heap/reserved = the CMA
//               area). Physically contiguous, so the AXI DMA (simple mode, one address) can use it.
//
// Why HeapBuf: on the KR260 Ubuntu image every low address (0x0-0x7FEFFFFF) is Linux RAM and the kernel
// has CONFIG_STRICT_DEVMEM=y, so /dev/mem refuses to map 0x70000000 (it is inside the cma=800M area).
//
// Caches: the DMA uses S_AXI_HP0_FPD, which is NOT cache-coherent, and the heap mapping is cached.
// So the CPU cleans the TX data to DDR before MM2S reads it, and invalidates the RX range before it reads
// what S2MM wrote. Linux on arm64 lets user space run "dc cvac" / "dc civac" (SCTLR_EL1.UCI = 1).
#pragma once
#include <fcntl.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>

#include "devmem.hpp"

class DmaBuf {
public:
    virtual ~DmaBuf() {}
    virtual uint64_t phys() const = 0;
    virtual size_t size() const = 0;
    virtual void write_bytes(size_t off, const uint8_t* src, size_t n) = 0;  // CPU -> DDR (for MM2S)
    virtual void read_bytes(size_t off, uint8_t* dst, size_t n) = 0;         // DDR -> CPU (after S2MM)
    virtual void before_rx(size_t off, size_t n) { (void)off; (void)n; }    // call before S2MM starts
};

class DevMemBuf : public DmaBuf {
public:
    DevMemBuf(uint64_t phys, size_t size) : m_(phys, size), phys_(phys) {}
    uint64_t phys() const override { return phys_; }
    size_t size() const override { return m_.size(); }
    void write_bytes(size_t off, const uint8_t* src, size_t n) override { m_.write_bytes(off, src, n); }
    void read_bytes(size_t off, uint8_t* dst, size_t n) override { m_.read_bytes(off, dst, n); }

private:
    DevMem m_;
    uint64_t phys_;
};

// ---- cache maintenance by virtual address (arm64); no-op elsewhere so the file still compiles on a PC
namespace cache {
inline size_t line() {
#if defined(__aarch64__)
    uint64_t ctr;
    asm volatile("mrs %0, ctr_el0" : "=r"(ctr));
    return (size_t)4 << ((ctr >> 16) & 0xF);  // DminLine: log2 of words
#else
    return 64;
#endif
}
inline void clean(const void* p, size_t n) {      // write dirty lines to DDR
#if defined(__aarch64__)
    size_t l = line();
    uintptr_t a = (uintptr_t)p & ~(uintptr_t)(l - 1), e = (uintptr_t)p + n;
    for (; a < e; a += l) asm volatile("dc cvac, %0" ::"r"(a) : "memory");
    asm volatile("dsb sy" ::: "memory");
#else
    (void)p; (void)n;
#endif
}
inline void flush(const void* p, size_t n) {      // write back and drop: next read comes from DDR
#if defined(__aarch64__)
    size_t l = line();
    uintptr_t a = (uintptr_t)p & ~(uintptr_t)(l - 1), e = (uintptr_t)p + n;
    for (; a < e; a += l) asm volatile("dc civac, %0" ::"r"(a) : "memory");
    asm volatile("dsb sy" ::: "memory");
#else
    (void)p; (void)n;
#endif
}
}  // namespace cache

// dma-heap ioctl (same layout as <linux/dma-heap.h>, written out so the PC build needs no kernel headers)
struct lidar_dma_heap_alloc {
    uint64_t len;
    uint32_t fd;
    uint32_t fd_flags;
    uint64_t heap_flags;
};
#define LIDAR_DMA_HEAP_IOCTL_ALLOC _IOWR('H', 0x0, struct lidar_dma_heap_alloc)

class HeapBuf : public DmaBuf {
public:
    HeapBuf(const std::string& heap, size_t size) : size_(size) {
        std::string path = "/dev/dma_heap/" + heap;
        int hfd = ::open(path.c_str(), O_RDWR | O_CLOEXEC);
        if (hfd < 0) throw std::runtime_error("cannot open " + path + " (run as root): " + std::strerror(errno));
        lidar_dma_heap_alloc a{};
        a.len = size;
        a.fd_flags = O_RDWR | O_CLOEXEC;
        int r = ::ioctl(hfd, LIDAR_DMA_HEAP_IOCTL_ALLOC, &a);
        int e = errno;
        ::close(hfd);
        if (r < 0) throw std::runtime_error("dma-heap allocation of " + std::to_string(size) + " bytes failed: " + std::strerror(e));
        fd_ = (int)a.fd;
        void* p = ::mmap(nullptr, size_, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, 0);
        if (p == MAP_FAILED) { e = errno; ::close(fd_); throw std::runtime_error(std::string("mmap of the dma-buf failed: ") + std::strerror(e)); }
        base_ = (uint8_t*)p;
        std::memset(base_, 0, size_);   // fault every page in, so pagemap can see it
        phys_ = find_phys();
        cache::flush(base_, size_);     // the zeroes are now in DDR, no dirty line can land on DMA data later
        std::printf("DMA buffer: %s, %zu bytes at physical 0x%llx (contiguous, checked)\n",
                    path.c_str(), size_, (unsigned long long)phys_);
    }
    ~HeapBuf() override {
        if (base_) ::munmap(base_, size_);
        if (fd_ >= 0) ::close(fd_);
    }
    HeapBuf(const HeapBuf&) = delete;
    HeapBuf& operator=(const HeapBuf&) = delete;

    uint64_t phys() const override { return phys_; }
    size_t size() const override { return size_; }
    void write_bytes(size_t off, const uint8_t* src, size_t n) override {
        std::memcpy(base_ + off, src, n);
        cache::clean(base_ + off, n);
    }
    void before_rx(size_t off, size_t n) override { cache::flush(base_ + off, n); }
    void read_bytes(size_t off, uint8_t* dst, size_t n) override {
        cache::flush(base_ + off, n);   // drop lines the CPU may have fetched during the DMA
        std::memcpy(dst, base_ + off, n);
    }

private:
    // Physical address of every page from /proc/self/pagemap (PFN needs root). The DMA needs one
    // contiguous block, so every page must follow the one before.
    uint64_t find_phys() {
        int pm = ::open("/proc/self/pagemap", O_RDONLY | O_CLOEXEC);
        if (pm < 0) throw std::runtime_error(std::string("cannot open /proc/self/pagemap: ") + std::strerror(errno));
        long page = ::sysconf(_SC_PAGESIZE);
        size_t pages = (size_ + page - 1) / page;
        uint64_t first = 0;
        for (size_t i = 0; i < pages; i++) {
            uint64_t ent = 0;
            off_t off = (off_t)(((uintptr_t)base_ / page + i) * sizeof ent);
            if (::pread(pm, &ent, sizeof ent, off) != (ssize_t)sizeof ent) { ::close(pm); throw std::runtime_error("pagemap read failed"); }
            if (!(ent >> 63)) { ::close(pm); throw std::runtime_error("dma-heap page not visible in pagemap (VM_PFNMAP on this kernel): use the default hugepage buffer"); }
            uint64_t pfn = ent & ((1ull << 55) - 1);
            if (pfn == 0) { ::close(pm); throw std::runtime_error("pagemap shows PFN 0: run as root"); }
            if (i == 0) first = pfn;
            else if (pfn != first + i) { ::close(pm); throw std::runtime_error("dma-heap buffer is not physically contiguous: use --heap reserved"); }
        }
        ::close(pm);
        return first * (uint64_t)page;
    }

    uint8_t* base_ = nullptr;
    size_t size_;
    int fd_ = -1;
    uint64_t phys_ = 0;
};

// HugeBuf: one 2 MiB hugetlb page, physically contiguous, below 4 GiB (the AXI DMA has 32-bit addresses).
// Why: the dma-heap mapping on this kernel is VM_PFNMAP, so /proc/self/pagemap cannot show its address.
// A hugetlb page is a normal mapping: pagemap shows its PFN (root only).
// Low memory: the KR260 has RAM at 0-2 GiB (zone DMA) and 32-34 GiB (zone Normal). Linux takes pages from
// Normal first. So the app maps enough temporary "surplus" hugepages to use up the free Normal memory,
// keeps the first page below 4 GiB, and unmaps all others at once. Surplus pages go back to Linux when
// they are unmapped, and when the app ends. nr_overcommit_hugepages is put back at once.
class HugeBuf : public DmaBuf {
public:
    static constexpr size_t HP = 2u << 20;
    explicit HugeBuf(size_t size) : size_(HP) {
        if (size > HP) throw std::runtime_error("hugepage buffer is 2 MiB: use --buf-size 0x200000 or less");
        long want = normal_free_pages() / 512 + 64;
        long old = rd_long("/proc/sys/vm/nr_overcommit_hugepages");
        wr_long("/proc/sys/vm/nr_overcommit_hugepages", old + want);
        size_t len = (size_t)want * HP;
        void* p = ::mmap(nullptr, len, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_HUGETLB | MAP_POPULATE, -1, 0);
        int e = errno;
        wr_long("/proc/sys/vm/nr_overcommit_hugepages", old);
        if (p == MAP_FAILED) throw std::runtime_error(std::string("hugepage mmap of ") + std::to_string(want) + " pages failed: " + std::strerror(e));
        uint8_t* b = (uint8_t*)p;
        long pick = -1, pfn0 = 0;
        for (long i = 0; i < want; i++) {
            b[(size_t)i * HP] = 0;                                  // make sure the page is present
            uint64_t ph = phys_of(b + (size_t)i * HP);
            if (ph == 0) { pfn0++; continue; }                      // pagemap gave PFN 0 (seen 2 of ~400 runs): skip the page
            if (ph + HP <= (1ull << 32)) { pick = i; phys_ = ph; break; }
        }
        if (pfn0) std::printf("DMA buffer: skipped %ld hugepage(s) with PFN 0 in pagemap\n", pfn0);
        if (pick < 0) { ::munmap(p, len); throw std::runtime_error(pfn0 == want ? "pagemap shows PFN 0 for every page: run as root"
                                                                             : "no hugepage below 4 GiB was found"); }
        base_ = b + (size_t)pick * HP;
        if (pick > 0) ::munmap(b, (size_t)pick * HP);              // give back every other page now
        size_t tail = len - (size_t)(pick + 1) * HP;
        if (tail) ::munmap(base_ + HP, tail);
        std::memset(base_, 0, HP);
        cache::flush(base_, HP);
        std::printf("DMA buffer: 2 MiB hugepage at physical 0x%llx (page %ld of %ld tried)\n",
                    (unsigned long long)phys_, pick + 1, want);
    }
    ~HugeBuf() override { if (base_) ::munmap(base_, HP); }
    HugeBuf(const HugeBuf&) = delete;
    HugeBuf& operator=(const HugeBuf&) = delete;

    uint64_t phys() const override { return phys_; }
    size_t size() const override { return size_; }
    void write_bytes(size_t off, const uint8_t* src, size_t n) override {
        std::memcpy(base_ + off, src, n);
        cache::clean(base_ + off, n);
    }
    void before_rx(size_t off, size_t n) override { cache::flush(base_ + off, n); }
    void read_bytes(size_t off, uint8_t* dst, size_t n) override {
        cache::flush(base_ + off, n);
        std::memcpy(dst, base_ + off, n);
    }

private:
    static long rd_long(const char* f) {
        FILE* fp = std::fopen(f, "r"); long v = 0;
        if (!fp || std::fscanf(fp, "%ld", &v) != 1) { if (fp) std::fclose(fp); throw std::runtime_error(std::string("cannot read ") + f); }
        std::fclose(fp); return v;
    }
    static void wr_long(const char* f, long v) {
        FILE* fp = std::fopen(f, "w");
        if (!fp) throw std::runtime_error(std::string("cannot write ") + f + " (run as root)");
        std::fprintf(fp, "%ld\n", v); std::fclose(fp);
    }
    static long normal_free_pages() {              // free 4 KiB pages in zone Normal (0 if there is none)
        FILE* fp = std::fopen("/proc/zoneinfo", "r"); if (!fp) return 0;
        char line[256]; bool in = false; long v = 0;
        while (std::fgets(line, sizeof line, fp)) {
            if (std::strstr(line, "zone")) in = std::strstr(line, "Normal") != nullptr;
            else if (in && std::sscanf(line, " nr_free_pages %ld", &v) == 1) break;
        }
        std::fclose(fp); return v;
    }
    static uint64_t phys_of(const void* va) {
        int pm = ::open("/proc/self/pagemap", O_RDONLY | O_CLOEXEC);
        if (pm < 0) throw std::runtime_error("cannot open /proc/self/pagemap");
        long page = ::sysconf(_SC_PAGESIZE);
        uint64_t ent = 0;
        ssize_t r = ::pread(pm, &ent, sizeof ent, (off_t)((uintptr_t)va / page * sizeof ent));
        ::close(pm);
        if (r != (ssize_t)sizeof ent || !(ent >> 63)) throw std::runtime_error("hugepage not present in pagemap");
        uint64_t pfn = ent & ((1ull << 55) - 1);
        return pfn * (uint64_t)page;                          // 0: PFN hidden or not usable; the caller skips it
    }
    uint8_t* base_ = nullptr;
    size_t size_;
    uint64_t phys_ = 0;
};
