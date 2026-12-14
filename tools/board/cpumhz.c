// cpumhz -- measure the real ARM clock: time a chain of dependent adds (1 cycle each on Cortex-A53).
// Linux's cpufreq readback on this Kria image can be wrong after clock changes; this does not trust it.
// Build (PC): aarch64-linux-gnu-gcc -O2 -static -o cpumhz cpumhz.c
#include <stdio.h>
#include <time.h>
static double now(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec + t.tv_nsec * 1e-9; }
int main(void) {
    const long iters = 20000000;                        // x 16 dependent adds = 320 M cycles
    double best = 1e9;
    for (int rep = 0; rep < 3; rep++) {                 // best of 3: ignore an interrupt
        unsigned long x = 0, n = iters;
        double t0 = now();
        __asm__ volatile(
            "1:\n"
            "add %0,%0,#1\n add %0,%0,#1\n add %0,%0,#1\n add %0,%0,#1\n"
            "add %0,%0,#1\n add %0,%0,#1\n add %0,%0,#1\n add %0,%0,#1\n"
            "add %0,%0,#1\n add %0,%0,#1\n add %0,%0,#1\n add %0,%0,#1\n"
            "add %0,%0,#1\n add %0,%0,#1\n add %0,%0,#1\n add %0,%0,#1\n"
            "subs %1,%1,#1\n b.ne 1b\n"
            : "+r"(x), "+r"(n) : : "cc");
        double dt = now() - t0;
        if (dt < best) best = dt;
    }
    printf("%.0f\n", iters * 16.0 / best / 1e6);
    return 0;
}
