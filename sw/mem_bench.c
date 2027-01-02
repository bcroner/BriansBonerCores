// What the private L2 and its misses in flight buy, on one core (make cpu-bench).
// Every array starts out in memory only (nothing has touched it since reset);
// each is walked twice, the second time from the L2.
#include "brv.h"

#define N (128 * 1024 / 8)
static uint64_t a[N] __attribute__((aligned(4096)));
static uint64_t b[N] __attribute__((aligned(4096)));
static uint64_t f[N] __attribute__((aligned(4096)));
static uint32_t next_[N / 8][16] __attribute__((aligned(4096)));
static uint64_t c[N] __attribute__((aligned(4096)));

static uint64_t w[N] __attribute__((aligned(4096)));

static void line(const char* w, uint64_t cold, uint64_t warm, uint64_t n) {
    puts_("  "); puts_(w); puts_(": "); putu(cold * 100 / n); puts_(" / "); putu(warm * 100 / n); puts_("\n");
}
static uint64_t sum(const uint64_t* p, int step) { uint64_t s = 0; for (int i = 0; i < N; i += step) s += p[i]; return s; }

int main(uint64_t hart) {
    if (hart) for (;;) {}
    uint64_t t0, t1, t2, s = 0;
    puts_("hundredths of a cycle per element, from memory / from the L2\n");
    t0 = *MTIME; s += sum(a, 1); t1 = *MTIME; s += sum(a, 1); t2 = *MTIME;
    line("sum of 64-bit words      ", t1 - t0, t2 - t1, N);
    t0 = *MTIME; s += sum(b, 8); t1 = *MTIME; s += sum(b, 8); t2 = *MTIME;
    line("one word per line        ", t1 - t0, t2 - t1, N / 8);
    t0 = *MTIME;
    for (int i = 0; i < N; ++i) c[i] += 3;
    t1 = *MTIME;
    for (int i = 0; i < N; ++i) c[i] += 3;
    t2 = *MTIME;
    line("read, add, write back    ", t1 - t0, t2 - t1, N);
    for (int i = 0; i < N; ++i) s += c[i] != 6;
    for (int k = 0; k < 2; ++k) {
        t0 = *MTIME; for (int i = 0; i < N; ++i) ((volatile uint64_t*)w)[i] = (uint64_t)i; __asm__ volatile("fence");
        if (k) line("write 64-bit words       ", t1, *MTIME - t0, N); else t1 = *MTIME - t0;
    }
    // four stores in each round of the loop, as an unrolled copy or a function's entry has
    for (int k = 0; k < 2; ++k) {
        volatile uint64_t* q = (volatile uint64_t*)w;
        t0 = *MTIME;
        for (int i = 0; i < N; i += 4) { q[i] = (uint64_t)i; q[i + 1] = (uint64_t)i; q[i + 2] = (uint64_t)i; q[i + 3] = (uint64_t)i; }
        __asm__ volatile("fence");
        if (k) line("write words, 4 per round ", t1, *MTIME - t0, N); else t1 = *MTIME - t0;
    }
    for (int k = 0; k < 2; ++k) {
        t0 = *MTIME; for (int i = 0; i < N; ++i) ((volatile uint8_t*)w)[i] = (uint8_t)i; __asm__ volatile("fence");
        if (k) line("write bytes              ", t1, *MTIME - t0, N); else t1 = *MTIME - t0;
    }
    // eight registers saved and restored around a little work, as a function call does
    for (int k = 0; k < 2; ++k) {
        volatile uint64_t* q = (volatile uint64_t*)w + 512 * (k + 1);
        uint64_t v = 1;
        t0 = *MTIME;
        for (int i = 0; i < 2048; ++i) { q[0] = v; q[1] = v; q[2] = v; q[3] = v; v += 1; v += q[0] ^ q[1]; v ^= q[2] ^ q[3]; }
        if (k) line("save and restore 4 words ", t1, *MTIME - t0, 2048); else t1 = *MTIME - t0;
        s += v != v;
    }
    // a counter in memory: each round needs the store of the last one
    for (int k = 0; k < 2; ++k) {
        volatile uint64_t* q = (volatile uint64_t*)w + 8 * (k + 1);
        *q = 0; t0 = *MTIME;
        for (int i = 0; i < 2048; ++i) *q = *q + 1;
        if (k) line("a counter in memory      ", t1, *MTIME - t0, 2048); else t1 = *MTIME - t0;
        s += *q != 2048;
    }
    // random order: the index is computed, not loaded, so it is known early
    t0 = *MTIME;
    for (uint32_t i = 0, k = 1; i < 2048; ++i) { k = k * 1103515245u + 12345u; s += ((volatile uint64_t*)f)[(k >> 8) % N]; }
    t1 = *MTIME;
    for (uint32_t i = 0, k = 1; i < 2048; ++i) { k = k * 1103515245u + 12345u; s += ((volatile uint64_t*)f)[(k >> 8) % N]; }
    t2 = *MTIME;
    line("random reads             ", t1 - t0, t2 - t1, 2048);
    // each load needs the last one: nothing can overlap (written first, so from the L3)
    for (uint32_t i = 0; i < N / 8; ++i) next_[(i * 677) % (N / 8)][0] = ((i + 1) * 677) % (N / 8);
    s += sum(a, 1); s += sum(b, 1);
    uint32_t p = 0;
    t0 = *MTIME; for (int i = 0; i < 2048; ++i) p = *(volatile uint32_t*)next_[p]; t1 = *MTIME;
    p = 0;       for (int i = 0; i < 2048; ++i) p = *(volatile uint32_t*)next_[p]; t2 = *MTIME;
    line("pointer chase (from L3)  ", t1 - t0, t2 - t1, 2048);
    if (s != 0 || p != 0) { puts_("wrong sum\n"); fail(1); }
    pass();
    return 0;
}
