// Atomics on every hart of the CPU die.
//   1. AMOADD.D on one counter, ITERS times per hart
//   2. a spinlock made of LR.D / SC.D around a plain read-modify-write
//   3. a test-and-set lock (AMOSWAP.W) around a plain read-modify-write
//   4. AMOADD.W on the low and the high word of one doubleword
//   5. AMOOR.D sets one bit per hart; AMOMAX.D / AMOMINU.D keep the extremes
#include "brv.h"

#define ITERS 40

static volatile uint64_t arrive[NUM_HARTS][8] __attribute__((aligned(64)));
static volatile uint64_t release_ __attribute__((aligned(64)));
static void barrier(uint64_t hart, uint64_t phase) {
    arrive[hart][0] = phase;
    if (hart == 0) {
        for (int h = 0; h < NUM_HARTS; ++h) while (arrive[h][0] != phase) {}
        release_ = phase;
    } else while (release_ != phase) {}
}

static volatile uint64_t counter, lr_lock, lr_count, bits, maxv, minv;
static volatile uint32_t ts_lock;
static volatile uint64_t ts_count;
static volatile uint64_t pair __attribute__((aligned(8)));   // two 32-bit counters

static inline uint64_t amoadd_d(volatile uint64_t *p, uint64_t v) {
    uint64_t r; __asm__ volatile("amoadd.d %0, %2, (%1)" : "=r"(r) : "r"(p), "r"(v) : "memory"); return r;
}
static inline uint32_t amoadd_w(volatile void *p, uint32_t v) {
    uint32_t r; __asm__ volatile("amoadd.w %0, %2, (%1)" : "=r"(r) : "r"(p), "r"(v) : "memory"); return r;
}
static inline uint32_t amoswap_w(volatile uint32_t *p, uint32_t v) {
    uint32_t r; __asm__ volatile("amoswap.w.aq %0, %2, (%1)" : "=r"(r) : "r"(p), "r"(v) : "memory"); return r;
}
static inline void amoor_d(volatile uint64_t *p, uint64_t v) {
    __asm__ volatile("amoor.d zero, %1, (%0)" :: "r"(p), "r"(v) : "memory");
}
static inline void amomax_d(volatile uint64_t *p, uint64_t v) {
    __asm__ volatile("amomax.d zero, %1, (%0)" :: "r"(p), "r"(v) : "memory");
}
static inline void amominu_d(volatile uint64_t *p, uint64_t v) {
    __asm__ volatile("amominu.d zero, %1, (%0)" :: "r"(p), "r"(v) : "memory");
}
static void lr_acquire(volatile uint64_t *l) {
    uint64_t t, fail;
    do {
        __asm__ volatile("1: lr.d.aq %0, (%2)\n bnez %0, 1b\n sc.d %1, %3, (%2)"
                         : "=&r"(t), "=&r"(fail) : "r"(l), "r"(1ull) : "memory");
    } while (fail);
}

int main(uint64_t hart) {
    if (hart == 0) { minv = ~0ull; maxv = 0; }
    barrier(hart, 1);

    barrier(hart, 11); if (hart == 0) { puts_("phase 1\n"); }
    for (int i = 0; i < ITERS; ++i) amoadd_d(&counter, 1);

    barrier(hart, 12); if (hart == 0) { puts_("phase 2\n"); }
    for (int i = 0; i < ITERS; ++i) {
        lr_acquire(&lr_lock);
        lr_count = lr_count + 1;                 // plain load and store under the lock
        __asm__ volatile("fence" ::: "memory");
        lr_lock = 0;
    }

    barrier(hart, 13); if (hart == 0) { puts_("phase 3\n"); }
    for (int i = 0; i < ITERS; ++i) {
        while (amoswap_w(&ts_lock, 1) != 0) {}
        ts_count = ts_count + 1;
        __asm__ volatile("fence" ::: "memory");
        ts_lock = 0;
    }

    barrier(hart, 14); if (hart == 0) { puts_("phase 4\n"); }
    for (int i = 0; i < ITERS; ++i) {
        amoadd_w((volatile uint8_t *)&pair, 1);
        amoadd_w((volatile uint8_t *)&pair + 4, 2);
    }

    amoor_d(&bits, 1ull << hart);
    amomax_d(&maxv, 1000 + hart);
    amominu_d(&minv, 1000 + hart);
    barrier(hart, 2);

    if (hart != 0) for (;;) {}
    const uint64_t n = (uint64_t)NUM_HARTS * ITERS;
    puts_("atomics on "); putu(NUM_HARTS); puts_(" harts: amoadd "); putu(counter);
    puts_(", lr/sc lock "); putu(lr_count); puts_(", amoswap lock "); putu(ts_count);
    puts_(", words "); putu((uint32_t)pair); puts_("/"); putu(pair >> 32);
    puts_(" (expect "); putu(n); puts_(" each, words "); putu(n); puts_("/"); putu(2 * n);
    puts_(")\n");
    if (counter != n || lr_count != n || ts_count != n || (uint32_t)pair != n || (pair >> 32) != 2 * n ||
        bits != (NUM_HARTS == 64 ? ~0ull : (1ull << NUM_HARTS) - 1) || maxv != 1000 + NUM_HARTS - 1 ||
        minv != 1000)
        fail(1);
    pass();
}
