// Loads that run out of order (rtl/cpu/load_unit.sv), checked where they can go wrong:
//   1 one core   stores and loads of all sizes that overlap at random in a few
//                lines, with addresses that come late (from a division), so that
//                loads pass stores they should have waited for. Every value is
//                compared with a copy kept in registers' order by the program
//   2 litmus     message passing, store buffering, two reads of one word, and
//                reads of independent writes. Loads and stores each keep their
//                order with no fences; only store buffering needs one (a load may
//                pass an older store that waits in the store buffer: store_test.c).
//                The results that need another reordering must never be seen
//   3 a lock     a counter that all harts increment under an LR/SC lock with
//                acquire and release, next to data that must follow it
#include "brv.h"

#define N NUM_HARTS
#define LINE __attribute__((aligned(64)))
static volatile uint64_t go[N][8] LINE, done[N][8] LINE;
static volatile uint64_t x[8] LINE, y[8] LINE, pad[64] LINE;
static uint64_t errs[N][8] LINE;
static uint8_t area[4][512] LINE;

static inline uint64_t rnd(uint64_t* s) { *s ^= *s << 13; *s ^= *s >> 7; *s ^= *s << 17; return *s; }
// the same number, but not before a division has finished
static inline uint64_t late(uint64_t v, uint64_t d) { uint64_t q; __asm__ volatile("divu %0, %1, %2" : "=r"(q) : "r"(v * d), "r"(d)); return q; }

// ---------------- 1 ----------------
static uint64_t alias(int h) {
    static uint8_t ref[4][64] LINE;                       // written with bytes only, read with fences around
    uint8_t* a = area[h & 3];
    uint64_t s = 0x9E3779B97F4A7C15ull * (uint64_t)(h + 1), bad = 0;
    if (h > 3) return 0;
    for (int i = 0; i < 64; ++i) a[i] = ref[h][i] = (uint8_t)i;
    for (int r = 0; r < 1500; ++r) {
        uint64_t q = rnd(&s), v = rnd(&s);
        int sz = q & 3, n = 1 << sz, o = (int)((q >> 2) & 63) & ~(n - 1);
        uint8_t* p = a + (q & 0x10000 ? late((uint64_t)o, 3) : (uint64_t)o);
        switch (sz) {                                     // the store, then four loads that may pass it
        case 0: *(volatile uint8_t*)p = (uint8_t)v; break;
        case 1: *(volatile uint16_t*)p = (uint16_t)v; break;
        case 2: *(volatile uint32_t*)p = (uint32_t)v; break;
        default: *(volatile uint64_t*)p = v;
        }
        uint64_t l0 = *(volatile uint64_t*)(a + (o & 56));
        uint32_t l1 = *(volatile uint32_t*)(a + (o & 60));
        uint16_t l2 = *(volatile uint16_t*)(a + ((q >> 20) & 62));
        uint8_t  l3 = *(volatile uint8_t*)(a + ((q >> 28) & 63));
        __asm__ volatile("fence");
        for (int i = 0; i < n; ++i) ((volatile uint8_t*)ref[h])[o + i] = (uint8_t)(v >> (8 * i));
        uint64_t w0 = 0, w1 = 0;
        for (int i = 7; i >= 0; --i) w0 = w0 << 8 | ref[h][(o & 56) + i];
        for (int i = 3; i >= 0; --i) w1 = w1 << 8 | ref[h][(o & 60) + i];
        uint32_t o2 = (q >> 20) & 62;
        bad += l0 != w0 || l1 != (uint32_t)w1 || l2 != (ref[h][o2] | ref[h][o2 + 1] << 8) || l3 != ref[h][(q >> 28) & 63];
    }
    // a store and a load through the same pointer, over and over: the load learns to wait
    volatile uint64_t* c = (volatile uint64_t*)(a + 256);
    *c = 0;
    for (uint64_t i = 0; i < 500; ++i) { volatile uint64_t* p = c + late(0, 7); *p = *p + 1; bad += *c != i + 1; }
    return bad;
}

// ---------------- 2 ----------------
// all harts start a round together
static void meet(int h, uint64_t r) {
    done[h][0] = r;
    if (h == 0) {
        for (int i = 1; i < N; ++i) while (done[i][0] != r) {}
        for (int i = 1; i < N; ++i) go[i][0] = r;
    } else while (go[h][0] != r) {}
}
static volatile uint64_t out[N][8] LINE;
static uint64_t litmus(int h, uint64_t* round) {
    uint64_t bad = 0, s = (uint64_t)h * 77 + 5;
    for (int t = 0; t < 400; ++t) {
        uint64_t r = ++*round;
        // h0 writes x then y; h1 reads y then x (y's address comes late, x's early)
        if (h == 0) { x[0] = 0; y[0] = 0; }
        (void)x[0]; (void)y[0];                           // both lines in the L1D
        meet(h, 3 * r);
        for (uint64_t d = rnd(&s) & 31; d; --d) __asm__ volatile("nop");
        uint64_t a = 0, b = 0;
        switch (t % 4) {
        case 0:                                           // message passing
            if (h == 0) { x[0] = r; y[0] = r; }
            else { a = *(y + late(0, 3)); b = x[0]; bad += a == r && b != r; }
            break;
        case 1:                                           // store buffering
            if (h == 0)      { x[0] = r; __asm__ volatile("fence"); out[0][0] = y[0]; }
            else if (h == 1) { y[0] = r; __asm__ volatile("fence"); out[1][0] = x[0]; }
            break;
        case 2:                                           // two reads of one word: never new, then old
            if (h == 0) { x[0] = r; }
            else { a = *(x + late(0, 3)); b = x[0]; bad += a == r && b != r; }
            break;
        default:                                          // two writers; two readers must agree on the order
            if (h == 0) x[0] = r;
            else if (h == 1) y[0] = r;
            else if (h == 2) { a = *(x + late(0, 3)); b = y[0]; out[2][0] = a == r && b != r; }
            else if (h == 3) { a = *(y + late(0, 3)); b = x[0]; out[3][0] = a == r && b != r; }
        }
        meet(h, 3 * r + 1);
        if (h == 0 && t % 4 == 1) bad += out[0][0] != r && out[1][0] != r;
        if (h == 0 && t % 4 == 3) bad += out[2][0] && out[3][0];
        meet(h, 3 * r + 2);
    }
    return bad;
}

// ---------------- 3 ----------------
static volatile uint32_t lock LINE;
static volatile uint64_t cnt LINE, twin LINE;
static uint64_t locked(int h) {
    uint64_t bad = 0;
    (void)h;
    for (int i = 0; i < 60; ++i) {
        uint32_t t;
        __asm__ volatile("1: lr.w.aq %0, (%1)\n bnez %0, 1b\n li %0, 1\n sc.w.rl %0, %0, (%1)\n bnez %0, 1b" : "=&r"(t) : "r"(&lock) : "memory");
        uint64_t c = cnt;
        bad += twin != 3 * c;
        cnt = c + 1;
        twin = 3 * (c + 1);
        __asm__ volatile("fence rw, w\n sw zero, (%0)" :: "r"(&lock) : "memory");
    }
    return bad;
}

int main(void) {
    int h = (int)CSRR(mhartid);
    uint64_t round = 0;
    uint64_t t0 = *MTIME;
    uint64_t e1 = alias(h);
    meet(h, 1000000);
    uint64_t t1 = *MTIME;
    uint64_t e2 = N >= 4 ? litmus(h, &round) : 0;
    meet(h, 2000000);
    uint64_t e3 = locked(h);
    errs[h][0] = e1; errs[h][1] = e2; errs[h][2] = e3;
    meet(h, 3000000);
    if (h) for (;;) __asm__ volatile("wfi");
    uint64_t s[3] = {0, 0, 0};
    for (int i = 0; i < N; ++i) for (int k = 0; k < 3; ++k) s[k] += errs[i][k];
    puts_("loads that pass stores: "); putu(s[0]); puts_(" wrong values ("); putu(t1 - t0); puts_(" cycles)\n");
    puts_("litmus tests: "); putu(s[1]); puts_(" forbidden results\n");
    puts_("lock: count "); putu(cnt); puts_(", "); putu(s[2]); puts_(" torn\n");
    if (s[0] || s[1] || s[2] || cnt != 60 * N) fail(1);
    pass();
    return 0;
}
