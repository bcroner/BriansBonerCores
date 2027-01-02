// The store buffer and store-to-load forwarding (rtl/cpu/load_unit.sv):
//   1 forwarding  stores of all sizes to two words, each followed at once by loads
//                 that want all, some or none of their bytes. What they must see is
//                 worked out in registers
//   2 aliases     the same through two virtual addresses of one physical word
//   3 FP          data from the FP registers, which the buffer gets late
//   4 a full buffer, and runs of stores that are written together
//   5 litmus      what a store buffer may show (a load passes an older store to
//                 another word) has to happen; what it may not show must never:
//                 the same with a fence or an atomic in between, a hart that does
//                 not see its own store, stores seen out of order
#include "brv.h"

#define N NUM_HARTS
#define LINE __attribute__((aligned(64)))
#define V64(p) (*(volatile uint64_t*)(p))
static volatile uint64_t go[N][8] LINE, done[N][8] LINE, out[N][8] LINE;
static volatile uint64_t x[8] LINE, y[8] LINE, z[8] LINE;
static uint64_t res[N][8] LINE;
static uint64_t word[N][8] LINE;
static uint64_t big[N][256] LINE;
static volatile uint64_t ping[2][8][8] LINE;               // 16 lines that harts 0 and 1 write in turn
static uint64_t root[512] __attribute__((aligned(4096)));

static inline uint64_t rnd(uint64_t* s) { *s ^= *s << 13; *s ^= *s >> 7; *s ^= *s << 17; return *s; }
// the same number, but not before a division has finished
static inline uint64_t late(uint64_t v, uint64_t d) { uint64_t q; __asm__ volatile("divu %0, %1, %2" : "=r"(q) : "r"(v * d), "r"(d)); return q; }
// stores to other words, so that the next ones have to wait in the buffer
static inline __attribute__((always_inline)) void queue(volatile uint64_t* b) {
#pragma GCC unroll 48
    for (int i = 0; i < 48; ++i) b[i] = (uint64_t)i;     // two of them leave per cycle
}
static const uint64_t ones[4] = {0xFF, 0xFFFF, 0xFFFFFFFF, ~0ull};

// ---------------- 1, 2 ----------------
// Every size of store with every size of load. Words, offsets and values are random,
// and stores and loads go through p or q; but the 16 pairs are straight code: a
// mispredicted branch would give the buffer time to drain.
#define PAIR(k, S, L) __asm__ volatile(S " %1, (%2)\n " L " %0, (%3)" : "=r"(got[k]) : "r"(v[k]), "r"(t[k]), "r"(u[k]) : "memory")
#define PAIRS(k, S) PAIR(k, S, "lbu"); PAIR(k + 1, S, "lhu"); PAIR(k + 2, S, "lwu"); PAIR(k + 3, S, "ld")
static uint64_t forward(uintptr_t p, uintptr_t q, int rounds, uint64_t seed, volatile uint64_t* pads) {
    uint64_t s = seed, bad = 0, m[2] = {0, 0};
    V64(p) = 0; V64(p + 8) = 0;
    for (int r = 0; r < rounds; ++r) {
        uint64_t v[16], got[16], so[16], lo[16];
        uintptr_t t[16], u[16];
        for (int k = 0; k < 16; ++k) {
            uint64_t a = rnd(&s);
            v[k]  = rnd(&s);
            so[k] = (a & 15) & ~((1ull << (k >> 2)) - 1);
            lo[k] = ((a >> 4) & 15) & ~((1ull << (k & 3)) - 1);
            t[k]  = ((a >> 8) & 1 ? q : p) + so[k];
            u[k]  = ((a >> 9) & 1 ? q : p) + lo[k];
        }
        queue(pads);
        t[r & 15] = late(t[r & 15], 1);                   // one address comes late
        PAIRS(0, "sb"); PAIRS(4, "sh"); PAIRS(8, "sw"); PAIRS(12, "sd");
        for (int k = 0; k < 16; ++k) {
            uint64_t mask = ones[k >> 2] << (8 * (so[k] & 7)), *w = &m[so[k] >> 3];
            *w = (*w & ~mask) | ((v[k] << (8 * (so[k] & 7))) & mask);
            bad += got[k] != ((m[lo[k] >> 3] >> (8 * (lo[k] & 7))) & ones[k & 3]);
        }
    }
    __asm__ volatile("fence");
    return bad + (V64(p) != m[0]) + (V64(q + 8) != m[1]);
}
static uint64_t aliases(int h) {
    // satp: RAM at its own address and once more 1 GB higher. Loads and stores are
    // translated (MPRV, as S mode); the program itself runs on in M mode
    uint64_t bad;
    __asm__ volatile("csrw pmpaddr0, %0\n csrw pmpcfg0, %1" :: "r"(-1ull), "r"(0x1Full));
    __asm__ volatile("csrw satp, %0\n sfence.vma" :: "r"((8ull << 60) | ((uintptr_t)root >> 12)) : "memory");
    __asm__ volatile("csrc mstatus, %0\n csrs mstatus, %1" :: "r"(3ull << 11), "r"((1ull << 17) | (1ull << 11)) : "memory");
    uintptr_t p = (uintptr_t)word[h];
    bad = forward(p, p + 0x40000000ull, 150, 0xABCDEF12345ull + (uint64_t)h, big[h]);
    __asm__ volatile("csrc mstatus, %0\n csrw satp, zero\n sfence.vma" :: "r"(1ull << 17) : "memory");
    return bad;
}

// ---------------- 3 ----------------
static uint64_t fp(int h) {
    uintptr_t p = (uintptr_t)word[h];
    uint64_t bad = 0, s = 99 + (uint64_t)h;
    __asm__ volatile("csrs mstatus, %0" :: "r"(1ull << 13));
    for (int i = 0; i < 300; ++i) {
        uint64_t a = rnd(&s), b = rnd(&s), r0, r1, r2, r3;
        __asm__ volatile(
            ".option push\n .option arch, +d\n fmv.d.x fa0, %4\n fmv.d.x fa1, %5\n"
            "fsd fa0, 0(%6)\n ld %0, 0(%6)\n"             // all of it, then a part
            "lhu %1, 2(%6)\n"
            "fsd fa1, 8(%6)\n fsw fa0, 8(%6)\n ld %2, 8(%6)\n"   // bytes of two stores
            "fld fa2, 0(%6)\n fsd fa2, 16(%6)\n ld %3, 16(%6)\n .option pop\n"
            : "=&r"(r0), "=&r"(r1), "=&r"(r2), "=&r"(r3) : "r"(a), "r"(b), "r"(p) : "memory");
        bad += r0 != a || r1 != ((a >> 16) & 0xFFFF) || r2 != ((b & ~0xFFFFFFFFull) | (a & 0xFFFFFFFF)) || r3 != a;
    }
    return bad;
}

// ---------------- 4 ----------------
static uint64_t full(int h) {
    uint64_t bad = 0;
    uint64_t* b = big[h];
    for (int r = 1; r < 6; ++r) {
        for (int i = 0; i < 256; ++i) V64(b + ((i * 37) & 255)) = (uint64_t)i * r;       // a line each
        for (int i = 0; i < 256; ++i) bad += V64(b + ((i * 37) & 255)) != (uint64_t)i * r;
        for (int i = 0; i < 2048; ++i) ((volatile uint8_t*)b)[i] = (uint8_t)(i * r);     // eight to a word
        for (int i = 0; i < 2048; i += 7) bad += ((volatile uint8_t*)b)[i] != (uint8_t)(i * r);
    }
    return bad;
}

// ---------------- 5 ----------------
static void meet(int h, uint64_t r) {
    done[h][0] = r;
    if (h == 0) {
        for (int i = 1; i < N; ++i) while (done[i][0] != r) {}
        for (int i = 1; i < N; ++i) go[i][0] = r;
    } else while (go[h][0] != r) {}
}
enum { PLAIN, FENCE, AMO, OWN, KINDS };
static uint64_t litmus(int h, uint64_t* seen) {
    uint64_t bad = 0, s = (uint64_t)h * 77 + 5;
    for (int t = 0; t < 400; ++t) {
        uint64_t r = 10 + (uint64_t)t, a = 0, own = r, dummy;
        int kind = t % KINDS;
        if (h == 0) { x[0] = 0; y[0] = 0; }
        __asm__ volatile("fence");
        meet(h, 3 * r);
        (void)x[0]; (void)y[0];                           // both lines in the L1D
        meet(h, 3 * r + 1);
        for (uint64_t d = rnd(&s) & 7; d; --d) __asm__ volatile("nop");
        volatile uint64_t *w = h & 1 ? y : x, *o = h & 1 ? x : y;
        if (h < 2) {
            // Eight stores to lines the other hart wrote last go first. They take a request
            // each, and the store to x or y waits behind them in the buffer: two writes
            // per cycle alone would empty it before the other hart's load arrives.
            for (int i = 0; i < 8; ++i) ping[(h + t) & 1][i][0] = r;
            switch (kind) {
            case PLAIN: queue(big[h]); __asm__ volatile("sd %1, (%2)\n ld %0, (%3)" : "=&r"(a) : "r"(r), "r"(w), "r"(o) : "memory"); break;
            case FENCE: queue(big[h]); __asm__ volatile("sd %1, (%2)\n fence w, r\n ld %0, (%3)" : "=&r"(a) : "r"(r), "r"(w), "r"(o) : "memory"); break;
            case AMO:   queue(big[h]); __asm__ volatile("sd %2, (%3)\n amoadd.d.aqrl %1, zero, (%5)\n ld %0, (%4)"
                                         : "=&r"(a), "=&r"(dummy) : "r"(r), "r"(w), "r"(o), "r"(z + h) : "memory"); break;
            default:    queue(big[h]); __asm__ volatile("sd %2, (%3)\n ld %1, (%3)\n fence r, r\n ld %0, (%4)"
                                         : "=&r"(a), "=&r"(own) : "r"(r), "r"(w), "r"(o) : "memory");
            }
        }
        bad += own != r;
        out[h][0] = a;
        meet(h, 3 * r + 2);
        if (h == 0) {
            int both = out[0][0] != r && out[1][0] != r;  // neither saw the other's store
            if (kind == FENCE || kind == AMO) bad += (uint64_t)both;
            else seen[kind == OWN] += (uint64_t)both;
        }
    }
    return bad;
}
// one hart writes x and then y, over and over, in pieces that the buffer may join;
// the others must never find y ahead of x
static uint64_t order(int h) {
    uint64_t bad = 0;
    if (h == 0) { x[0] = 0; y[0] = 0; }
    meet(h, 5000);
    if (h == 0) {
        for (uint64_t i = 1; i <= 3000; ++i) {
            __asm__ volatile("sw %0, 0(%1)\n sw %0, 4(%1)" :: "r"(i), "r"(x) : "memory");
            y[0] = i;
            if (i % 64 == 0) __asm__ volatile("fence");
        }
        __asm__ volatile("fence");
    } else
        for (uint64_t v = 0; v < 3000;) {
            v = y[0];
            uint64_t u = x[0];
            bad += (uint32_t)(u >> 32) < v || (uint32_t)u < v;
        }
    meet(h, 5001);
    return bad;
}

int main(void) {
    int h = (int)CSRR(mhartid);
    uint64_t seen[2] = {0, 0};
    if (h == 0) {
        root[2] = root[3] = ((0x80000000ull >> 12) << 10) | 0xCF;      // 1 GB pages: D A X W R V
        __asm__ volatile("fence");
    }
    meet(h, 1);
    uintptr_t p = (uintptr_t)word[h];
    res[h][0] = forward(p, p, 150, 0x123456789ull + (uint64_t)h, big[h]);
    meet(h, 2);
    res[h][1] = aliases(h);
    res[h][2] = fp(h);
    res[h][3] = full(h);
    res[h][4] = N > 1 ? litmus(h, seen) : 0;
    res[h][5] = N > 1 ? order(h) : 0;
    __asm__ volatile("fence");
    meet(h, 6000);
    if (h) for (;;) __asm__ volatile("wfi");
    static const char* const what[6] = {"forwarding", "two addresses of one word", "FP stores", "full buffer", "litmus, forbidden results", "stores out of order"};
    uint64_t sum = 0;
    for (int k = 0; k < 6; ++k) {
        uint64_t n = 0;
        for (int i = 0; i < N; ++i) n += res[i][k];
        puts_(what[k]); puts_(": "); putu(n); puts_(" wrong\n");
        sum += n;
    }
    puts_("loads seen to pass an older store: "); putu(seen[0]); puts_(" of 100, and "); putu(seen[1]); puts_(" of 100 after reading it back\n");
    if (sum || (N > 1 && (seen[0] == 0 || seen[1] == 0))) fail(1);
    pass();
    return 0;
}
