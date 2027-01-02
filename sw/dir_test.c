// The coherence directory (rtl/cpu_die/coh_dir.sv, cpu_xbar.sv): a core is told
// about a store only if the directory knows that it may hold the line.
//   1 readers   hart 0 writes a round number to 64 lines and then to a flag; the
//               others read the flag and then a line, which may never be behind
//               the flag. A copy that was not invalidated shows up here
//   2 forwarded a load that has its value from this hart's own store, to a line
//               the hart does not hold, while another hart writes the line and
//               then a flag. Seeing the flag and still the own value, although
//               the other store was the later one, is forbidden
//   3 private   every hart fills an array of its own at the same time: it owns
//               those lines and writes them in its own L2, so the stores of
//               different harts do not wait for each other. The array is larger
//               than the L2: owned lines are written back to make room
//   4 migrate   the harts take turns to check and rewrite a block of 64 lines,
//               while the others read it: every line changes its owner again
//               and again, and is recalled while it is being written
#include "brv.h"

#define N NUM_HARTS
#define LINE __attribute__((aligned(64)))
#define V64(p) (*(volatile uint64_t*)(p))
static volatile uint64_t go[N][8] LINE, done[N][8] LINE, out[N][8] LINE;
static volatile uint64_t tab[64][8] LINE, flag[8] LINE, y[8] LINE;
static volatile uint64_t pool[32][8] LINE;
static uint64_t res[N][8] LINE;
static uint64_t priv[N][4096] LINE;
static volatile uint64_t blk[64][8] LINE, mdone[8] LINE;

static inline uint64_t rnd(uint64_t* s) { *s ^= *s << 13; *s ^= *s >> 7; *s ^= *s << 17; return *s; }
static void meet(int h, uint64_t r) {
    done[h][0] = r;
    if (h == 0) {
        for (int i = 1; i < N; ++i) while (done[i][0] != r) {}
        for (int i = 1; i < N; ++i) go[i][0] = r;
    } else while (go[h][0] != r) {}
}

// ---------------- 1 ----------------
#define ROUNDS 40
static uint64_t readers(int h) {
    uint64_t bad = 0, s = 1234567 + (uint64_t)h;
    if (h == 0) {
        for (uint64_t r = 1; r <= ROUNDS; ++r) {
            for (int i = 0; i < 64; ++i) tab[i][0] = r;
            flag[0] = r;
        }
        return 0;
    }
    for (uint64_t f = 0; f < ROUNDS;) {
        uint64_t i = rnd(&s) & 63;
        f = flag[0];
        uint64_t v = tab[i][0];
        bad += v < f;
    }
    for (int i = 0; i < 64; ++i) bad += tab[i][0] != ROUNDS;
    return bad;
}

// ---------------- 2 ----------------
static uint64_t forwarded(int h, uint64_t* seen) {
    uint64_t bad = 0, s = 99 + (uint64_t)h;
    for (uint64_t r = 1; r <= 300; ++r) {
        uintptr_t l = (uintptr_t)pool[r & 7];        // few lines: they stay known as contended
        uint64_t a = 2 * r + 1, b = 2 * r, r1 = 0, r2 = 0;
        if (h == 0) y[0] = 0;
        __asm__ volatile("fence");
        meet(h, 100 + 2 * r);
        if (h == 0)
            __asm__ volatile(
                "sd %[a], (%[l])\n"                       // written at once: nothing older is slow
                "mul t0, %[y], %[d]\n divu t0, t0, %[d]\n"
                "mul t0, t0, %[d]\n divu t0, t0, %[d]\n"
                "mul t0, t0, %[d]\n divu t0, t0, %[d]\n"  // the flag's address comes late
                "ld %[r1], (t0)\n"
                "ld %[r2], (%[l])\n"                      // from the store, long before
                : [r1] "=&r"(r1), [r2] "=&r"(r2) : [a] "r"(a), [l] "r"(l), [y] "r"(y), [d] "r"(a | 0x10001) : "t0", "memory");
        else if (h == 1) {
            for (uint64_t d = rnd(&s) & 127; d; --d) __asm__ volatile("nop");
            __asm__ volatile("sd %0, (%1)\n sd %2, (%3)" :: "r"(b), "r"(l), "r"(1ull), "r"(y) : "memory");
        }
        out[h][0] = r1; out[h][1] = r2;
        __asm__ volatile("fence");
        meet(h, 101 + 2 * r);
        if (h == 1) {                                     // this hart's store was the later one
            uint64_t last = V64(l) == b && out[0][0] == 1;
            *seen += last;
            bad += last && out[0][1] == a;
        }
    }
    return bad;
}

// ---------------- 3 ----------------
static uint64_t private_(int h, uint64_t* cycles) {
    uint64_t bad = 0, t0;
    for (int i = 0; i < 1024; ++i) ((volatile uint64_t*)priv[h])[i] = 0;      // into the L3 first
    __asm__ volatile("fence");
    meet(h, 2000);
    t0 = *MTIME;
    for (int k = 1; k <= 4; ++k)
        for (int j = 0; j < 1024; ++j) {                  // each hart starts at another line
            int i = (j + 8 * h) & 1023;
            ((volatile uint64_t*)priv[h])[i] = (uint64_t)(i + k + h);
        }
    __asm__ volatile("fence");
    meet(h, 2001);
    *cycles = *MTIME - t0;
    for (int i = 0; i < 1024; ++i) bad += priv[h][i] != (uint64_t)(i + 4 + h);
    // more than the L2 holds
    for (int k = 1; k <= 2; ++k) {
        for (int i = 0; i < 4096; ++i) priv[h][i] = (uint64_t)i * 3 + (uint64_t)(h + k);
        for (int i = 0; i < 4096; ++i) bad += priv[h][i] != (uint64_t)i * 3 + (uint64_t)(h + k);
    }
    return bad;
}

// ---------------- 4 ----------------
static uint64_t migrate(int h) {
    uint64_t bad = 0, s = 4242 + (uint64_t)h;
    volatile uint64_t* b = (volatile uint64_t*)blk;
    if (h == 0) for (int i = 0; i < 512; ++i) b[i] = (uint64_t)i;
    __asm__ volatile("fence");
    for (uint64_t r = 1; r <= 3 * N; ++r) {
        meet(h, 4000 + 2 * r);
        if ((int)(r % N) == h) {
            for (int i = 0; i < 512; ++i) bad += b[i] != (((r - 1) << 16) | (uint64_t)i);
            for (int i = 0; i < 512; ++i) b[i] = (r << 16) | (uint64_t)i;
            mdone[0] = r;
        } else
            while (mdone[0] != r) {
                uint64_t i = rnd(&s) & 511, v = b[i];
                bad += (v & 0xFFFF) != i || ((v >> 16) != r && (v >> 16) != r - 1);
            }
        __asm__ volatile("fence");
        meet(h, 4001 + 2 * r);
    }
    return bad;
}

int main(void) {
    int h = (int)CSRR(mhartid);
    uint64_t seen = 0, cycles = 0;
    meet(h, 1);
    res[h][0] = N > 1 ? readers(h) : 0;
    meet(h, 2);
    res[h][1] = N > 1 ? forwarded(h, &seen) : 0;
    res[h][3] = seen;
    res[h][2] = private_(h, &cycles);
    res[h][4] = N > 1 ? migrate(h) : 0;
    __asm__ volatile("fence");
    meet(h, 3000);
    if (h) for (;;) __asm__ volatile("wfi");
    static const char* const what[5] = {"a line behind the flag", "an own value that was overwritten", "private arrays", "", "a block that changes its owner"};
    uint64_t sum = 0;
    for (int k = 0; k < 5; ++k) {
        uint64_t n = 0;
        if (k == 3) continue;
        for (int i = 0; i < N; ++i) n += res[i][k];
        puts_(what[k]); puts_(": "); putu(n); puts_(" wrong\n");
        sum += n;
    }
    seen = N > 1 ? res[1][3] : 1;
    puts_("rounds in which the other hart's store came between: "); putu(seen); puts_(" of 300\n");
    puts_("stores by "); putu(N); puts_(" harts at once: "); putu(N * 4096ull * 100 / cycles); puts_(" per 100 cycles\n");
    if (sum || seen == 0) fail(1);
    pass();
    return 0;
}
