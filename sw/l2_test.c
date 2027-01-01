// Private L2s: speed for one hart, memory order for all.
//
//   1. hart 0 alone: a stream (every word of 32 KB), a sparse walk (one load
//      per line) and a pointer chase (each load needs the last), first from
//      memory, then again from the L2
//   2. message order: the writer raises every word of LINES lines to r, then a
//      flag to r, without waiting for anybody. The readers read the flag, then
//      the lines, over and over: no word may be older than the flag. Their
//      loads of the lines are fetched ahead of the flag's load, so any stale
//      prefetch that was used would show here
//   3. every hart rewrites its own words of shared lines and reads them back
#include "brv.h"

#define KB32 (32 * 1024 / 8)
#define LINES 24
#define ROUNDS 150

static uint64_t big[2 * KB32] __attribute__((aligned(4096)));
static void* chain[KB32] __attribute__((aligned(4096)));
static volatile uint64_t data[LINES][8] __attribute__((aligned(64)));
static volatile uint64_t flag __attribute__((aligned(64)));
static volatile uint64_t arrive[NUM_HARTS][8] __attribute__((aligned(64)));
static volatile uint64_t go __attribute__((aligned(64)));
static volatile uint64_t bad[NUM_HARTS][8] __attribute__((aligned(64)));
static volatile uint64_t seen[NUM_HARTS][8] __attribute__((aligned(64)));

static void barrier(uint64_t h, uint64_t p) {
    arrive[h][0] = p;
    if (h == 0) { for (int i = 0; i < NUM_HARTS; ++i) while (arrive[i][0] != p) {} go = p; }
    else while (go != p) {}
}

static uint64_t stream(const uint64_t* a, int n, int step) {
    uint64_t s = 0;
    for (int i = 0; i < n; i += step) s += a[i];
    return s;
}
static void report(const char* w, uint64_t cold, uint64_t warm, uint64_t n) {
    puts_("  "); puts_(w); puts_(": from memory "); putu(cold * 10 / n); puts_(" tenths of a cycle per load, again ");
    putu(warm * 10 / n); puts_("\n");
}

int main(uint64_t hart) {
    if (hart == 0) {
        uint64_t want = 0, s0, s1, t0, t1, t2;
        for (int i = 0; i < 2 * KB32; ++i) { big[i] = (uint64_t)i * 7 + 1; if (i < KB32) want += big[i]; }
        t0 = *MTIME; s0 = stream(big, KB32, 1); t1 = *MTIME; s1 = stream(big, KB32, 1); t2 = *MTIME;
        report("stream", t1 - t0, t2 - t1, KB32);
        if (s0 != want || s1 != want) bad[0][0]++;
        t0 = *MTIME; s0 = stream(big + KB32, KB32, 8); t1 = *MTIME; s1 = stream(big + KB32, KB32, 8); t2 = *MTIME;
        report("one per line", t1 - t0, t2 - t1, KB32 / 8);
        if (s0 != s1) bad[0][0]++;
        // a chain through every line of 32 KB, 37 lines at a time
        for (int i = 0; i < 512; ++i) chain[((i * 37) & 511) * 8] = &chain[(((i + 1) * 37) & 511) * 8];
        t0 = *MTIME; void** p = (void**)chain[0]; for (int i = 0; i < 511; ++i) p = (void**)*p;
        t1 = *MTIME; if (p != (void**)&chain[0]) bad[0][0]++;
        p = (void**)chain[0]; for (int i = 0; i < 511; ++i) p = (void**)*p;
        t2 = *MTIME; if (p != (void**)&chain[0]) bad[0][0]++;
        report("pointer chase", t1 - t0, t2 - t1, 512);
    }
    barrier(hart, 1);

    if (hart == 0) {
        for (uint64_t r = 1; r <= ROUNDS; ++r) {
            for (int l = 0; l < LINES; ++l) for (int w = 0; w < 8; w += 3) data[l][w] = r;
            __asm__ volatile("fence");
            flag = r;
        }
    } else {
        uint64_t f, last = 0, n = 0;
        do {
            f = flag;
            __asm__ volatile("fence r,r");
            for (int l = 0; l < LINES; ++l)
                if (data[l][0] < f || data[l][3] < f || data[l][6] < f) bad[hart][0]++;
            if (f < last) bad[hart][0]++;
            if (f != last) n++;
            last = f;
        } while (f != ROUNDS);
        seen[hart][0] = n;
    }
    barrier(hart, 2);

    if (hart < 8)
        for (uint64_t r = 0; r < 60; ++r)
            for (int l = 0; l < LINES; ++l) {
                data[l][hart] = (hart << 32) | (r * LINES + l);
                const int k = (l * 5 + (int)r) % LINES;            // written this round (k <= l) or last
                const uint64_t v = data[k][hart];
                if ((k <= l || r) && v != ((hart << 32) | ((k <= l ? r : r - 1) * LINES + k))) bad[hart][0]++;
            }
    barrier(hart, 3);
    if (hart) for (;;) {}

    uint64_t b = 0, n = 0;
    for (int h = 0; h < NUM_HARTS; ++h) { b += bad[h][0]; n += seen[h][0]; }
    puts_("L2 on "); putu(NUM_HARTS); puts_(" harts: "); putu(n); puts_(" flag values seen, "); putu(b); puts_(" errors\n");
    if (b || !n) fail(1);
    pass();
}
