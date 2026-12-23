// Coherence stress test for the CPU die: every hart, plain loads and stores
// only (the cores have no atomics), through write-through L1Ds that are kept
// coherent by the die's store broadcast.
//
//   1. token ring: the harts take turns, in hart order, ROUNDS times each;
//      each turn logs its hart number at log[turn] and passes the token
//   2. false sharing: every hart increments its own byte of the same lines
//      ITERS times while the others write the neighbouring bytes
//   3. message passing: every hart sends ROUNDS 16-word messages to the next
//      hart (data, then flag; the receiver checks the data, then acks)
// Phases are separated by a barrier built from per-hart flags.
#include "brv.h"

#define ROUNDS 24
#define ITERS  64
#define WORDS  16

static volatile uint64_t arrive[NUM_HARTS][8] __attribute__((aligned(64)));   // one line each
static volatile uint64_t release_ __attribute__((aligned(64)));

static void barrier(uint64_t hart, uint64_t phase) {
    arrive[hart][0] = phase;
    if (hart == 0) {
        for (int h = 0; h < NUM_HARTS; ++h) while (arrive[h][0] != phase) {}
        release_ = phase;
    } else {
        while (release_ != phase) {}
    }
}

static volatile uint64_t turn __attribute__((aligned(64)));
static volatile uint8_t  logh[NUM_HARTS * ROUNDS];
static volatile uint8_t  bytes[4][64] __attribute__((aligned(64)));
static volatile uint64_t msg[NUM_HARTS][WORDS] __attribute__((aligned(64)));
static volatile uint64_t flag[NUM_HARTS][8] __attribute__((aligned(64)));
static volatile uint64_t ack[NUM_HARTS][8] __attribute__((aligned(64)));
static volatile uint64_t errors[NUM_HARTS][8] __attribute__((aligned(64)));

static uint64_t word(uint64_t from, uint64_t round, uint64_t i) {
    return (from << 48) ^ (round << 32) ^ (i * 0x9E3779B97F4A7C15ull);
}

int main(uint64_t hart) {
    const uint64_t t0 = *MTIME;
    barrier(hart, 1);

    // 1. token ring
    for (int r = 0; r < ROUNDS; ++r) {
        const uint64_t mine = (uint64_t)r * NUM_HARTS + hart;
        while (turn != mine) {}
        logh[mine] = (uint8_t)hart;
        turn = mine + 1;
    }
    barrier(hart, 2);
    if (hart == 0) {
        if (turn != (uint64_t)NUM_HARTS * ROUNDS) errors[0][0]++;
        for (int i = 0; i < NUM_HARTS * ROUNDS; ++i)
            if (logh[i] != i % NUM_HARTS) errors[0][0]++;
    }
    barrier(hart, 3);

    // 2. false sharing: hart h owns byte h (and h + 32, ...) of every line
    for (int i = 0; i < ITERS; ++i)
        for (int l = 0; l < 4; ++l)
            for (int b = (int)hart; b < 64; b += NUM_HARTS) bytes[l][b] = (uint8_t)(bytes[l][b] + 1);
    barrier(hart, 4);
    if (hart == 0)
        for (int l = 0; l < 4; ++l)
            for (int b = 0; b < 64; ++b)
                if (bytes[l][b] != ITERS) errors[0][1]++;
    barrier(hart, 5);

    // 3. message passing to the next hart
    const uint64_t to = (hart + 1) % NUM_HARTS, from = (hart + NUM_HARTS - 1) % NUM_HARTS;
    for (uint64_t r = 1; r <= ROUNDS; ++r) {
        for (uint64_t i = 0; i < WORDS; ++i) msg[hart][i] = word(hart, r, i);
        flag[hart][0] = r;
        while (flag[from][0] != r) {}
        for (uint64_t i = 0; i < WORDS; ++i)
            if (msg[from][i] != word(from, r, i)) errors[hart][2]++;
        ack[from][0] = r;
        while (ack[hart][0] != r) {}
    }
    (void)to;
    barrier(hart, 6);

    if (hart != 0) for (;;) {}
    uint64_t e[3] = {0, 0, 0};
    for (int h = 0; h < NUM_HARTS; ++h)
        for (int k = 0; k < 3; ++k) e[k] += errors[h][k];
    puts_("coherence on "); putu(NUM_HARTS); puts_(" harts: token ring "); putu(NUM_HARTS * ROUNDS);
    puts_(" turns, "); putu(e[0]); puts_(" errors; false sharing "); putu(e[1]);
    puts_(" errors; messages "); putu(NUM_HARTS * ROUNDS); puts_(" x "); putu(WORDS); puts_(" words, ");
    putu(e[2]); puts_(" errors; "); putu(*MTIME - t0); puts_(" cycles\n");
    if (e[0] || e[1] || e[2]) fail(1);
    pass();
}
