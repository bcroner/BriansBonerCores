// The RZN engine against RZNAI_AGI.cpp, bit for bit.
//
// Builds the network exactly as RZNAI_AGI's instantiate() does (same seed
// mixer, same salts), twice: one copy for the C reference below (a direct
// port of perform_iann, the reward/disincentive update and the periodic
// decay), one for the engine. Then on both, compares every firing bit and
// every weight and target:
//   forward on several inputs, a reward (amt = +inc_amt), a disincentive
//   (amt = -dec_amt), and DECAYS decays at different cycles (enough that most
//   weights decay to 0 and are re-seeded), each followed by a forward.
// Network size: IN_SZ bits per input word, IN_Q words, HIDDEN_CT layers;
// HIDDEN = IN_SZ * IN_Q * 2 as in RZNAI_AGI. Defaults are small; build with
// -DIN_Q=7 -DIN_SZ=16 -DHIDDEN_CT=16 for RZNAI_AGI's own size.
#include "brv.h"
#include "agi.h"

#ifndef IN_SZ
#define IN_SZ 16
#endif
#ifndef IN_Q
#define IN_Q 2
#endif
#ifndef HIDDEN_CT
#define HIDDEN_CT 4
#endif
#ifndef DECAYS
#define DECAYS 16
#endif
#define OUT_SZ   4
#define IN_UNITS (IN_SZ * IN_Q)
#define HIDDEN   (IN_UNITS * 2)
#define SPAN     32768
#define INC_AMT  (SPAN / 512)
#define NLAYERS  (HIDDEN_CT + 1)   // input, HIDDEN_CT-1 hidden-to-hidden, output; one more for decay: hidden HIDDEN_CT-1's own weights

typedef struct { int32_t w, t; } pair_t;

// ---------------- RZNAI_AGI.cpp's seed mixer ----------------
static int32_t rzn_seed(int32_t source, int32_t slot, int32_t salt) {
    unsigned h = (unsigned)source * 374761393u + (unsigned)slot * 668265263u + (unsigned)salt * 2246822519u;
    h ^= h >> 13;
    h *= 1274126177u;
    h ^= h >> 16;
    return (int32_t)(h & 0x7FFFFFFFu);
}
static int32_t rzn_seed_weight(int32_t s, int32_t k, int32_t salt) { return rzn_seed(s, k, salt) % SPAN - SPAN / 2; }

// ---------------- the network: layer l = rows S x F (stride padded to 64 bytes) ----------------
typedef struct { uint32_t S, F, T, src, dst; int32_t base; int32_t ts, ws; uint32_t stride; } layer_t;
static layer_t L[NLAYERS + 1];
#define ROWS_MAX (IN_UNITS + HIDDEN * HIDDEN_CT + HIDDEN)
#define STRIDE_MAX ((HIDDEN / 2 * 8 + 63) / 64 * 64)
static uint8_t net_sw[ROWS_MAX * STRIDE_MAX] __attribute__((aligned(64)));
static uint8_t net_hw[ROWS_MAX * STRIDE_MAX] __attribute__((aligned(64)));
static uint64_t off_of[NLAYERS + 1];
static rzn_desc_t desc[NLAYERS + 1] __attribute__((aligned(64)));
static uint8_t fire_sw[NLAYERS + 2][HIDDEN];   // buffers: 0 input, 1.. layers' destinations

static pair_t* P(uint8_t* net, int l, uint32_t i, uint32_t k) {
    return (pair_t*)(net + off_of[l] + (uint64_t)i * L[l].stride + 8ull * k);
}

static void build(void) {
    uint64_t at = 0;
    for (int l = 0; l <= NLAYERS; ++l) {
        layer_t* y = &L[l];
        if (l == 0) {                     // input -> hidden 0
            *y = (layer_t){IN_UNITS, HIDDEN / 2, HIDDEN, 0, 1, 0, 0x11, 0x22, 0};
        } else if (l < HIDDEN_CT) {       // hidden l-1 -> hidden l
            *y = (layer_t){HIDDEN, HIDDEN / 2, HIDDEN, (uint32_t)l, (uint32_t)l + 1, (l - 1) * 7919, 0x33, 0x44, 0};
        } else if (l == HIDDEN_CT) {      // last hidden -> output
            *y = (layer_t){HIDDEN, OUT_SZ / 2, OUT_SZ, HIDDEN_CT, HIDDEN_CT + 1, 0, 0x55, 0x66, 0};
        } else {                          // hidden HIDDEN_CT-1's own weights (decayed, never used forward)
            *y = (layer_t){HIDDEN, HIDDEN / 2, HIDDEN, HIDDEN_CT, HIDDEN_CT + 1, (HIDDEN_CT - 1) * 7919, 0x33, 0x44, 0};
        }
        y->stride = (y->F * 8 + 63) / 64 * 64;
        off_of[l] = at;
        at += (uint64_t)y->S * y->stride;
        for (uint32_t i = 0; i < y->S; ++i)
            for (uint32_t k = 0; k < y->F; ++k) {
                pair_t p;
                p.w = rzn_seed_weight(y->base + (int32_t)i, (int32_t)k, y->ws);
                p.t = rzn_seed(y->base + (int32_t)i, (int32_t)k, y->ts) % (int32_t)y->T;
                *P(net_sw, l, i, k) = p;
                *P(net_hw, l, i, k) = p;
            }
        desc[l] = (rzn_desc_t){(uint64_t)(uintptr_t)(net_hw + off_of[l]), y->S, y->F, y->T, y->stride,
                               y->src, y->dst, y->base, 0, (uint32_t)y->ts, (uint32_t)y->ws, 0, 0};
    }
}

// ---------------- reference: perform_iann, reinforce, decay (RZNAI_AGI.cpp) ----------------
static void sw_forward(void) {
    static int32_t sum[HIDDEN];
    for (int l = 0; l < NLAYERS; ++l) {
        for (uint32_t t = 0; t < L[l].T; ++t) sum[t] = 0;
        for (uint32_t i = 0; i < L[l].S; ++i)
            if (fire_sw[L[l].src][i])
                for (uint32_t k = 0; k < L[l].F; ++k) {
                    pair_t* p = P(net_sw, l, i, k);
                    sum[p->t] += p->w;
                }
        for (uint32_t t = 0; t < L[l].T; ++t) fire_sw[L[l].dst][t] = sum[t] >= 0;
    }
}
static void sw_reinforce(int32_t amt) {
    for (int l = 0; l < NLAYERS; ++l)
        for (uint32_t i = 0; i < L[l].S; ++i)
            if (fire_sw[L[l].src][i])
                for (uint32_t k = 0; k < L[l].F; ++k) {
                    pair_t* p = P(net_sw, l, i, k);
                    p->w += fire_sw[L[l].dst][p->t] ? amt : -amt;
                }
}
static void sw_decay(int32_t cycle) {
    for (int l = 0; l <= NLAYERS; ++l)
        for (uint32_t i = 0; i < L[l].S; ++i)
            for (uint32_t k = 0; k < L[l].F; ++k) {
                pair_t* p = P(net_sw, l, i, k);
                p->w /= 2;
                if (p->w == 0) {
                    p->t = rzn_seed(L[l].base + (int32_t)i + cycle, (int32_t)k, L[l].ts) % (int32_t)L[l].T;
                    p->w = rzn_seed_weight(L[l].base + (int32_t)i + cycle, (int32_t)k, L[l].ws);
                }
            }
}

// ---------------- the engine ----------------
static void hw_input(void) {
    for (int w = 0; w < (IN_UNITS + 63) / 64; ++w) {
        uint64_t v = 0;
        for (int b = 0; b < 64 && w * 64 + b < IN_UNITS; ++b) v |= (uint64_t)fire_sw[0][w * 64 + b] << b;
        *RZN_FIRE(w) = v;
    }
}

static int check_fire(const char* what) {
    int bad = 0;
    for (int l = 0; l < NLAYERS; ++l) {
        *RZN_FIRESEL = L[l].dst;
        for (uint32_t w = 0; w < (L[l].T + 63) / 64; ++w) {
            uint64_t v = *RZN_FIRE(w), e = 0;
            for (uint32_t b = 0; b < 64 && w * 64 + b < L[l].T; ++b) e |= (uint64_t)fire_sw[L[l].dst][w * 64 + b] << b;
            uint64_t m = (L[l].T - w * 64 >= 64) ? ~0ull : ((1ull << (L[l].T - w * 64)) - 1);
            if ((v & m) != e) bad++;
        }
    }
    if (bad) { puts_("  firing differs: "); puts_(what); puts_("\n"); }
    return bad;
}

static int check_net(const char* what) {
    int bad = 0;
    for (int l = 0; l <= NLAYERS; ++l)
        for (uint32_t i = 0; i < L[l].S; ++i)
            for (uint32_t k = 0; k < L[l].F; ++k) {
                pair_t* a = P(net_sw, l, i, k);
                pair_t* b = P(net_hw, l, i, k);
                if (a->w != b->w || a->t != b->t) bad++;
            }
    if (bad) { puts_("  weights differ after "); puts_(what); puts_(": "); putu((uint64_t)bad); puts_("\n"); }
    return bad;
}

static uint32_t output_bits(void) {
    uint32_t o = 0;
    for (int t = 0; t < OUT_SZ; ++t) o |= (uint32_t)fire_sw[HIDDEN_CT + 1][t] << t;
    return o;
}

int main(void) {
    if (CSRR(mhartid) != 0) for (;;) __asm__ volatile("wfi");
    const uint64_t info = *AGI_INFO;
    if ((info & 0xFFFF) < HIDDEN) fail(1);
    puts_("RZN engine: network of "); putu(IN_UNITS); puts_(" input bits, ");
    putu(HIDDEN_CT); puts_(" hidden layers of "); putu(HIDDEN); puts_(" neurons\n");
    build();
    *RZN_DESC = (uint64_t)(uintptr_t)desc;
    *RZN_NLAYERS = NLAYERS;

    int bad = 0;
    uint32_t seed = 12345;
    uint64_t t_sw = 0, t_hw = 0;
    for (int round = 0; round < 3 + DECAYS; ++round) {
        // an input queue of IN_Q words
        for (int i = 0; i < IN_UNITS; ++i) { seed = seed * 1103515245u + 12345u; fire_sw[0][i] = (seed >> 16) & 1; }
        hw_input();
        uint64_t a = *MTIME;
        sw_forward();
        uint64_t b = *MTIME;
        *RZN_NLAYERS = NLAYERS;
        rzn_run(RZN_FORWARD);
        uint64_t c = *MTIME;
        t_sw += b - a; t_hw += c - b;
        bad += check_fire("forward");
        puts_("  forward "); putu((uint64_t)round); puts_(": output "); putu(output_bits());
        if (round == 0) {          // a reward
            sw_reinforce(INC_AMT); *RZN_AMT = (uint64_t)(int64_t)INC_AMT; rzn_run(RZN_REINFORCE);
            bad += check_net("reward"); puts_(", reward");
        } else if (round == 1) {   // a disincentive
            sw_reinforce(-INC_AMT); *RZN_AMT = (uint64_t)(int64_t)(-INC_AMT); rzn_run(RZN_REINFORCE);
            bad += check_net("disincentive"); puts_(", disincentive");
        } else if (round >= 2 && round < 2 + DECAYS) {   // a decay, every weight
            const int32_t cyc = 1048576 * (round - 1);
            sw_decay(cyc); *RZN_CYCLE = (uint64_t)(uint32_t)cyc; *RZN_NLAYERS = NLAYERS + 1; rzn_run(RZN_DECAY);
            bad += check_net("decay"); puts_(", decay");
        }
        puts_("\n");
    }
    puts_("forward passes: C "); putu(t_sw); puts_(" cycles, engine "); putu(t_hw); puts_(" cycles\n");
    if (bad) fail(2);
    puts_("RZN engine matches RZNAI_AGI\n");
    pass();
    return 0;
}
