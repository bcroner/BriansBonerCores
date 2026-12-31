// The whole package, driven from the CPU die (rtl/pkg/bonercores_pkg.sv):
//   1 links     every peer answers; a die's own window reads all ones
//   2 DMA       push to and pull from the AGI die's memory, partial last line,
//               with the destination cached here and there
//   3 AGI       a network is pushed to the AGI die, its engine is run from
//               here, its firmware rings back; bits and weights match C
//   4 SC        CDCL solves on the Supercompute die: SAT and UNSAT, each
//               announced by a doorbell
//   5 ARCH      random NAND programs pushed to BriansArch units; results match C
//   6 errors    DMA to a die without memory, unaligned DMA, a register that
//               does not exist
//   7 PLIC      a doorbell taken as an external interrupt
#include "brv.h"
#include "agi.h"
#include "link.h"

#define LINE __attribute__((aligned(64)))
#define AGI_RAM 0x90000000UL                 // buffers in the AGI die's memory

static int errors;
static void check(int ok, const char* what) {
    puts_(ok ? "  ok   " : "  FAIL "); puts_(what); puts_("\n");
    if (!ok) errors++;
}
static uint32_t seed = 2463534242u;
static uint32_t rnd(void) { seed ^= seed << 13; seed ^= seed >> 17; seed ^= seed << 5; return seed; }

// ---------------- 2: DMA ----------------
#define NBYTES (4096 + 40)
static uint8_t a_buf[8192] LINE, b_buf[8192] LINE;
static void test_dma(void) {
    for (int i = 0; i < 8192; ++i) { a_buf[i] = (uint8_t)rnd(); b_buf[i] = 0x5A; }
    uint64_t warm = 0;
    for (int i = 0; i < 8192; i += 8) warm += *(volatile uint64_t*)(b_buf + i);   // b is in the L1 / L3 now
    uint64_t t0 = *MTIME;
    int e = link_dma(DMA_PUSH, DIE_AGI, (uint64_t)a_buf, AGI_RAM, NBYTES);
    uint64_t t1 = *MTIME;
    e |= link_dma(DMA_PULL, DIE_AGI, AGI_RAM, (uint64_t)b_buf, NBYTES);
    uint64_t t2 = *MTIME;
    int bad = 0;
    for (int i = 0; i < NBYTES; ++i) bad += a_buf[i] != b_buf[i];
    for (int i = NBYTES; i < 8192; ++i) bad += b_buf[i] != 0x5A;                    // nothing past the end
    puts_("  "); putu(NBYTES); puts_(" bytes: push "); putu(t1 - t0); puts_(" cycles, pull "); putu(t2 - t1); puts_("\n");
    check(!e && !bad, "push and pull, partial last line, cached destination");

    // data then doorbell: the firmware must see the data (and it has the line cached the second time)
    for (int round = 0; round < 3; ++round) {
        uint64_t sum = 0;
        for (int i = 0; i < 8; ++i) { ((uint64_t*)a_buf)[i] = rnd(); sum += ((uint64_t*)a_buf)[i]; }
        e = link_dma(DMA_PUSH, DIE_AGI, (uint64_t)a_buf, AGI_RAM, 64);
        *LINK_BELL(DIE_AGI) = AGI_RAM;
        uint64_t got = link_wait_bell(DIE_AGI);
        e |= link_dma(DMA_PULL, DIE_AGI, AGI_RAM + 64, (uint64_t)b_buf, 64);
        check(!e && got == sum && *(volatile uint64_t*)b_buf == sum, "data, doorbell, answer from the AGI die's cores");
    }
}

// ---------------- 3: the RZN engine from here ----------------
#define IN 64
#define HID 128
#define OUT 64
#define FAN 16
typedef struct { int32_t w, t; } pair_t;
static pair_t net0[IN][FAN] LINE, net1[HID][FAN] LINE;
static pair_t back[HID][FAN] LINE;
static rzn_desc_t desc[2] LINE;
static uint8_t f0[IN], f1[HID], f2[OUT];
static void layer(pair_t (*n)[FAN], int S, int T, const uint8_t* in, uint8_t* out) {
    static int32_t sum[HID];
    for (int t = 0; t < T; ++t) sum[t] = 0;
    for (int i = 0; i < S; ++i) if (in[i]) for (int k = 0; k < FAN; ++k) sum[n[i][k].t] += n[i][k].w;
    for (int t = 0; t < T; ++t) out[t] = sum[t] >= 0;
}
static void reinforce(pair_t (*n)[FAN], int S, const uint8_t* in, const uint8_t* out, int amt) {
    for (int i = 0; i < S; ++i) if (in[i]) for (int k = 0; k < FAN; ++k) n[i][k].w += out[n[i][k].t] ? amt : -amt;
}
static int fire_bad(int buf, const uint8_t* f, int n) {
    int bad = 0;
    *PEER(DIE_AGI, 0x128) = (uint64_t)buf;
    for (int w = 0; w < n / 64; ++w) {
        uint64_t v = *PEER(DIE_AGI, 0x200 + 8 * w);
        for (int b = 0; b < 64; ++b) bad += ((v >> b) & 1) != f[64 * w + b];
    }
    return bad;
}
static void test_agi(void) {
    const uint64_t A0 = AGI_RAM + 0x10000, A1 = AGI_RAM + 0x20000, AD = AGI_RAM + 0x30000;
    for (int i = 0; i < IN; ++i)  for (int k = 0; k < FAN; ++k) net0[i][k] = (pair_t){(int32_t)(rnd() % 32768) - 16384, (int32_t)(rnd() % HID)};
    for (int i = 0; i < HID; ++i) for (int k = 0; k < FAN; ++k) net1[i][k] = (pair_t){(int32_t)(rnd() % 32768) - 16384, (int32_t)(rnd() % OUT)};
    desc[0] = (rzn_desc_t){A0, IN,  FAN, HID, FAN * 8, 0, 1, 0, 0, 0x11, 0x22, 0, 0};
    desc[1] = (rzn_desc_t){A1, HID, FAN, OUT, FAN * 8, 1, 2, 0, 0, 0x33, 0x44, 0, 0};
    int e = link_dma(DMA_PUSH, DIE_AGI, (uint64_t)net0, A0, sizeof net0);
    e |= link_dma(DMA_PUSH, DIE_AGI, (uint64_t)net1, A1, sizeof net1);
    e |= link_dma(DMA_PUSH, DIE_AGI, (uint64_t)desc, AD, sizeof desc);
    check(!e, "network pushed to the AGI die");
    *PEER(DIE_AGI, 0x100) = AD;
    *PEER(DIE_AGI, 0x108) = 2;
    int bad = 0;
    for (int round = 0; round < 3; ++round) {
        uint64_t v = 0;
        for (int i = 0; i < IN; ++i) { f0[i] = rnd() & 1; v |= (uint64_t)f0[i] << i; }
        *PEER(DIE_AGI, 0x200) = v;
        *PEER(DIE_AGI, 0x120) = RZN_FORWARD;
        bad += link_wait_bell(DIE_AGI) != 0xD0001;
        layer(net0, IN, HID, f0, f1);
        layer(net1, HID, OUT, f1, f2);
        bad += fire_bad(1, f1, HID) + fire_bad(2, f2, OUT);
        *PEER(DIE_AGI, 0x110) = (uint64_t)(int64_t)(round & 1 ? -64 : 64);
        *PEER(DIE_AGI, 0x120) = RZN_REINFORCE;
        bad += link_wait_bell(DIE_AGI) != 0xD0001;
        reinforce(net0, IN, f0, f1, round & 1 ? -64 : 64);
        reinforce(net1, HID, f1, f2, round & 1 ? -64 : 64);
    }
    check(!bad, "forward and reinforce on the AGI die, bit for bit, announced by doorbell");
    e = link_dma(DMA_PULL, DIE_AGI, A1, (uint64_t)back, sizeof back);
    bad = 0;
    for (int i = 0; i < HID; ++i) for (int k = 0; k < FAN; ++k) bad += back[i][k].w != net1[i][k].w || back[i][k].t != net1[i][k].t;
    check(!e && !bad, "trained weights pulled back");
}

// ---------------- 4: CDCL on the Supercompute die ----------------
static uint32_t edge12(uint32_t u, int up, uint32_t v, int vp) {
    return (u & 0xFFF) | (up ? 1u << 12 : 0) | ((v & 0xFFF) << 16) | (vp ? 1u << 28 : 0);
}
static int solve(const uint32_t* e, int n, int vars) {
    *PEER32(DIE_SC, 0x88) = 0;
    *PEER32(DIE_SC, 0x98) = 0;
    for (int i = 0; i < 16; ++i) *PEER32(DIE_SC, 0x9C) = i < n ? e[i] : 0;
    *PEER32(DIE_SC, 0x80) = (uint32_t)vars | (1u << 16);
    *PEER32(DIE_SC, 0x84) = 0;
    *PEER32(DIE_SC, 0x88) = 1;
    int bell = (int)link_wait_bell(DIE_SC);
    uint32_t st = *PEER32(DIE_SC, 0x8C);
    *PEER32(DIE_SC, 0x88) = 0;
    return (bell & 6) == (int)(st & 6) ? bell & 6 : -1;
}
static void test_sc(void) {
    *PEER32(DIE_SC, 0x00) = 1;               // out of reset
    uint32_t sat[2]   = { edge12(2, 1, 3, 1), edge12(2, 1, 3, 0) };
    uint32_t unsat[4] = { edge12(2, 1, 3, 1), edge12(2, 1, 3, 0), edge12(2, 0, 3, 1), edge12(2, 0, 3, 0) };
    check(solve(sat, 2, 3) == 2, "CDCL: satisfiable");
    *PEER32(DIE_SC, 0xA0) = 0;                // the model of variables 0..31: 2 true would contradict 3
    check(((*PEER32(DIE_SC, 0xA4) >> 2) & 1) == 0 && ((*PEER32(DIE_SC, 0xA8) >> 2) & 1) == 1, "CDCL: its model, read over the link");
    check(solve(unsat, 4, 3) == 4, "CDCL: unsatisfiable");
    check(*PEER32(DIE_SC, 0x94) == 2, "CDCL: two conflicts, as in tb_cdcl_mmio");
}

// ---------------- 5: NAND programs on BriansArch ----------------
typedef struct { uint64_t w[4]; } beat_t;
static beat_t prog[2][512] LINE;
static uint64_t res_line[8] LINE;
static uint8_t want[2][256];
static void make_prog(int u) {
    static uint8_t L[256], R[256];
    static uint16_t D[256];
    for (int g = 0; g < 256; ++g) {
        uint64_t l = ((uint64_t)rnd() << 32) | rnd(), r = ((uint64_t)rnd() << 32) | rnd();
        uint64_t wb = ((uint64_t)rnd() << 32) | rnd(), ip = ((uint64_t)rnd() << 32) | rnd();
        D[g] = (uint16_t)rnd();
        L[g] = l & 15; R[g] = r & 15;
        prog[u][g] = (beat_t){{42, l, r, wb}};                                         // pid, left, right, write-back
        prog[u][256 + g] = (beat_t){{ip, wb & ~15ull, 0xFFFF0000ull | D[g], 0}};       // branch, tag, clean | data
    }
    uint8_t* q = want[u];
    for (int g = 0; g < 128; ++g) q[g] = !(((D[g] >> L[g]) & 1) & ((D[g] >> R[g]) & 1));
    int base = 0, cnt = 128;
    while (cnt > 1) {
        for (int i = 0; i < cnt / 2; ++i) q[base + cnt + i] = !(q[base + 2 * i] & q[base + 2 * i + 1]);
        base += cnt; cnt /= 2;
    }
    q[255] = !(q[254] & ((D[255] >> R[255]) & 1));
}
static void test_arch(void) {
    uint64_t info = *PEER(DIE_ARCH, 0);
    puts_("  tile of "); putu(info & 255); puts_(" x "); putu((info >> 8) & 255); puts_(" units\n");
    const int unit[2] = { 0x01, 0x10 };                       // row 0 column 1, row 1 column 0
    for (int round = 0; round < 2; ++round) {                 // the second round reuses the units
        for (int u = 0; u < 2; ++u) {
            make_prog(u);
            check(!link_dma(DMA_PUSH, DIE_ARCH, (uint64_t)prog[u], (uint64_t)unit[u] << 14, sizeof prog[u]), "program pushed");
        }
        // one bell per result, but a second may land on the first: the valid bits say which are done
        const uint64_t need = (1ull << unit[0]) | (1ull << unit[1]);
        link_wait_bell(DIE_ARCH);
        while ((*PEER(DIE_ARCH, 8) & need) != need) {}
        for (int u = 0; u < 2; ++u) {
            int e = link_dma(DMA_PULL, DIE_ARCH, 0x1000000ull + 64ull * unit[u], (uint64_t)res_line, 64), bad = 0;
            for (int g = 0; g < 256; ++g) bad += ((res_line[g / 64] >> (g % 64)) & 1) != want[u][g];
            check(!e && !bad && (res_line[4] & 1), "256 NAND results match C");
        }
        *PEER(DIE_ARCH, 8) = need;
        check((*PEER(DIE_ARCH, 8) & need) == 0, "results released");
        *LINK_PEND = 8;
    }
}

// ---------------- 7: a doorbell as an interrupt ----------------
static volatile uint64_t irq_seen, irq_mbox;
static void __attribute__((interrupt("machine"), aligned(4))) on_irq(void) {
    volatile uint32_t* claim = (volatile uint32_t*)0x0C200004UL;
    uint32_t s = *claim;
    if (s == PLIC_LINK_SRC) {
        irq_mbox = *LINK_MBOX(DIE_AGI);
        *LINK_PEND = 0xFF;
    }
    irq_seen = s;
    *claim = s;
}
static void test_irq(void) {
    *(volatile uint32_t*)(0x0C000000UL + 4 * PLIC_LINK_SRC) = 1;
    *(volatile uint32_t*)0x0C002000UL = 1u << PLIC_LINK_SRC;
    *(volatile uint32_t*)0x0C200000UL = 0;
    CSRW(mtvec, &on_irq);
    *LINK_PEND = 0xFF;
    *LINK_IRQ_EN = 1u << DIE_AGI;
    CSRS(mie, 1 << 11);
    CSRS(mstatus, 8);
    for (int i = 0; i < 8; ++i) ((uint64_t*)a_buf)[i] = i;
    int e = link_dma(DMA_PUSH, DIE_AGI, (uint64_t)a_buf, AGI_RAM, 64);
    *LINK_BELL(DIE_AGI) = AGI_RAM;
    while (!irq_seen) {}
    CSRC(mstatus, 8);
    check(!e && irq_seen == PLIC_LINK_SRC && irq_mbox == 28, "doorbell through the PLIC");
}

int main(void) {
    if (CSRR(mhartid) != 0) for (;;) __asm__ volatile("wfi");
    puts_("package test on the CPU die\n1 links\n");
    check(*LINK_INFO == 0xE0, "die 0, links to dies 1, 2 and 3 up");
    check(link_wait_bell(DIE_AGI) == 0xA610000, "the AGI die is running");
    check((*PEER(DIE_AGI, 0) & 0xFFFF) == 256, "AGI registers");
    check(*PEER(DIE_CPU, 0) == ~0ull, "own window reads all ones");
    puts_("2 DMA\n");
    test_dma();
    puts_("3 AGI die\n");
    *PEER(DIE_AGI, 0x010) = 3;
    test_agi();
    puts_("4 Supercompute die\n");
    test_sc();
    puts_("5 BriansArch die\n");
    test_arch();
    puts_("6 errors\n");
    check(link_dma(DMA_PUSH, DIE_SC, (uint64_t)a_buf, 0x80000000UL, 256) == 1, "push to a die without memory fails");
    check(link_dma(DMA_PULL, DIE_SC, 0x80000000UL, (uint64_t)b_buf, 1024) == 1, "pull from a die without memory fails");
    check(link_dma(DMA_PUSH, DIE_AGI, (uint64_t)a_buf + 8, AGI_RAM, 64) == 1, "unaligned DMA fails");
    check(*PEER(DIE_AGI, 0x100000) == ~0ull, "a register that is not there reads all ones");
    check(!link_dma(DMA_PUSH, DIE_AGI, (uint64_t)a_buf, AGI_RAM, 64), "and the DMA engine still works");
    puts_("7 interrupt\n");
    test_irq();
    if (errors) fail((uint32_t)errors);
    puts_("package: all four dies work together\n");
    pass();
    return 0;
}
