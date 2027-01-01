// The whole package, driven from the CPU die (rtl/pkg/bonercores_pkg.sv):
//   1 links     every peer answers; a die's own window reads all ones
//   2 DMA       push to and pull from the AGI die's memory, partial last line,
//               with the destination cached here and there
//   3 access    memory that is not open: refused both ways, reported to the
//               owner, unchanged; a region open for reading only
//   4 AGI       a network is pushed to the AGI die, its engine is run from
//               here, its firmware rings back; bits and weights match C
//   5 SC        CDCL solves on the Supercompute die, with clauses from its
//               registers and from its memory; then getfactors' 3SAT workers
//               on a lane, SAT and UNSAT, checked by brute force
//   6 ARCH      random NAND programs on BriansArch units, pushed straight to
//               them and run from the die's memory; additions on the gate
//               group; results match C
//   7 errors    DMA to addresses that are not there, unaligned DMA, a register
//               that does not exist
//   8 storage   blocks from the NVMe drive, on to the AGI die, back, and to the
//               drive again
//   9 PLIC      a doorbell taken as an external interrupt
#include "brv.h"
#include "agi.h"
#include "link.h"
#include "pkg_test.h"
#include "group_adder.h"
#include "nvme.h"

#define LINE __attribute__((aligned(64)))
#define RAM 0x80000000UL                     // where every die's memory starts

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

// ---------------- 3: access control ----------------
static void test_access(void) {
    volatile uint64_t* closed = (volatile uint64_t*)CPU_CLOSED;
    for (int i = 0; i < 16; ++i) closed[i] = 0xC0FFEE00 + (uint64_t)i;               // both lines
    // from here into the AGI die's own memory, where its firmware lies
    b_buf[0] = 0x5A;
    int e = link_dma(DMA_PULL, DIE_AGI, RAM, (uint64_t)b_buf, 64);
    uint64_t bell = link_wait_bell(DIE_AGI);
    check(e && b_buf[0] == 0x5A && bell == (FAULT_BELL | RAM), "reading the AGI die's closed memory: refused, and it knows");
    e = link_dma(DMA_PUSH, DIE_AGI, (uint64_t)a_buf, AGI_RAM + 0x100000 - 64, 128);
    bell = link_wait_bell(DIE_AGI);
    check(e && bell == (FAULT_BELL | (AGI_RAM + 0x100000)), "writing past the end of its open region: refused");
    // from the AGI die into this memory
    *LINK_PEND = LINK_PEND_BAD;
    *LINK_BELL(DIE_AGI) = PROBE;
    bell = link_wait_bell(DIE_AGI);
    int ok = bell == (PROBE | 3 << 8) && (*LINK_PEND & LINK_PEND_BAD) && *LINK_FAULT_ADDR == CPU_CLOSED && (*LINK_FAULT_INFO & 3) == DIE_AGI;
    *LINK_PEND = LINK_PEND_BAD;
    check(ok, "the AGI die cannot read or write this die's memory");
    link_open(0, CPU_OPEN, CPU_OPEN + 64, REGION_R | REGION_DIE(DIE_AGI));
    *LINK_BELL(DIE_AGI) = PROBE_OPEN;
    bell = link_wait_bell(DIE_AGI);
    *LINK_REGION(0, 2) = 0;
    *LINK_PEND = LINK_PEND_BAD;
    check(bell == (PROBE_OPEN | 6 << 8), "a line opened for reading: read, but not written");
    int bad = 0;
    for (int i = 0; i < 16; ++i) bad += closed[i] != 0xC0FFEE00 + (uint64_t)i;
    check(!bad, "nothing here changed");
}

// ---------------- 4: the RZN engine from here ----------------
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

// ---------------- 5: CDCL on the Supercompute die ----------------
static uint32_t edge12(uint32_t u, int up, uint32_t v, int vp) {
    return (u & 0xFFF) | (up ? 1u << 12 : 0) | ((v & 0xFFF) << 16) | (vp ? 1u << 28 : 0);
}
// ctrl 1: beats from the block's own buffer; 3: from the die's memory, at beat 4
static int solve(const uint32_t* e, int n, int vars, int ctrl) {
    if (ctrl == 3) {
        static uint32_t beat[16] LINE;
        for (int i = 0; i < 16; ++i) beat[i] = i < n ? e[i] : 0;
        if (link_dma(DMA_PUSH, DIE_SC, (uint64_t)beat, RAM + 4 * 64, 64)) return -2;
    }
    *PEER32(DIE_SC, 0x88) = 0;
    *PEER32(DIE_SC, 0x98) = 0;
    for (int i = 0; i < 16; ++i) *PEER32(DIE_SC, 0x9C) = i < n && ctrl == 1 ? e[i] : 0;
    *PEER32(DIE_SC, 0x80) = (uint32_t)vars | (1u << 16);
    *PEER32(DIE_SC, 0x84) = ctrl == 1 ? 0 : 4;
    *PEER32(DIE_SC, 0x88) = (uint32_t)ctrl;
    int bell = (int)link_wait_bell(DIE_SC);
    uint32_t st = *PEER32(DIE_SC, 0x8C);
    *PEER32(DIE_SC, 0x88) = 0;
    return (bell & 6) == (int)(st & 6) ? bell & 6 : -1;
}

// The search workers: their program and one instance in the die's memory
// (layout: sw/sc/worker_sat3.c), one of 16 partitions of the assignments per worker
extern const uint8_t sc_worker[], sc_worker_end[];
#define LANE(k, off) PEER(DIE_SC, 0x10000 + 0x1000 * (k) + (off))
static struct { uint32_t vars, clauses, chops, workers; uint64_t pad[2]; int16_t lit[60][4]; } inst LINE;   // at arena + 0x10800
static uint64_t res[16] LINE, stop_line[16] LINE;
#define NV 5                                                     // variables: 16 partitions of 2
static int sat_by(uint64_t z) {
    for (uint32_t c = 0; c < inst.clauses; ++c) {
        int ok = 0;
        for (int j = 0; j < 3; ++j) { int l = inst.lit[c][j]; ok |= l > 0 ? (z >> (l - 1)) & 1 : !((z >> (-l - 1)) & 1); }
        if (!ok) return 0;
    }
    return 1;
}
static void make_inst(int want_sat) {
    for (;;) {
        inst.vars = NV; inst.clauses = want_sat ? 14 : 40; inst.chops = 4; inst.workers = 16;
        for (uint32_t c = 0; c < inst.clauses; ++c) {
            int a = (int)(rnd() % NV), b = (a + 1 + (int)(rnd() % 2)) % NV, d = (a + 3 + (int)(rnd() % 2)) % NV;
            int v[3] = { a, b, d };
            for (int j = 0; j < 3; ++j) inst.lit[c][j] = (int16_t)(rnd() & 1 ? v[j] + 1 : -v[j] - 1);
            inst.lit[c][3] = 0;
        }
        int sat = 0;
        for (uint64_t z = 0; z < (1u << NV) && !sat; ++z) sat = sat_by(z);
        if (sat == want_sat) return;
    }
}
static void test_lane(int want_sat) {
    static uint64_t params[8] LINE;
    make_inst(want_sat);
    *LANE(0, 0x000) = 0;                                     // workers in reset
    int e = link_dma(DMA_PUSH, DIE_SC, (uint64_t)sc_worker, RAM, (uint32_t)(sc_worker_end - sc_worker));
    for (int i = 0; i < 16; ++i) { res[i] = ~0ull; stop_line[i] = 0; }
    for (int i = 0; i < 8; ++i) params[i] = 0;               // 0x7F0, 0x7F8: first worker and hart, both 0
    e |= link_dma(DMA_PUSH, DIE_SC, (uint64_t)params, RAM + 0x7C0, 64);
    e |= link_dma(DMA_PUSH, DIE_SC, (uint64_t)&inst, RAM + 0x10800, sizeof inst);
    e |= link_dma(DMA_PUSH, DIE_SC, (uint64_t)res, RAM + 0x11000, sizeof res);
    e |= link_dma(DMA_PUSH, DIE_SC, (uint64_t)stop_line, RAM + 0x11800, sizeof stop_line);
    check(!e, "worker program and instance in the die's memory");
    *LANE(0, 0x018) = 0xFFFF;
    *LINK_PEND = 1u << DIE_SC;
    *LANE(0, 0x008) = RAM;
    *LANE(0, 0x028) = 4;                                     // empty the lane's cache, after loading (see sc_die.sv)
    while (*LANE(0, 0x010) >> 16 & 1) {}
    uint64_t t0 = *MTIME;
    *LANE(0, 0x000) = 0xFFFF;
    uint64_t bell = link_wait_bell(DIE_SC), wit = 0;
    int stopped = 0;
    while (*LANE(0, 0x018) != 0xFFFF)
        if (!wit) {                                          // the first witness stops the others
            e |= link_dma(DMA_PULL, DIE_SC, RAM + 0x11000, (uint64_t)res, sizeof res);
            for (int i = 0; i < 16; ++i) if (res[i] != ~0ull && res[i] >> 63) wit = res[i];
            stop_line[0] = 1;
            if (wit) e |= link_dma(DMA_PUSH, DIE_SC, (uint64_t)stop_line, RAM + 0x11800, 64);
        }
    uint64_t t1 = *MTIME;
    e |= link_dma(DMA_PULL, DIE_SC, RAM + 0x11000, (uint64_t)res, sizeof res);
    int bad = !(bell >> 16 & 1), found = 0;
    for (int i = 0; i < 16; ++i) {
        if (res[i] >> 63) { found++; bad += !sat_by(res[i] & ((1u << NV) - 1)) || (res[i] >> (NV - 4) & 15) != (uint64_t)i; }
        else if (res[i] == 1ull << 62) stopped++;
        else bad += res[i] != 0;
    }
    puts_("  16 workers, "); putu(t1 - t0); puts_(" cycles: "); putu((uint64_t)found); puts_(" witnesses, "); putu((uint64_t)stopped); puts_(" stopped\n");
    check(!e && !bad && (want_sat ? found > 0 : !found && !stopped), want_sat ? "getfactors workers: satisfiable, witnesses right" : "getfactors workers: unsatisfiable");
}
static void test_sc(void) {
    *PEER32(DIE_SC, 0x00) = 1;               // out of reset
    uint32_t sat[2]   = { edge12(2, 1, 3, 1), edge12(2, 1, 3, 0) };
    uint32_t unsat[4] = { edge12(2, 1, 3, 1), edge12(2, 1, 3, 0), edge12(2, 0, 3, 1), edge12(2, 0, 3, 0) };
    check(solve(sat, 2, 3, 1) == 2, "CDCL: satisfiable");
    *PEER32(DIE_SC, 0xA0) = 0;                // the model of variables 0..31: 2 true would contradict 3
    check(((*PEER32(DIE_SC, 0xA4) >> 2) & 1) == 0 && ((*PEER32(DIE_SC, 0xA8) >> 2) & 1) == 1, "CDCL: its model, read over the link");
    check(solve(unsat, 4, 3, 1) == 4, "CDCL: unsatisfiable");
    check(*PEER32(DIE_SC, 0x94) == 2, "CDCL: two conflicts, as in tb_cdcl_mmio");
    check(solve(sat, 2, 3, 3) == 2 && solve(unsat, 4, 3, 3) == 4, "CDCL: the same with clauses from the die's memory");
    test_lane(1);
    test_lane(0);
}

// ---------------- 6: NAND programs on BriansArch ----------------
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

// programs and results in the die's memory
static void test_arch_jobs(void) {
    const uint64_t unit[2] = { 0x10, 0x11 }, src = RAM + 0x100000, dst = RAM + 0x200000;
    int e = 0;
    for (int u = 0; u < 2; ++u) {
        make_prog(u);
        e |= link_dma(DMA_PUSH, DIE_ARCH, (uint64_t)prog[u], src + 0x4000ull * (uint64_t)u, sizeof prog[u]);
    }
    *LINK_PEND = 1u << DIE_ARCH;
    for (uint64_t u = 0; u < 2; ++u) {
        *PEER(DIE_ARCH, 0x40) = src + 0x4000 * u;
        *PEER(DIE_ARCH, 0x48) = dst + 64 * u;
        *PEER(DIE_ARCH, 0x50) = unit[u];
    }
    const uint64_t need = (1ull << unit[0]) | (1ull << unit[1]);
    while ((*PEER(DIE_ARCH, 8) & need) != need) {}
    int bad = 0;
    for (int u = 0; u < 2; ++u) {
        e |= link_dma(DMA_PULL, DIE_ARCH, dst + 64ull * (uint64_t)u, (uint64_t)res_line, 64);
        for (int g = 0; g < 256; ++g) bad += ((res_line[g / 64] >> (g % 64)) & 1) != want[u][g];
    }
    check(!e && !bad, "two jobs from the die's memory, results left there");
    *PEER(DIE_ARCH, 8) = need;
    while (!(*LINK_PEND & (1u << DIE_ARCH))) {}
}
// an adder on the gate group; the operands are its shared input bits
static void test_group(void) {
    const uint64_t src = RAM + 0x300000, inp = RAM + 0x340000, dst = RAM + 0x380000;
    const uint32_t units = (uint32_t)(*PEER(DIE_ARCH, 0) >> 16);
    static uint32_t vals[16][2] LINE, gates[ADDER_UNITS * 8] LINE;
    int e = link_dma(DMA_PUSH, DIE_ARCH, (uint64_t)adder_cfg, src, sizeof adder_cfg), bad = 0;
    uint64_t cycles = 0;
    *PEER(DIE_ARCH, 0x90) = 5;
    *PEER(DIE_ARCH, 0x98) = dst;
    for (int round = 0; round < 4 && units == ADDER_UNITS; ++round) {
        uint64_t a = round ? ((uint64_t)rnd() << 32) | rnd() : ~0ull, b = round ? ((uint64_t)rnd() << 32) | rnd() : 1;
        for (uint32_t k = 0; k < 16; ++k) { vals[k][0] = (1u << 24) | (0xE000 + k); vals[k][1] = 0; }
        for (int i = 0; i < ADDER_BITS; ++i) {
            vals[adder_a[i] / 32][1] |= (uint32_t)((a >> i) & 1) << (adder_a[i] % 32);
            vals[adder_b[i] / 32][1] |= (uint32_t)((b >> i) & 1) << (adder_b[i] % 32);
        }
        e |= link_dma(DMA_PUSH, DIE_ARCH, (uint64_t)vals, inp, sizeof vals);
        if (!round) {                                        // the program once, then only operands
            *PEER(DIE_ARCH, 0x80) = src;
            *PEER(DIE_ARCH, 0x88) = ADDER_PAIRS;
            *PEER(DIE_ARCH, 0xA0) = 1;
            while (*PEER(DIE_ARCH, 0xA0) & 1) {}
            *PEER(DIE_ARCH, 0x80) = inp;
            *PEER(DIE_ARCH, 0x88) = 16;
        }
        *LINK_PEND = 1u << DIE_ARCH;
        *PEER(DIE_ARCH, 0xA0) = 0xF;                         // operands on top, run, store
        bad += link_wait_bell(DIE_ARCH) != 0x100;
        cycles = *PEER(DIE_ARCH, 0xA0) >> 32;
        bad += cycles != ADDER_CYCLES;
        e |= link_dma(DMA_PULL, DIE_ARCH, dst, (uint64_t)gates, sizeof gates);
        uint64_t sum = 0;
        for (int i = 0; i < ADDER_BITS; ++i) sum |= (uint64_t)((gates[adder_sum[i] / 32] >> (adder_sum[i] % 32)) & 1) << i;
        bad += sum != ((a + b) & (~0ull >> (64 - ADDER_BITS)));
    }
    puts_("  "); putu(ADDER_GATES); puts_(" gates on "); putu(units); puts_(" units, "); putu(cycles); puts_(" cycles for "); putu(ADDER_BITS); puts_("-bit sums\n");
    check(!e && !bad && units == ADDER_UNITS, "additions on the gate group");
}

// ---------------- 8: the drive ----------------
static void test_nvme(void) {
    static uint8_t blk[8192] __attribute__((aligned(4096)));
    int e = nvme_init();
    check(!e, "NVMe drive found");
    if (e) return;
    e = nvme_rw(0, 100, 16, blk);
    int bad = 0;
    for (uint32_t i = 0; i < sizeof blk; ++i) { uint32_t a = 100 * 512 + i; bad += blk[i] != (uint8_t)(a * 7 + (a >> 9)); }
    check(!e && !bad, "8 KB read from it");
    e = link_dma(DMA_PUSH, DIE_AGI, (uint64_t)blk, AGI_RAM + 0x40000, sizeof blk);
    for (uint32_t i = 0; i < sizeof blk; ++i) blk[i] = 0;
    e |= link_dma(DMA_PULL, DIE_AGI, AGI_RAM + 0x40000, (uint64_t)blk, sizeof blk);
    e |= nvme_rw(1, 500, 16, blk);
    for (uint32_t i = 0; i < sizeof blk; ++i) blk[i] = 0;
    e |= nvme_rw(0, 500, 16, blk);
    bad = 0;
    for (uint32_t i = 0; i < sizeof blk; ++i) { uint32_t a = 100 * 512 + i; bad += blk[i] != (uint8_t)(a * 7 + (a >> 9)); }
    check(!e && !bad, "to the AGI die and back, written to the drive, read again");
}

// ---------------- 9: a doorbell as an interrupt ----------------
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
    check(link_wait_bell(DIE_AGI) == 0xA610001, "the AGI die is running, its open region locked");
    check((*PEER(DIE_AGI, 0) & 0xFFFF) == 256, "AGI registers");
    check(*PEER(DIE_CPU, 0) == ~0ull, "own window reads all ones");
    puts_("2 DMA\n");
    test_dma();
    puts_("3 access control\n");
    test_access();
    puts_("4 AGI die\n");
    *PEER(DIE_AGI, 0x010) = 3;
    test_agi();
    puts_("5 Supercompute die\n");
    test_sc();
    puts_("6 BriansArch die\n");
    test_arch();
    test_arch_jobs();
    test_group();
    puts_("7 errors\n");
    check(link_dma(DMA_PUSH, DIE_SC, (uint64_t)a_buf, RAM + 0x800000000UL, 256) == 1, "push past the end of a die's memory fails");
    check(link_dma(DMA_PULL, DIE_SC, 0x1000, (uint64_t)b_buf, 1024) == 1, "pull from below it fails");
    check(link_dma(DMA_PUSH, DIE_AGI, (uint64_t)a_buf + 8, AGI_RAM, 64) == 1, "unaligned DMA fails");
    check(*PEER(DIE_AGI, 0x100000) == ~0ull, "a register that is not there reads all ones");
    check(!link_dma(DMA_PUSH, DIE_AGI, (uint64_t)a_buf, AGI_RAM, 64), "and the DMA engine still works");
    puts_("8 storage\n");
    test_nvme();
    puts_("9 interrupt\n");
    test_irq();
    if (errors) fail((uint32_t)errors);
    puts_("package: all four dies work together\n");
    pass();
    return 0;
}
