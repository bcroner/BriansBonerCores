// Random traffic between two die ports over one link (tb/port_pair.sv).
//
// Both dies run at once, each its own endless mix: a DMA push or pull of random
// length and place, window reads of the peer's registers while it runs, then a
// doorbell. Memory and register answers take random times. When a DMA reports
// done, the whole destination area is compared with a model, so a byte that is
// wrong, late or outside the transfer is caught. The doorbell's payload must
// reach the peer's mailbox. No progress for 100,000 cycles is a deadlock.
#include "Vport_pair.h"
#include "verilated.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <random>
#include <string>
#include <vector>

static constexpr uint64_t BASE = 0x80000000ull, REGS = 0x30000000ull;
static constexpr uint32_t AREA = 0x4000;      // 16 KB areas: 0 source, 1 own pulls land, 2 peer's pushes land
static std::mt19937_64 rng;
static uint64_t rnd(uint64_t n) { return rng() % n; }
static uint64_t reg_value(int die, uint64_t off) { return (off * 0x9E3779B97F4A7C15ull) ^ uint64_t(die + 1); }
[[noreturn]] static void die(const std::string& why) { std::printf("[FAIL] link: %s\n", why.c_str()); std::exit(1); }

struct Side {
    std::vector<uint8_t> mem = std::vector<uint8_t>(0x10000), want = std::vector<uint8_t>(0x10000);
    int state = 0, mwait = -1, twait = -1;
    bool req = false, we = false, pull = false;
    uint64_t addr = 0, data = 0, off = 0, bell = 0;
    uint32_t src = 0, dst = 0, len = 0;
    uint64_t dmas = 0, bytes = 0, reads = 0;
};
static Side S[2];

static void issue(Side& s, bool we, uint64_t a, uint64_t d = 0) { s.req = true; s.we = we; s.addr = a; s.data = d; }

// the previous access of die p finished with value v: check it, start the next
static void next(int p, uint64_t v) {
    Side &s = S[p], &o = S[1 - p];
    switch (s.state) {
    case 0:                                                   // choose a transfer
        s.pull = rnd(2);
        s.len = uint32_t(rnd(4) ? 1 + rnd(1500) : 1 + rnd(64));
        s.src = uint32_t(rnd((AREA - 1536) / 64) * 64);
        s.dst = uint32_t(rnd((AREA - 1536) / 64) * 64) + (s.pull ? AREA : 2 * AREA);
        issue(s, true, REGS + 0x100, BASE + s.src); s.state = 1; break;
    case 1: issue(s, true, REGS + 0x108, BASE + s.dst); s.state = 2; break;
    case 2: issue(s, true, REGS + 0x110, s.len); s.state = 3; break;
    case 3: {
        Side &from = s.pull ? o : s, &to = s.pull ? s : o;
        std::memcpy(&to.want[s.dst], &from.mem[s.src], s.len);
        issue(s, true, REGS + 0x118, 1 | (uint64_t(s.pull) << 1) | (uint64_t(1 - p) << 4)); s.state = 4; break;
    }
    case 5:                                                   // DMA status
        if (v & 4) die("DMA error");
        if (v & 2) {
            Side& to = s.pull ? s : o;
            const uint32_t a = s.pull ? AREA : 2 * AREA;
            if (std::memcmp(&to.mem[a], &to.want[a], AREA)) die("memory differs from the model after a DMA");
            s.dmas++; s.bytes += s.len;
            s.bell = rng();
            issue(s, true, REGS + 0x20 + 8 * (1 - p), s.bell); s.state = 7; break;
        }
        [[fallthrough]];
    case 4:                                                   // running: poll, or read a peer register
        if (rnd(3)) { issue(s, false, REGS + 0x118); s.state = 5; }
        else { s.off = rnd(512) * 8; issue(s, false, 0x40000000ull + 0x10000000ull * (1 - p) + s.off); s.state = 6; }
        break;
    case 6:
        if (v != reg_value(1 - p, s.off)) die("wrong register value through the window");
        s.reads++; s.state = 4; next(p, 0); break;
    case 7:                                                   // a window read behind the doorbell: it has landed
        s.off = 0; issue(s, false, 0x40000000ull + 0x10000000ull * (1 - p)); s.state = 8; break;
    case 8: s.state = 9; [[fallthrough]];
    case 9: s.state = 0; next(p, 0); break;
    }
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    uint64_t seed = 1, n = 400;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a.rfind("+seed=", 0) == 0) seed = std::stoull(a.substr(6));
        if (a.rfind("+n=", 0) == 0) n = std::stoull(a.substr(3));
    }
    rng.seed(seed);
    for (auto& s : S) { for (auto& b : s.mem) b = uint8_t(rng()); s.want = s.mem; }
    auto t = std::make_unique<Vport_pair>();
    t->rst_n = 0;
    for (int i = 0; i < 6; ++i) { t->clk = !t->clk; t->eval(); }
    t->clk = 0; t->rst_n = 1;
    next(0, 0); next(1, 0);
    uint64_t cycle = 0, last = 0, bells = 0;
    while (S[0].dmas < n || S[1].dmas < n) {
        t->s_req = 0; t->s_we = 0; t->m_gnt = 0; t->t_ack = 0;
        for (int p = 0; p < 2; ++p) {
            Side& s = S[p];
            t->s_req |= s.req << p; t->s_we |= s.we << p;
            for (int k = 0; k < 2; ++k) { t->s_addr[2 * p + k] = uint32_t(s.addr >> (32 * k)); t->s_wdata[2 * p + k] = uint32_t(s.data >> (32 * k)); }
        }
        t->eval();
        for (int p = 0; p < 2; ++p) {                          // memory and registers answer after a while
            Side& s = S[p];
            if ((t->m_req >> p) & 1) {
                if (s.mwait < 0) s.mwait = rnd(4) ? 0 : int(rnd(40));
                if (s.mwait-- == 0) {
                    t->m_gnt |= 1 << p;
                    const uint64_t a = (uint64_t(t->m_addr[2 * p + 1]) << 32 | t->m_addr[2 * p]) - BASE;
                    if (a >= 0x10000 || (a & 63)) die("memory address out of range");
                    if ((t->m_we >> p) & 1) {
                        for (int b = 0; b < 64; ++b)
                            if ((t->m_lmask[2 * p + b / 32] >> (b % 32)) & 1) s.mem[a + b] = uint8_t(t->m_wline[16 * p + b / 4] >> (8 * (b % 4)));
                    } else std::memcpy(&t->m_rline[16 * p], &s.mem[a], 64);
                }
            }
            if ((t->t_req >> p) & 1) {
                if (s.twait < 0) s.twait = int(rnd(12));
                if (s.twait-- == 0) {
                    t->t_ack |= 1 << p;
                    const uint64_t v = reg_value(p, uint64_t(t->t_off[2 * p + 1]) << 32 | t->t_off[2 * p]);
                    t->t_rdata[2 * p] = uint32_t(v); t->t_rdata[2 * p + 1] = uint32_t(v >> 32);
                }
            }
        }
        t->eval();
        const unsigned ack = t->s_ack;
        uint64_t v[2];
        for (int p = 0; p < 2; ++p) v[p] = uint64_t(t->s_rdata[2 * p + 1]) << 32 | t->s_rdata[2 * p];
        t->clk = 1; t->eval();
        t->clk = 0; t->eval();
        for (int p = 0; p < 2; ++p)
            if ((ack >> p) & 1 && S[p].req) {
                S[p].req = false;
                if (S[p].state == 8) {                         // the peer's mailbox now holds our value
                    if ((uint64_t(t->mbox_o[2 * p + 1]) << 32 | t->mbox_o[2 * p]) != S[p].bell) die("doorbell payload lost");
                    ++bells;
                }
                const uint64_t before = S[0].dmas + S[1].dmas;
                next(p, v[p]);
                if (S[0].dmas + S[1].dmas != before) last = cycle;
            }
        if (++cycle - last > 100000) die("no progress: deadlock");
    }
    std::printf("[PASS] link, random traffic both ways: %llu DMAs, %llu bytes, %llu window reads, %llu doorbells in %llu cycles\n",
                (unsigned long long)(S[0].dmas + S[1].dmas), (unsigned long long)(S[0].bytes + S[1].bytes),
                (unsigned long long)(S[0].reads + S[1].reads), (unsigned long long)bells, (unsigned long long)cycle);
    return 0;
}
