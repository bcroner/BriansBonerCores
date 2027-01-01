// Random traffic between two die ports over one link (tb/link_pair.sv).
//
// Both dies run at once, each its own endless mix: a DMA push or pull of random
// length and place, window reads of the peer's registers while it runs, then a
// doorbell. Memory answers reads out of order after random times. When a DMA
// reports done, the whole destination area is compared with a model, so a byte
// that is wrong, late or outside the transfer is caught. The doorbell's payload
// must reach the peer's mailbox.
//
// One flit in 40 is damaged on the way (a bit, a burst, a number, a CRC, or the
// whole flit): the link controllers must hide all of it.
//
// Access control: each die opens its source area to the peer read-only and its
// landing area write-only. Some DMAs aim at an area that is not open that way:
// they must end with the error bit and change nothing. Before the regions are
// set up everything must be refused.
//
// Then: throughput of a long copy with fast memory, and a link that dies in the
// middle of one. No progress for 100,000 cycles is a deadlock.
#include "Vlink_pair.h"
#include "verilated.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <random>
#include <string>
#include <vector>

static constexpr uint64_t BASE = 0x80000000ull, REGS = 0x30000000ull;
static constexpr uint32_t AREA = 0x4000;      // 16 KB areas: 0 source, 1 own pulls land, 2 peer's pushes land, 3 closed
static std::mt19937_64 rng;
static uint64_t rnd(uint64_t n) { return rng() % n; }
static uint64_t reg_value(int die, uint64_t off) { return (off * 0x9E3779B97F4A7C15ull) ^ uint64_t(die + 1); }
[[noreturn]] static void die(const std::string& why) { std::printf("[FAIL] link: %s\n", why.c_str()); std::fflush(stdout); std::_Exit(1); }

struct Answer { uint64_t when; unsigned id; uint8_t d[64]; };
struct Side {
    std::vector<uint8_t> mem = std::vector<uint8_t>(0x10000), want = std::vector<uint8_t>(0x10000);
    std::vector<Answer> owed;
    int twait = -1;
    bool req = false, we = false;
    uint64_t addr = 0, data = 0;
    // the random traffic
    int state = 0;
    bool pull = false, refused = false;
    uint64_t off = 0, bell = 0, dmas = 0, no = 0, bytes = 0, reads = 0;
    uint32_t src = 0, dst = 0, len = 0;
};
static Side S[2];
static std::unique_ptr<Vlink_pair> t;
static uint64_t cycle = 0;
static bool fast = false;
static unsigned noise = 0;                    // one flit in this many is damaged; 0: none

static void issue(Side& s, bool we, uint64_t a, uint64_t d = 0) { s.req = true; s.we = we; s.addr = a; s.data = d; }

// one clock; returns which dies' register accesses finished, their data in v
static unsigned tick(uint64_t v[2]) {
    t->s_req = 0; t->s_we = 0; t->m_acc = 0; t->t_ack = 0; t->m_rsp_valid = 0;
    for (int p = 0; p < 2; ++p) {
        Side& s = S[p];
        t->s_req |= s.req << p; t->s_we |= s.we << p;
        for (int k = 0; k < 2; ++k) { t->s_addr[2 * p + k] = uint32_t(s.addr >> (32 * k)); t->s_wdata[2 * p + k] = uint32_t(s.data >> (32 * k)); }
        for (size_t i = 0; i < s.owed.size(); ++i)              // any answer that is due, not the oldest
            if (s.owed[i].when <= cycle) {
                t->m_rsp_valid |= 1 << p;
                t->m_rsp_id = uint16_t((t->m_rsp_id & ~(63u << (6 * p))) | (s.owed[i].id << (6 * p)));
                std::memcpy(&t->m_rsp_line[16 * p], s.owed[i].d, 64);
                s.owed.erase(s.owed.begin() + long(i));
                break;
            }
    }
    t->inj = 0;
    if (noise) for (int p = 0; p < 2; ++p) if (rnd(noise) == 0) t->inj |= (1 + rnd(9)) << (4 * p);
    t->eval();
    for (int p = 0; p < 2; ++p) {
        Side& s = S[p];
        if (((t->m_req >> p) & 1) && (fast || rnd(4))) {
            t->m_acc |= 1 << p;
            const uint64_t a = (uint64_t(t->m_addr[2 * p + 1]) << 32 | t->m_addr[2 * p]) - BASE;
            if (a >= 0x10000 || (a & 63)) die("memory address out of range");
            if ((t->m_we >> p) & 1) {
                for (int b = 0; b < 64; ++b)
                    if ((t->m_lmask[2 * p + b / 32] >> (b % 32)) & 1) s.mem[a + b] = uint8_t(t->m_wline[16 * p + b / 4] >> (8 * (b % 4)));
            } else {
                Answer w; w.when = cycle + (fast ? 8 : 1 + rnd(60)); w.id = (t->m_id >> (6 * p)) & 63;
                std::memcpy(w.d, &s.mem[a], 64);
                s.owed.push_back(w);
            }
        }
        if ((t->t_req >> p) & 1) {
            if (s.twait < 0) s.twait = int(rnd(12));
            if (s.twait-- == 0) {
                t->t_ack |= 1 << p;
                const uint64_t x = reg_value(p, uint64_t(t->t_off[2 * p + 1]) << 32 | t->t_off[2 * p]);
                t->t_rdata[2 * p] = uint32_t(x); t->t_rdata[2 * p + 1] = uint32_t(x >> 32);
            }
        }
    }
    t->eval();
    const unsigned ack = t->s_ack;
    for (int p = 0; p < 2; ++p) v[p] = uint64_t(t->s_rdata[2 * p + 1]) << 32 | t->s_rdata[2 * p];
    t->clk = 1; t->eval();
    t->clk = 0; t->eval();
    ++cycle;
    return ack;
}
// one register access of die p, with the other die idle
static uint64_t access(int p, bool we, uint64_t a, uint64_t d = 0) {
    uint64_t v[2];
    issue(S[p], we, a, d);
    for (int i = 0; i < 20000; ++i)
        if ((tick(v) >> p) & 1) { S[p].req = false; return v[p]; }
    die("a register access never ended");
}
static uint64_t dma(int p, bool pull, uint64_t src, uint64_t dst, uint64_t len) {
    access(p, true, REGS + 0x100, BASE + src);
    access(p, true, REGS + 0x108, BASE + dst);
    access(p, true, REGS + 0x110, len);
    access(p, true, REGS + 0x118, 1 | (uint64_t(pull) << 1) | (uint64_t(1 - p) << 4));
    uint64_t s;
    while (!((s = access(p, false, REGS + 0x118)) & 2)) {}
    return (s >> 2) & 1;
}
static void region(int p, int r, uint32_t base, uint32_t limit, unsigned perm) {
    access(p, true, REGS + 0x200 + 32 * r, BASE + base);
    access(p, true, REGS + 0x208 + 32 * r, BASE + limit);
    access(p, true, REGS + 0x210 + 32 * r, perm | (1u << (4 + 1 - p)));
}

// the previous access of die p finished with value v: check it, start the next
static void next(int p, uint64_t v) {
    Side &s = S[p], &o = S[1 - p];
    switch (s.state) {
    case 0: {                                                 // choose a transfer
        s.pull = rnd(2);
        s.refused = rnd(8) == 0;
        s.len = uint32_t(rnd(4) ? 1 + rnd(3000) : 1 + rnd(64));
        const uint32_t room = AREA - 3072;
        s.src = uint32_t(rnd(room / 64) * 64);
        s.dst = uint32_t(rnd(room / 64) * 64) + (s.pull ? AREA : 2 * AREA);
        // a pull from the peer's write-only area or a closed one, a push into its read-only area or a closed one
        if (s.refused && s.pull) s.src += rnd(2) ? 2 * AREA : 3 * AREA;
        if (s.refused && !s.pull) s.dst += rnd(2) ? AREA : 0;
        if (s.refused && !s.pull && s.dst < 3 * AREA) s.dst -= 2 * AREA;
        issue(s, true, REGS + 0x100, BASE + s.src); s.state = 1; break;
    }
    case 1: issue(s, true, REGS + 0x108, BASE + s.dst); s.state = 2; break;
    case 2: issue(s, true, REGS + 0x110, s.len); s.state = 3; break;
    case 3: {
        Side &from = s.pull ? o : s, &to = s.pull ? s : o;
        if (!s.refused) std::memcpy(&to.want[s.dst], &from.mem[s.src], s.len);
        issue(s, true, REGS + 0x118, 1 | (uint64_t(s.pull) << 1) | (uint64_t(1 - p) << 4)); s.state = 4; break;
    }
    case 5:                                                   // DMA status
        if (v & 2) {
            Side& to = s.pull ? s : o;
            const uint32_t a = s.pull ? AREA : 2 * AREA;
            if (((v >> 2) & 1) != s.refused) die(s.refused ? "a refused DMA reported success" : "DMA error");
            if (std::memcmp(&to.mem[a], &to.want[a], AREA)) die("memory differs from the model after a DMA");
            if (std::memcmp(&to.mem[0], &to.want[0], AREA) || std::memcmp(&to.mem[3 * AREA], &to.want[3 * AREA], AREA)) die("a protected area changed");
            s.dmas++; s.no += s.refused; s.bytes += s.refused ? 0 : s.len;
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
    case 8:
        if ((uint64_t(t->mbox_o[2 * p + 1]) << 32 | t->mbox_o[2 * p]) != s.bell) die("doorbell payload lost");
        s.state = 0; next(p, 0); break;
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
    t = std::make_unique<Vlink_pair>();
    t->rst_n = 0; t->cut = 0;
    for (int i = 0; i < 6; ++i) { t->clk = !t->clk; t->eval(); }
    t->clk = 0; t->rst_n = 1;

    uint64_t v[2];
    auto train = [&] { const uint64_t t0 = cycle; while (t->up != 3) { tick(v); if (cycle - t0 > 5000) die("the link does not train"); } return cycle - t0; };
    const uint64_t trained = train();

    // closed after reset
    for (int p = 0; p < 2; ++p) {
        if (!dma(p, false, 0, 2 * AREA, 256) || !dma(p, true, 0, AREA, 256)) die("memory is open after reset");
        if (access(p, false, 0x40000000ull + 0x10000000ull * (1 - p) + 8) != ~0ull) die("registers are open after reset");
        if (S[0].mem != S[0].want || S[1].mem != S[1].want) die("a refused access changed memory");
    }
    for (int p = 0; p < 2; ++p) {
        if (!(access(p, false, REGS + 8) & 0x40)) die("a refused access was not reported");
        if (access(p, false, REGS + 0x60) != BASE + 2 * AREA) die("wrong fault address");
        region(p, 0, 0, AREA, 1);                 // source: read
        region(p, 5, 2 * AREA, 3 * AREA, 2);      // landing: write
        access(p, true, REGS + 0x18, 1u << (1 - p));
        // a locked region cannot be changed
        region(p, 7, 0, 0, 0x100);
        region(p, 7, 0, 4 * AREA, 3);
        if (access(p, false, REGS + 0x2E8) != BASE) die("a locked region was changed");
    }

    uint64_t last = cycle;
    noise = 40;
    next(0, 0); next(1, 0);
    while (S[0].dmas < n || S[1].dmas < n) {
        const unsigned ack = tick(v);
        for (int p = 0; p < 2; ++p)
            if ((ack >> p) & 1 && S[p].req) {
                S[p].req = false;
                const uint64_t before = S[0].dmas + S[1].dmas;
                next(p, v[p]);
                if (S[0].dmas + S[1].dmas != before) last = cycle;
            }
        if (cycle - last > 100000) die("no progress: deadlock");
    }
    std::printf("[PASS] link, random traffic both ways: %llu DMAs (%llu refused, as they should be), %llu bytes, %llu window reads;\n       %u damaged flits, %u replays, trained in %llu cycles\n",
                (unsigned long long)(S[0].dmas + S[1].dmas), (unsigned long long)(S[0].no + S[1].no),
                (unsigned long long)(S[0].bytes + S[1].bytes), (unsigned long long)(S[0].reads + S[1].reads),
                t->n_bad, t->n_replay, (unsigned long long)trained);
    if (t->n_bad < 100 || t->n_replay < 100) die("the noise did not reach the link");
    noise = 0;

    // let both dies finish what they are doing
    for (int p = 0; p < 2; ++p) while (S[p].req) if ((tick(v) >> p) & 1) S[p].req = false;
    for (int p = 0; p < 2; ++p) while (access(p, false, REGS + 0x118) & 1) {}

    fast = true;
    double rate[2];
    for (int pull = 0; pull < 2; ++pull) {
        const uint64_t t0 = cycle;
        if (dma(0, pull, 0, pull ? AREA : 2 * AREA, AREA)) die("long DMA failed");
        rate[pull] = double(AREA) / double(cycle - t0);
        if (std::memcmp(&S[pull ? 0 : 1].mem[pull ? AREA : 2 * AREA], &S[pull ? 1 : 0].mem[0], AREA)) die("long DMA copied wrong data");
    }
    std::printf("[PASS] link, 16 KB copy, start to finish: push %.1f, pull %.1f bytes per cycle\n", rate[0], rate[1]);
    // 32 lines (2 KB) in flight over the longest round trip here, about 80 cycles, are 25 bytes per cycle
    if (rate[0] < 40 || rate[1] < 24) die("too slow");

    // the link dies in the middle of a copy: an error, not a hang, and the port works afterwards
    for (int pull = 0; pull < 2; ++pull) {
        access(0, true, REGS + 0x100, BASE); access(0, true, REGS + 0x108, BASE + (pull ? AREA : 2 * AREA)); access(0, true, REGS + 0x110, AREA);
        access(0, true, REGS + 0x118, 1 | (uint64_t(pull) << 1) | (1u << 4));
        for (int i = 0; i < 60; ++i) tick(v);
        t->cut = 1;
        uint64_t s; const uint64_t t0 = cycle;
        while (!((s = access(0, false, REGS + 0x118)) & 2)) if (cycle - t0 > 50000) die("hung after the link died");
        if (!(s & 4)) die("no error after the link died");
        if (access(0, false, 0x50000000ull) != ~0ull) die("window read over a dead link");
        for (int i = 0; i < 300; ++i) tick(v);
        t->cut = 0;
        train();
        if (dma(0, pull, 0, pull ? AREA : 2 * AREA, AREA)) die("DMA after the link came back failed");
        if (std::memcmp(&S[pull ? 0 : 1].mem[pull ? AREA : 2 * AREA], &S[pull ? 1 : 0].mem[0], AREA)) die("wrong data after the link came back");
    }
    std::printf("[PASS] link dies in the middle of a push and of a pull: error reported, next copy right\n");
    t.reset();
    return 0;
}
