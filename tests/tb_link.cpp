// Two die ports and the link between them (tb/link_pair.sv) under random
// traffic both ways at once: DMA pushes and pulls of any length, doorbells,
// window reads and writes while DMAs run, and accesses to addresses the peer
// does not have, with memories and registers that answer at random.
//
// Checked:
//   * when a push reports done, the peer's memory holds exactly the bytes
//     asked for, and when a pull does, this die's does: nothing missing, late,
//     or past the end (each die's whole landing area is compared every time);
//   * a doorbell rung after a push is seen after its data, and carries its word;
//   * a window read returns what the window writes before it left there;
//   * no access leaves a die's memory or registers, and each refused one sets
//     the peer's flag, and answers all ones or a DMA error to the asker;
//   * a request on a memory or register port holds still until it is answered.
// Last: a link that goes down in the middle of a DMA ends it with an error,
// and the rate of a long push is measured.
//
// Usage: Vlink_pair [+seed=S] [+ops=N] [+name=...]
#include "Vlink_pair.h"
#include "verilated.h"

#include <array>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <memory>
#include <random>
#include <string>
#include <vector>

static constexpr uint64_t REGS = 0x30000000, WIN = 0x40000000, RAM = 0x80000000;
static constexpr uint64_t SIZE = 0x10000, Q = SIZE / 4, NREG = 0x100;
// a die's memory: quarter 0 the peer pushes into, 1 this die pulls into,
// 2 is what it pushes from, 3 is what the peer pulls from

struct Die {
    std::vector<uint8_t> mem = std::vector<uint8_t>(SIZE), want = std::vector<uint8_t>(SIZE);
    std::array<uint8_t, NREG> reg{}, reg_want{};
    // the script: one register access at a time
    struct Acc { bool wr; uint64_t a, v; uint8_t m; };
    std::deque<Acc> q;
    uint64_t last = 0;            // the last value read
    std::vector<uint64_t> mheld, theld;
    // state of the operation in progress
    int st = 0;
    bool pull = false, bad = false;
    uint64_t src = 0, dst = 0, len = 0, roff = 0, bell = 0;
    unsigned left = 0, pushes = 0, pulls = 0, bells = 0, wins = 0, refused = 0;
};

static int fails = 0;
static void bad(const char* what, uint64_t a = 0, uint64_t b = 0) {
    if (++fails <= 10) std::printf("  FAIL %s (%llx, %llx)\n", what, (unsigned long long)a, (unsigned long long)b);
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    unsigned seed = 1, ops = 1500;
    std::string name = "link";
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a.rfind("+seed=", 0) == 0) seed = unsigned(std::stoul(a.substr(6)));
        else if (a.rfind("+ops=", 0) == 0) ops = unsigned(std::stoul(a.substr(5)));
        else if (a.rfind("+name=", 0) == 0) name = a.substr(6);
    }
    std::mt19937_64 rng(seed);
    auto top = std::make_unique<Vlink_pair>();
    Die d[2];
    for (auto& x : d) {
        for (auto& b : x.mem) b = uint8_t(rng());
        x.want = x.mem;
        x.left = ops;
    }
    top->up = 1;
    top->rst_n = 0; top->clk = 0; top->eval();
    for (int i = 0; i < 4; ++i) { top->clk = 1; top->eval(); top->clk = 0; top->eval(); }
    top->rst_n = 1;

    uint64_t cycle = 0;
    unsigned grant = 40;
    auto step = [&]() {
        uint8_t req = 0, we = 0;
        for (int p = 0; p < 2; ++p)
            if (!d[p].q.empty()) {
                const auto& c = d[p].q.front();
                req |= uint8_t(1 << p);
                we |= uint8_t(c.wr << p);
                top->s_addr[p] = c.a; top->s_wdata[p] = c.v; top->s_wmask[p] = c.m;
            }
        top->s_req = req; top->s_we = we;
        top->clk = 0; top->m_gnt = 0; top->t_ack = 0; top->eval();
        uint8_t mg = 0, tg = 0;
        for (int p = 0; p < 2; ++p) {
            Die& x = d[p];
            if ((top->m_req >> p) & 1) {
                const bool w = (top->m_we >> p) & 1;
                const uint64_t a = top->m_addr[p];
                std::vector<uint64_t> now{w, a, w ? uint64_t(top->m_lmask[p]) : 0};
                for (int i = 0; w && i < 16; ++i) now.push_back(top->m_wline[p][i]);
                if (!x.mheld.empty() && x.mheld != now) bad("memory request changed", a, x.mheld[1]);
                x.mheld = now;
                if ((a & 63) || a < RAM || a >= RAM + SIZE) { bad("memory access outside RAM", a); mg |= uint8_t(1 << p); }
                else if (rng() % 100 < grant) {
                    mg |= uint8_t(1 << p);
                    uint8_t* l = &x.mem[a - RAM];
                    if (w) {
                        for (int i = 0; i < 64; ++i)
                            if ((top->m_lmask[p] >> i) & 1) l[i] = uint8_t(top->m_wline[p][i / 4] >> (8 * (i % 4)));
                    } else std::memcpy(&top->m_rline[p][0], l, 64);
                }
            } else if (!x.mheld.empty()) bad("memory request withdrawn");
            if ((top->t_req >> p) & 1) {
                const bool w = (top->t_we >> p) & 1;
                const uint64_t o = top->t_off[p];
                std::vector<uint64_t> now{w, o, top->t_wdata[p], top->t_wmask[p]};
                if (!x.theld.empty() && x.theld != now) bad("register request changed", o);
                x.theld = now;
                if (o + 8 > NREG) { bad("register access outside the die", o); tg |= uint8_t(1 << p); }
                else if (rng() % 100 < grant) {
                    tg |= uint8_t(1 << p);
                    if (w) {
                        for (int i = 0; i < 8; ++i)
                            if ((top->t_wmask[p] >> i) & 1) x.reg[o + i] = uint8_t(top->t_wdata[p] >> (8 * i));
                    } else { uint64_t v; std::memcpy(&v, &x.reg[o], 8); top->t_rdata[p] = v; }
                }
            } else if (!x.theld.empty()) bad("register request withdrawn");
        }
        top->m_gnt = mg; top->t_ack = tg;
        top->eval();
        const uint8_t ack = top->s_ack & req;
        for (int p = 0; p < 2; ++p) {
            if ((mg >> p) & 1) d[p].mheld.clear();
            if ((tg >> p) & 1) d[p].theld.clear();
            if ((ack >> p) & 1) { d[p].last = top->s_rdata[p]; d[p].q.pop_front(); }
        }
        top->clk = 1; top->eval();
        ++cycle;
    };

    auto wr = [&](Die& x, uint64_t a, uint64_t v, uint8_t m = 0xFF) { x.q.push_back({true, a, v, m}); };
    auto rd = [&](Die& x, uint64_t a) { x.q.push_back({false, a, 0, 0xFF}); };
    // the peer's landing area for pushes (quarter 0), or this die's for pulls (1)
    auto landed = [&](Die& at, int quarter, const char* what) {
        const size_t o = size_t(quarter) * Q;
        for (size_t i = o; i < o + Q; ++i)
            if (at.mem[i] != at.want[i]) { bad(what, i, at.mem[i]); return; }
    };
    auto start_dma = [&](Die& x) {
        wr(x, REGS + 0x100, x.src); wr(x, REGS + 0x108, x.dst); wr(x, REGS + 0x110, x.len);
        const int peer = &x == &d[0] ? 1 : 0;
        wr(x, REGS + 0x118, 1 | (x.pull ? 2 : 0) | uint64_t(peer) << 4);
    };

    // Each die runs operations one after another; the two dies' operations
    // overlap freely. x.st is where the current one is.
    enum { IDLE, DMA_SEEN, WIN_READ, WIN_DMA, BELL_WAIT };
    auto advance = [&](int p) {
        Die &x = d[p], &y = d[1 - p];
        const uint64_t win = WIN + uint64_t(1 - p) * 0x10000000;
        if (!x.q.empty()) return;
        switch (x.st) {
        case IDLE: {
            if (!x.left) return;
            --x.left;
            const unsigned k = unsigned(rng() % 100);
            if (k < 75) {
                x.pull = rng() & 1;
                x.len = rng() % 4 ? 1 + rng() % 700 : 64 * (1 + rng() % 8);
                const uint64_t a = 64 * (rng() % ((Q - 1024) / 64)), b = 64 * (rng() % ((Q - 1024) / 64));
                x.src = RAM + (x.pull ? 3 : 2) * Q + a;
                x.dst = RAM + (x.pull ? 1 : 0) * Q + b;
                x.bad = k < 6;
                if (x.bad) {                            // the far end of it is outside the peer's memory
                    (x.pull ? x.src : x.dst) = RAM + SIZE + 64 * (rng() % 4);
                    ++x.refused;
                } else {
                    Die& to = x.pull ? x : y;
                    const Die& from = x.pull ? y : x;
                    std::memcpy(&to.want[x.dst - RAM], &from.mem[x.src - RAM], x.len);
                    ++(x.pull ? x.pulls : x.pushes);
                }
                start_dma(x);
                if (rng() & 1) {                        // use the window while it runs
                    x.roff = 8 * (rng() % (NREG / 8));
                    // at any point of it, so its answer mixes with the DMA's
                    for (unsigned n = unsigned(rng() % 80); n; --n) rd(x, REGS + 0x118);
                    rd(x, win + x.roff);
                    x.st = WIN_DMA;
                    break;
                }
                rd(x, REGS + 0x118);
                x.st = DMA_SEEN;
            } else {
                x.roff = 8 * (rng() % (NREG / 8 + 2));  // sometimes past the end
                x.bad = x.roff >= NREG;
                for (unsigned n = unsigned(rng() % 4); n; --n) {
                    const uint64_t v = rng();
                    const uint8_t m = uint8_t(rng());
                    wr(x, win + x.roff, v, m);
                    for (int i = 0; i < 8 && !x.bad; ++i)
                        if ((m >> i) & 1) y.reg_want[x.roff + i] = uint8_t(v >> (8 * i));
                }
                x.refused += x.bad;
                ++x.wins;
                rd(x, win + x.roff);
                x.st = WIN_READ;
            }
            break;
        }
        case WIN_READ:
        case WIN_DMA: {
            uint64_t v = ~0ull;
            if (x.st == WIN_DMA || !x.bad) std::memcpy(&v, &y.reg_want[x.roff], 8);
            if (x.last != v) bad("window read", x.last, v);
            if (x.st == WIN_READ) { x.st = IDLE; break; }
            rd(x, REGS + 0x118);
            x.st = DMA_SEEN;
            break;
        }
        case DMA_SEEN:
            if (x.last & 1) { rd(x, REGS + 0x118); break; }
            if (!(x.last & 2) || bool(x.last & 4) != x.bad) bad("DMA status", x.last, x.bad);
            landed(x.pull ? x : y, x.pull ? 1 : 0, x.pull ? "memory after a pull" : "memory after a push");
            if (rng() & 1) { x.st = IDLE; break; }
            // ring, and look on the other side as its software would
            x.bell = rng();
            ++x.bells;
            wr(x, REGS + 0x20 + 8 * uint64_t(1 - p), x.bell);
            x.st = BELL_WAIT;
            break;
        case BELL_WAIT:
            if ((top->irq >> (1 - p)) & 1) {
                if (y.q.empty()) {                      // the peer's port is free: read its mailbox through it
                    const uint64_t keep = y.last;
                    rd(y, REGS + 0x40 + 8 * uint64_t(p));
                    while (!y.q.empty()) step();
                    if (y.last != x.bell) bad("mailbox", y.last, x.bell);
                    wr(y, REGS + 0x08, 1ull << p);
                    while (!y.q.empty()) step();
                    y.last = keep;
                    x.st = IDLE;
                }
            }
            break;
        }
    };
    for (int p = 0; p < 2; ++p) wr(d[p], REGS + 0x10, 0xF);          // doorbells interrupt
    const uint64_t limit = uint64_t(ops) * 20000;
    while (cycle < limit && (d[0].left || d[1].left || d[0].st || d[1].st || !d[0].q.empty() || !d[1].q.empty())) {
        advance(0);
        advance(1);
        step();
        if (cycle % 4000 == 0) grant = unsigned(4 + rng() % 97);
    }
    if (cycle >= limit) bad("traffic did not finish", uint64_t(d[0].st), uint64_t(d[1].st));
    grant = 100;
    for (int i = 0; i < 400; ++i) step();
    for (int p = 0; p < 2; ++p) {
        if (d[p].mem != d[p].want) bad("final memory", uint64_t(p));
        if (d[p].reg != d[p].reg_want) bad("final registers", uint64_t(p));
        rd(d[p], REGS + 0x08);
        step();
        if (bool(d[p].last & 0x40) != (d[1 - p].refused != 0)) bad("refused-access flag", d[p].last, d[1 - p].refused);
        if (d[p].last & 0x8F) bad("unexpected event", d[p].last);
    }

    // rate: an 8 KB push, memory answering at once
    Die& a = d[0];
    a.pull = false; a.src = RAM + 2 * Q; a.dst = RAM; a.len = Q / 2;
    std::memcpy(&d[1].want[0], &a.mem[2 * Q], Q / 2);
    start_dma(a);
    while (!a.q.empty()) step();
    const uint64_t t0 = cycle;
    auto finish = [&]() {
        do { rd(a, REGS + 0x118); while (!a.q.empty()) step(); } while ((a.last & 1) && cycle - t0 < 500000);
        return a.last;
    };
    if (finish() & 5) bad("long push", a.last);
    const double rate = double(Q / 2) / double(cycle - t0);
    landed(d[1], 0, "memory after the long push");

    // the link goes down in the middle: the DMA ends with an error, the window reads all ones
    start_dma(a);
    for (int i = 0; i < 60; ++i) step();
    top->up = 0;
    if ((finish() & 7) != 6) bad("DMA over a dead link", a.last);
    rd(a, WIN + 0x10000000);
    while (!a.q.empty()) step();
    if (a.last != ~0ull) bad("window over a dead link", a.last);

    std::printf("link %-5s %u pushes, %u pulls, %u doorbells, %u window tests, %u refused, %llu cycles; push %.1f bytes/cycle: %s\n",
                name.c_str(), d[0].pushes + d[1].pushes, d[0].pulls + d[1].pulls, d[0].bells + d[1].bells,
                d[0].wins + d[1].wins, d[0].refused + d[1].refused, (unsigned long long)cycle, rate, fails ? "FAIL" : "PASS");
    return fails ? 1 : 0;
}
