// Two die ports and the link between them (tb/link_pair.sv) under random
// traffic both ways at once: masked line writes, doorbells, copies with and
// without a doorbell, writes and copies outside RAM, and a slow reader of
// doorbells, all with a bus that grants at random.
//
// Checked:
//   * every doorbell arrives, in order, with its word;
//   * in the cycle a doorbell is taken, the far memory holds everything sent
//     before it and nothing sent after it, byte for byte (each side keeps a
//     model of the far memory and takes a snapshot per doorbell);
//   * nothing is written outside RAM, and each side's error flag says whether
//     something tried to;
//   * a request on the bus does not change until it is granted.
// Last, the link's rate is measured with a long copy and an always-ready bus.
//
// Usage: Vlink_pair [+seed=S] [+ops=N] [+name=...]
#include "Vlink_pair.h"
#include "verilated.h"

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <memory>
#include <random>
#include <string>
#include <vector>

static constexpr uint64_t REGS = 0x30000000, RAM = 0x80000000, SIZE = 0x10000;
// each memory: lines 0..511 are written by the far die, 512..1023 are copy sources
using Mem = std::vector<uint8_t>;

struct Op { bool wr; uint64_t off, val; };
struct Bell { uint64_t word; Mem snap; bool err; };

struct Side {
    Mem mem = Mem(SIZE, 0);
    std::deque<Op> q;                 // register accesses to do
    std::vector<uint64_t> held;       // the bus request being held
    unsigned left = 0;                // operations still to generate
    Mem far = Mem(SIZE, 0);           // model of the far memory
    bool far_err = false;             // the far side's flag must be set by now
    std::deque<Bell> bells;           // sent, not yet seen by the far side
    uint64_t seq = 0, got = 0;
    int poll = 0;                     // doorbell reader state
    uint64_t word = 0;
};

static int fails = 0;
static void bad(const char* what, uint64_t a = 0, uint64_t b = 0) {
    if (++fails <= 10) std::printf("  FAIL %s (%llx, %llx)\n", what, (unsigned long long)a, (unsigned long long)b);
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    unsigned seed = 1, ops = 3000;
    std::string name = "link";
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a.rfind("+seed=", 0) == 0) seed = unsigned(std::stoul(a.substr(6)));
        else if (a.rfind("+ops=", 0) == 0) ops = unsigned(std::stoul(a.substr(5)));
        else if (a.rfind("+name=", 0) == 0) name = a.substr(6);
    }
    std::mt19937_64 rng(seed);
    auto top = std::make_unique<Vlink_pair>();
    Side s[2];
    for (auto& x : s) {
        x.left = ops;
        for (uint64_t i = SIZE / 2; i < SIZE; ++i) x.mem[i] = uint8_t(rng());
    }
    top->rst_n = 0; top->clk = 0; top->eval();
    for (int i = 0; i < 4; ++i) { top->clk = 1; top->eval(); top->clk = 0; top->eval(); }
    top->rst_n = 1;

    uint64_t cycle = 0, n_exact = 0;
    bool exact = true;
    int grant = 40;                   // % chance of a bus grant
    bool issued[2] = {false, false};
    Op cur[2];

    auto step = [&](auto&& on_read) {
        for (int p = 0; p < 2; ++p) {
            issued[p] = !s[p].q.empty();
            if (issued[p]) cur[p] = s[p].q.front();
        }
        top->cfg_req = uint8_t(issued[0] | (issued[1] << 1));
        top->cfg_we = uint8_t((issued[0] && cur[0].wr) | ((issued[1] && cur[1].wr) << 1));
        for (int p = 0; p < 2; ++p)
            if (issued[p]) { top->cfg_addr[p] = REGS + cur[p].off; top->cfg_wdata[p] = cur[p].val; }
        top->clk = 0; top->m_gnt = 0; top->eval();
        uint8_t g = 0;
        for (int p = 0; p < 2; ++p) {
            if (!((top->m_req >> p) & 1)) { if (!s[p].held.empty()) bad("bus request withdrawn"); continue; }
            const bool we = (top->m_we >> p) & 1, line = (top->m_line >> p) & 1;
            const uint64_t a = top->m_addr[p];
            std::vector<uint64_t> now{we, line, a, we ? top->m_wdata[p] : 0, we ? top->m_wmask[p] : 0u};
            if (!s[p].held.empty() && s[p].held != now) bad("bus request changed", a, s[p].held[2]);
            s[p].held = now;
            if (a < RAM || a >= RAM + SIZE) { bad("bus access outside RAM", a); g |= uint8_t(1 << p); continue; }
            if (int(rng() % 100) >= grant) continue;
            g |= uint8_t(1 << p);
            if (we) {
                for (int b = 0; b < 8; ++b)
                    if ((top->m_wmask[p] >> b) & 1) s[p].mem[a - RAM + b] = uint8_t(top->m_wdata[p] >> (8 * b));
            } else std::memcpy(&top->m_rline[p][0], &s[p].mem[(a - RAM) & ~63ull], 64);
        }
        top->m_gnt = g;
        top->eval();
        for (int p = 0; p < 2; ++p) {
            if ((g >> p) & 1) s[p].held.clear();
            if (issued[p]) {
                if (!((top->cfg_ack >> p) & 1)) bad("register access not answered");
                s[p].q.pop_front();
                if (!cur[p].wr) on_read(p, cur[p].off, uint64_t(top->cfg_rdata[p]));
            }
        }
        const uint8_t before = top->irq;
        top->clk = 1; top->eval();
        ++cycle;
        // The interrupt rises as the port takes a doorbell, before it can write
        // anything sent after it: the memory must be exactly the model's.
        if (exact)
            for (int p = 0; p < 2; ++p)
                if (((top->irq & ~before) >> p) & 1) {
                    ++n_exact;
                    if (s[1 - p].bells.empty()) bad("an interrupt for no doorbell");
                    else if (std::memcmp(s[p].mem.data(), s[1 - p].bells.front().snap.data(), SIZE / 2))
                        bad("memory at a doorbell", uint64_t(p), s[1 - p].bells.front().word);
                }
    };

    // what a side sends next; `free` says its bank and its copy engine are idle
    auto gen = [&](Side& x) {
        const unsigned k = unsigned(rng() % 100);
        --x.left;
        auto wr = [&](uint64_t o, uint64_t v) { x.q.push_back({true, o, v}); };
        if (k < 45) {                                              // a masked line
            uint64_t ln = rng() % 512, mask = rng();
            if (k < 10) mask = ~0ull;
            if (k == 10) mask = 0;
            if (k == 11) mask = 0xFFull << (8 * (rng() % 8));
            const bool out = k >= 43;
            const uint64_t addr = out ? (k == 43 ? 0x0C000000 : RAM + SIZE) : RAM + 64 * ln;
            wr(0x100, addr);
            wr(0x110, 0);
            for (int d = 0; d < 8; ++d) {
                const uint64_t v = rng();
                wr(0x108, v);
                for (int b = 0; b < 8 && !out; ++b)
                    if ((mask >> (8 * d + b)) & 1) x.far[64 * ln + 8 * d + b] = uint8_t(v >> (8 * b));
            }
            wr(0x118, mask);
            wr(0x120, 1);
            if (out) x.far_err = true;
        } else if (k < 75 || x.left == 0) {                        // a doorbell
            const uint64_t w = (++x.seq << 32) | uint32_t(rng());
            wr(0x100, w);
            wr(0x120, 2);
            x.bells.push_back({w, x.far, x.far_err});
        } else {                                                   // a copy
            const uint64_t n = rng() % 12, src = 512 + rng() % 500, dst = rng() % 500;
            const bool ring = rng() & 1;
            wr(0x080, RAM + 64 * src);
            wr(0x088, RAM + 64 * dst);
            wr(0x090, n);
            if (ring) wr(0x098, (++x.seq << 32) | 0xD);
            wr(0x0A0, ring ? 3 : 1);
            std::memcpy(&x.far[64 * dst], &x.mem[64 * src], 64 * n);
            if (ring) x.bells.push_back({(x.seq << 32) | 0xD, x.far, x.far_err});
        }
    };

    for (auto& x : s) x.q.push_back({true, 0x010, 1});             // doorbells interrupt
    bool idle_seen[2][2] = {};        // [side][bank, engine]
    auto reads = [&](int p, uint64_t off, uint64_t v) {
        Side &x = s[p], &y = s[1 - p];
        if (off == 0x120) idle_seen[p][0] = !(v & 1);
        if (off == 0x0A0) idle_seen[p][1] = !(v & 1);
        if (off == 0x020) x.word = v;
        if (off == 0x008) {
            if (x.poll == 1 && (v & 1)) {
                x.poll = 2;
                if (y.bells.empty()) { bad("a doorbell nobody sent"); return; }
                if (bool((v >> 9) & 1) < y.bells.front().err) bad("error flag not set");
                if (((v >> 9) & 1) && !y.far_err) bad("error flag set for nothing");
                x.q.push_back({false, 0x020, 0});
            }
        }
    };
    // Drive. A sender waits for its bank and engine before each operation, so
    // the order of its flits is the order of its operations.
    const uint64_t limit = uint64_t(ops) * 4000;
    while (cycle < limit) {
        for (int p = 0; p < 2; ++p) {
            Side &x = s[p], &y = s[1 - p];
            if (!x.q.empty()) continue;
            if (x.poll == 2) {                                     // the word has been read
                const Bell& b = y.bells.front();
                if (x.word != b.word) bad("doorbell word", x.word, b.word);
                y.bells.pop_front();
                ++x.got;
                x.q.push_back({true, 0x008, 1});
                x.poll = 0;
                continue;
            }
            if (rng() % 100 < 30) {                                // the slow doorbell reader
                x.poll = 1;
                x.q.push_back({false, 0x008, 0});
            } else if (x.left) {
                if (idle_seen[p][0] && idle_seen[p][1]) { gen(x); idle_seen[p][0] = idle_seen[p][1] = false; }
                else { x.q.push_back({false, 0x120, 0}); x.q.push_back({false, 0x0A0, 0}); }
            }
        }
        step(reads);
        if (!s[0].left && !s[1].left && s[0].bells.empty() && s[1].bells.empty() && s[0].q.empty() && s[1].q.empty())
            break;
        if (cycle % 5000 == 0) grant = int(5 + rng() % 95);
    }
    if (cycle >= limit) bad("traffic did not finish");
    const uint64_t n_bells = s[0].seq + s[1].seq;
    if (n_exact != n_bells || s[0].got + s[1].got != n_bells) bad("doorbells seen", n_exact, n_bells);
    exact = false;
    grant = 100;
    auto quiet = [&](int n) { for (int i = 0; i < n; ++i) step([](int, uint64_t, uint64_t) {}); };
    quiet(3000);
    for (int p = 0; p < 2; ++p)
        if (std::memcmp(s[p].mem.data(), s[1 - p].far.data(), SIZE / 2)) bad("final memory", uint64_t(p));

    // a copy from outside RAM: no doorbell, both flags on the sender, nothing sent
    auto rd = [&](int p, uint64_t off) {
        uint64_t r = 0;
        s[p].q.push_back({false, off, 0});
        step([&](int, uint64_t, uint64_t v) { r = v; });
        return r;
    };
    auto wr = [&](int p, uint64_t off, uint64_t v) { s[p].q.push_back({true, off, v}); step([](int, uint64_t, uint64_t) {}); };
    wr(0, 0x008, 0x3FF); wr(1, 0x008, 0x3FF);
    const uint64_t f0 = top->flits[0];
    wr(0, 0x080, 0x10000000); wr(0, 0x088, RAM); wr(0, 0x090, 4); wr(0, 0x098, 7); wr(0, 0x0A0, 3);
    quiet(200);
    if (rd(0, 0x008) != 0x300) bad("copy from outside RAM: flags", rd(0, 0x008));
    if (rd(1, 0x008) != 0 || top->flits[0] != f0 || rd(0, 0x090) != 4) bad("copy from outside RAM: sent something");
    wr(0, 0x008, 0x3FF);
    wr(0, 0x0A0, 3 | (2 << 8));                                    // a link that is not there
    if (rd(0, 0x008) != 0x300 || rd(0, 0x0A0) != 0) bad("copy over a missing link");
    wr(0, 0x008, 0x3FF);

    // an event that is not enabled does not interrupt
    wr(1, 0x010, 0);
    wr(0, 0x100, 5); wr(0, 0x120, 2);
    quiet(200);
    if (rd(1, 0x008) != 1 || top->irq) bad("interrupt while disabled");
    wr(1, 0x008, 1);

    // rate: 256 lines, every bus request granted at once; the bell interrupts
    wr(1, 0x010, 1);
    wr(0, 0x080, RAM + SIZE / 2); wr(0, 0x090, 256); wr(0, 0x098, 99);
    const uint64_t t0 = cycle;
    wr(0, 0x0A0, 3);
    while (!(top->irq & 2) && cycle - t0 < 100000) quiet(1);
    const uint64_t dt = cycle - t0;
    if (!(top->irq & 2) || rd(1, 0x020) != 99) bad("bell interrupt");
    if (std::memcmp(&s[1].mem[0], &s[0].mem[SIZE / 2], 256 * 64)) bad("copied data");
    wr(1, 0x008, 1);
    quiet(1);
    if (top->irq) bad("interrupt not cleared");

    std::printf("link %-8s %u ops, %llu doorbells, %llu + %llu flits, %llu cycles; copy %.1f bytes/cycle: %s\n", name.c_str(),
                2 * ops, (unsigned long long)n_bells, (unsigned long long)top->flits[0], (unsigned long long)top->flits[1],
                (unsigned long long)cycle, 256.0 * 64 / double(dt), fails ? "FAIL" : "PASS");
    return fails ? 1 : 0;
}
