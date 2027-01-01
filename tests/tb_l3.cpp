// Random test of an L3 slice (rtl/agi/l3_slice.sv): reads, masked writes and
// atomics to a few lines that fight over a small cache, a memory that answers
// out of order, and a fabric that is not always ready. Every answer is compared
// with a memory that performs the requests in the order they were taken.
#include "Vl3_slice.h"
#include "verilated.h"

#include <array>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <map>
#include <memory>
#include <random>
#include <vector>

using Line = std::array<uint8_t, 64>;
static std::unique_ptr<Vl3_slice> t;
static std::map<uint32_t, Line> mem, want;             // the DRAM; the reference
struct Read { uint64_t at; unsigned tag; Line d; };
static std::vector<Read> flying;
static std::array<bool, 128> busy;
static std::array<Line, 128> expect;
static std::mt19937_64 g;
static uint64_t cycle = 0, answers = 0, together = 0;
static int slow_mem = 60, not_ready = 4;

static void die(const char* s) { std::printf("FAIL: %s (cycle %llu)\n", s, (unsigned long long)cycle); std::fflush(stdout); std::_Exit(1); }

// one cycle; true if the request was taken
static bool tick(bool v) {
    t->in_valid = v;
    t->out_rsp_ready = not_ready ? g() % not_ready != 0 : 1;
    t->hbm_ready = not_ready ? g() % not_ready != 0 : 1;
    t->hbm_rsp_valid = 0;
    std::vector<size_t> due;
    for (size_t i = 0; i < flying.size(); ++i) if (flying[i].at <= cycle) due.push_back(i);
    if (!due.empty()) {
        const size_t i = due[g() % due.size()];
        t->hbm_rsp_valid = 1; t->hbm_rsp_tag = flying[i].tag;
        std::memcpy(t->hbm_rsp_rdata.data(), flying[i].d.data(), 64);
        flying.erase(flying.begin() + long(i));
    }
    t->clk = 0; t->eval();
    const bool taken = v && t->in_ready;
    if (t->hbm_valid && t->hbm_ready) {
        Line& L = mem[t->hbm_addr];
        if (t->hbm_we) std::memcpy(L.data(), t->hbm_wdata.data(), 64);
        else {
            for (auto& r : flying) if (r.tag == t->hbm_tag) die("two reads with one tag");
            flying.push_back({cycle + 1 + g() % unsigned(slow_mem), t->hbm_tag, L});
            together = std::max<uint64_t>(together, flying.size());
        }
    }
    if (t->out_rsp_valid && t->out_rsp_ready) {
        const unsigned k = t->out_rsp_tag;
        if (!busy[k]) die("an answer nobody waits for");
        if (std::memcmp(expect[k].data(), t->out_rsp_rdata.data(), 64)) die("wrong data");
        busy[k] = false; ++answers;
    }
    t->clk = 1; t->eval();
    ++cycle;
    return taken;
}
static uint64_t amo(unsigned f, uint64_t a, uint64_t b, bool w) {
    const int64_t sa = w ? int32_t(a) : int64_t(a), sb = w ? int32_t(b) : int64_t(b);
    const uint64_t ua = w ? uint32_t(a) : a, ub = w ? uint32_t(b) : b;
    switch (f) {
    case 1: return b; case 0: return a + b; case 4: return a ^ b; case 12: return a & b; case 8: return a | b;
    case 16: return sa < sb ? a : b; case 20: return sa > sb ? a : b; case 24: return ua < ub ? a : b; default: return ua > ub ? a : b;
    }
}
static void request(uint32_t addr, int kind) {         // 0 read, 1 store, 2 any bytes, 3 whole line, 4 atomic
    unsigned tag = 0;
    if (kind == 0 || kind == 4) for (int n = 0; ; ++n) {
        for (tag = 0; tag < 128 && busy[tag]; ++tag) {}
        if (tag < 128) break;
        tick(false);
        if (n > 20000) die("no answer");
    }
    Line d; for (auto& b : d) b = uint8_t(g());
    uint64_t m = 0;
    static const unsigned F[] = {1, 0, 4, 12, 8, 16, 20, 24, 28};
    const unsigned f = F[g() % 9], dw = g() % 8;
    bool w = false;
    if (kind == 1) m = 0xFFull << (8 * dw);
    if (kind == 2) m = g() & g();
    if (kind == 3) m = ~0ull;
    if (kind == 4) { w = g() & 1; m = w ? 0xFull << (8 * dw + (g() & 1 ? 4 : 0)) : 0xFFull << (8 * dw); }
    t->in_we = kind != 0; t->in_addr = addr; t->in_wmask = m; t->in_tag = tag; t->in_amo = kind == 4 ? 32 | f : 0;
    std::memcpy(t->in_wdata.data(), d.data(), 64);
    for (int n = 0; !tick(true); ++n) if (n > 20000) die("request not taken");
    Line& L = want[addr];
    if (kind == 0 || kind == 4) { expect[tag] = L; busy[tag] = true; }
    if (kind == 4) {
        const unsigned at = unsigned(__builtin_ctzll(m)), n = w ? 4 : 8;
        uint64_t a = 0, b = 0;
        std::memcpy(&a, &L[at], n); std::memcpy(&b, &d[at], n);
        const uint64_t r = amo(f, a, b, w);
        std::memcpy(&L[at], &r, n);
    } else for (int i = 0; i < 64; ++i) if (m >> i & 1) L[size_t(i)] = d[size_t(i)];
}
static void drain() {
    for (int n = 0; ; ++n) {
        bool any = false;
        for (bool b : busy) any |= b;
        if (!any) return;
        tick(false);
        if (n > 20000) die("reads not answered");
    }
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    t = std::make_unique<Vl3_slice>();
    g.seed(argc > 1 ? std::stoull(argv[1]) : 1);
    t->rst_n = 0; tick(false); tick(false); t->rst_n = 1;
    const char* name[] = {"few lines", "one set", "wide", "mostly stores", "reads"};
    for (int p = 0; p < 5; ++p) {
        for (int i = 0; i < 60000; ++i) {
            uint32_t a = 0; int k = int(g() % 10);
            k = k < 5 ? 0 : k < 7 ? 1 : k == 7 ? 2 : k == 8 ? 3 : 4;
            switch (p) {
            case 0: a = g() % 6; break;
            case 1: a = 4 * (g() % 12) + 1; break;
            case 2: a = g() % 200; break;
            case 3: a = g() % 40; if (g() % 3) k = 1; break;
            default: a = g() % 64; if (g() % 8) k = 0;
            }
            if (i % 5000 == 0) { slow_mem = g() % 2 ? 200 : 5; not_ready = int(g() % 3) * 3; if (not_ready == 3) not_ready = 2; }
            request(a, k);
            if (g() % 100 == 0) for (uint64_t n = g() % 300; n; --n) tick(false);
        }
        drain();
        for (uint32_t a = 0; a < 200; ++a) request(a, 0);
        drain();
        std::printf("[PASS] L3 slice, %s: 60,000 requests\n", name[p]);
    }
    if (together < 4) die("too few misses at once");
    // speed: reads that all miss, a memory of 100 cycles; then hits
    slow_mem = 1; not_ready = 0;
    const uint64_t t0 = cycle;
    for (uint32_t i = 0; i < 2000; ++i) request(1000 + i, 0);
    drain();
    const uint64_t t1 = cycle;
    for (uint32_t i = 0; i < 8000; ++i) request(1000 + 1996 + i % 4, 0);
    drain();
    std::printf("[PASS] L3 slice: up to %llu misses in flight; %llu answers right; %.2f cycles per hit\n",
                (unsigned long long)together, (unsigned long long)answers, double(cycle - t1) / 8000);
    if (cycle - t1 > 12000 || t1 - t0 > 40000) die("too slow");
    t.reset();
}
