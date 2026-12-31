// Test of the Supercompute die on its own (rtl/pkg/sc_die.sv), with this
// program in the CPU die's place on the link: loads getfactors' 3SAT workers
// (sw/sc) and random instances into the die's memory, runs a lane, and checks
// every worker's answer for its partition by brute force.
//   tb_sc worker_sat3.bin [instances] [variables]
#include "Vsc_die.h"
#include "verilated.h"

#include <array>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fstream>
#include <iterator>
#include <memory>
#include <random>
#include <unordered_map>
#include <vector>

static constexpr unsigned NCH = 4, CAW = 27, RQ = 3 + 8 + 64 + 64 + 512, CP = 8 + 1 + 512;
static constexpr uint64_t RAM = 0x80000000ull, LANE0 = 0x10000;
using Line = std::array<uint32_t, 16>;
struct Pending { uint64_t at; Line d; unsigned tag; };
static std::unordered_map<uint64_t, Line> mem;
static std::array<std::deque<Pending>, NCH> q;
static std::unique_ptr<Vsc_die> t;
static uint64_t cycle = 0;
static std::deque<uint64_t> bells;

template <class T> static uint64_t get(const T& w, unsigned lo, unsigned n) {
    uint64_t v = 0;
    for (unsigned i = 0; i < n; ++i) v |= uint64_t((w[(lo + i) / 32] >> ((lo + i) % 32)) & 1u) << i;
    return v;
}
template <class T> static void put(T& w, unsigned lo, unsigned n, uint64_t v) {
    for (unsigned i = 0; i < n; ++i) { const uint32_t b = 1u << ((lo + i) % 32); if (v >> i & 1) w[(lo + i) / 32] |= b; else w[(lo + i) / 32] &= ~b; }
}
static void die(const char* s) { std::printf("FAIL: %s (cycle %llu)\n", s, (unsigned long long)cycle); std::fflush(stdout); std::_Exit(1); }

static bool got_cpl;
static Line cpl;
static bool cpl_err;
static void tick() {                             // inputs are set; afterwards the outputs of the next cycle hold
    t->hbm_rsp_valid = 0;
    for (unsigned c = 0; c < NCH; ++c)
        if (!q[c].empty() && q[c].front().at <= cycle) { t->hbm_rsp_valid |= 1u << c; t->hbm_rsp_tag = (t->hbm_rsp_tag & ~(7u << (3 * c))) | q[c].front().tag << (3 * c); for (unsigned i = 0; i < 16; ++i) t->hbm_rsp_rdata[c * 16 + i] = q[c].front().d[i]; }
    t->clk = 0; t->eval();
    for (unsigned c = 0; c < NCH; ++c) {
        if (t->hbm_rsp_valid >> c & 1) q[c].pop_front();
        if (!(t->hbm_req_valid >> c & 1)) continue;
        Line& L = mem[get(t->hbm_req_addr, c * CAW, CAW) * NCH + c];
        if (t->hbm_req_we >> c & 1) {
            for (unsigned i = 0; i < 64; ++i)
                if (get(t->hbm_req_wmask, c * 64 + i, 1)) reinterpret_cast<uint8_t*>(L.data())[i] = uint8_t(t->hbm_req_wdata[c * 16 + i / 4] >> (8 * (i % 4)));
        } else q[c].push_back({cycle + 60, L, unsigned(t->hbm_req_tag >> (3 * c) & 7)});
    }
    got_cpl = t->tcpl_valid & 1;
    if (got_cpl) { for (unsigned i = 0; i < 16; ++i) cpl[i] = t->tcpl[i]; cpl_err = t->tcpl[16] & 1; }
    if ((t->treq_valid & 1) && get(t->treq, RQ - 3, 3) == 4) bells.push_back(get(t->treq, 0, 64));
    t->clk = 1; t->eval();
    ++cycle;
}
// one packet to the die; its answer if it has one
static Line send(unsigned op, uint64_t addr, uint64_t mask, const void* d, size_t n, bool wait) {
    for (unsigned i = 0; i < RQ; i += 32) put(t->rreq, i, std::min(32u, RQ - i), 0);
    if (d) for (size_t i = 0; i < n; ++i) put(t->rreq, unsigned(8 * i), 8, static_cast<const uint8_t*>(d)[i]);
    put(t->rreq, 512, 64, mask); put(t->rreq, 576, 64, addr); put(t->rreq, 640, 8, 1); put(t->rreq, 648, 3, op);
    t->rreq_valid = 1;
    for (int i = 0;; ++i) {
        t->clk = 0; t->eval();
        const bool ok = t->rreq_ready & 1;
        tick();
        if (ok) break;
        if (i > 100000) die("packet not taken");
    }
    t->rreq_valid = 0;
    for (int i = 0; wait && !got_cpl; ++i) { tick(); if (i > 100000) die("no answer"); }
    if (wait && cpl_err) die("refused");
    return cpl;
}
static void copy_in(uint64_t a, const void* d, size_t n) {
    for (size_t i = 0; i < n; i += 64) { const size_t k = std::min<size_t>(64, n - i); send(0, a + i, k == 64 ? ~0ull : (1ull << k) - 1, static_cast<const uint8_t*>(d) + i, k, false); }
}
static uint64_t reg(uint64_t off) { const Line l = send(3, off, 0xFF, nullptr, 0, true); return uint64_t(l[1]) << 32 | l[0]; }
static void reg_wr(uint64_t off, uint64_t v) { send(2, off, 0xFF, &v, 8, false); }

int main(int argc, char** argv) {
    if (argc < 2) return 2;
    const int rounds = argc > 2 ? std::atoi(argv[2]) : 6;
    const unsigned n = argc > 3 ? unsigned(std::atoi(argv[3])) : 8;
    std::ifstream f(argv[1], std::ios::binary);
    std::vector<char> prog((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    if (prog.empty() || prog.size() > 0x7C0) die("worker program");
    t = std::make_unique<Vsc_die>();
    t->rst_n = 0; t->link_up = 1; t->hbm_req_ready = 15; t->treq_ready = 1; t->tcpl_ready = 1;
    for (int i = 0; i < 6; ++i) tick();
    t->rst_n = 1;
    for (int i = 0; i < 20; ++i) tick();
    if ((reg(0x100) >> 16) != 16) die("INFO");

    std::mt19937_64 g(5);
    int sat = 0, unsat = 0;
    for (int r = 0; r < rounds; ++r) {
        struct { uint32_t vars, clauses, chops, workers; uint64_t pad[2]; int16_t lit[120][4]; } inst{};
        inst.vars = n; inst.chops = 4; inst.workers = 16; inst.clauses = n * (r & 1 ? 7 : 4);
        for (uint32_t c = 0; c < inst.clauses; ++c) {
            int v[3];
            do { for (int& x : v) x = int(g() % n); } while (v[0] == v[1] || v[1] == v[2] || v[0] == v[2]);
            for (int j = 0; j < 3; ++j) inst.lit[c][j] = int16_t(g() & 1 ? v[j] + 1 : -v[j] - 1);
        }
        auto ok = [&](uint64_t z) {
            for (uint32_t c = 0; c < inst.clauses; ++c) {
                bool s = false;
                for (int j = 0; j < 3; ++j) { const int l = inst.lit[c][j]; s |= (z >> (std::abs(l) - 1) & 1) == (l > 0); }
                if (!s) return false;
            }
            return true;
        };
        reg_wr(LANE0, 0);
        const uint64_t zero[8] = {}, none[16] = {~0ull, ~0ull, ~0ull, ~0ull, ~0ull, ~0ull, ~0ull, ~0ull, ~0ull, ~0ull, ~0ull, ~0ull, ~0ull, ~0ull, ~0ull, ~0ull};
        copy_in(RAM, prog.data(), prog.size());
        copy_in(RAM + 0x7C0, zero, 64);
        copy_in(RAM + 0x10800, &inst, sizeof inst);
        copy_in(RAM + 0x11000, none, 128);
        copy_in(RAM + 0x11800, zero, 64); copy_in(RAM + 0x11840, zero, 64);
        reg_wr(LANE0 + 0x18, 0xFFFF);
        reg_wr(LANE0 + 0x08, RAM);
        reg_wr(LANE0 + 0x28, 4);                 // after loading: held workers keep asking for their first line
        while (reg(LANE0 + 0x10) >> 16 & 1) {}
        bells.clear();
        const uint64_t t0 = cycle;
        reg_wr(LANE0, 0xFFFF);
        while (reg(LANE0 + 0x18) != 0xFFFF) { for (int i = 0; i < 200; ++i) tick(); if (cycle - t0 > 20000000) die("the workers do not finish"); }
        const uint64_t dt = cycle - t0;
        if (bells.empty() || !(bells.front() >> 16 & 1)) die("no doorbell");
        int found = 0;
        for (unsigned w = 0; w < 16; ++w) {
            const Line l = send(1, RAM + 0x11000 + (w / 8) * 64, 0, nullptr, 0, true);
            const uint64_t v = uint64_t(l[w % 8 * 2 + 1]) << 32 | l[w % 8 * 2];
            bool any = false;                                       // is there one in this worker's partition?
            for (uint64_t z = 0; z < 1ull << (n - 4); ++z) any |= ok(uint64_t(w) << (n - 4) | z);
            if (any != (v >> 63 != 0)) die("a worker's verdict is wrong");
            if (any && (!ok(v & ((1ull << n) - 1)) || (v & ((1ull << n) - 1)) >> (n - 4) != w)) die("a witness is wrong");
            if (!any && v != 0) die("a worker's answer is wrong");
            found += any;
        }
        std::printf("[PASS] Supercompute die, %u variables, %u clauses: %2d of 16 workers found a solution, %llu cycles\n", n, inst.clauses, found, (unsigned long long)dt);
        std::fflush(stdout);
        (found ? sat : unsat)++;
    }
    t.reset();
    if (!sat || !unsat) { std::printf("FAIL: want both satisfiable and unsatisfiable instances\n"); return 1; }
}
