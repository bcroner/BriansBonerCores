// Random formulas for the hardware CDCL solver (boner_cdcl_hbm_top), checked
// against brute force.
//
// Each formula is a list of implication edges (src literal -> dst literal)
// over variables 2..N, packed 16 to a 512-bit beat as the streamer reads them.
// An assignment satisfies the formula when every edge whose src literal holds
// also has its dst literal hold. For every formula the solver must say SAT
// exactly when brute force finds a model, and when it says SAT the model it
// reports (read through the assignment port) must satisfy every edge.
//
// Usage: Vcdclfuzz [+n=FORMULAS] [+seed=S] [+lat=CYCLES]
#include "Vboner_cdcl_hbm_top.h"
#include "verilated.h"

#include <array>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <memory>
#include <random>
#include <string>
#include <vector>

struct Edge { unsigned sv; bool st; unsigned dv; bool dt; };

static uint32_t pack(const Edge& e) {
    return (e.sv & 0xFFFu) | (e.st ? 1u << 12 : 0u) | ((e.dv & 0xFFFu) << 16) | (e.dt ? 1u << 28 : 0u);
}

static bool satisfies(const std::vector<Edge>& f, const std::vector<int>& val) {
    for (const Edge& e : f)
        if ((val[e.sv] == int(e.st)) && val[e.dv] != int(e.dt)) return false;
    return true;
}

// brute force over variables 2..n (n - 1 of them)
static bool brute(const std::vector<Edge>& f, unsigned n) {
    std::vector<int> val(n + 1, 0);
    const unsigned k = n - 1;
    for (uint64_t m = 0; m < (1ull << k); ++m) {
        for (unsigned i = 0; i < k; ++i) val[2 + i] = int((m >> i) & 1);
        if (satisfies(f, val)) return true;
    }
    return false;
}

struct Mem {
    std::vector<std::array<uint32_t, 16>> beats;
    std::deque<std::pair<uint64_t, uint32_t>> q;   // (ready cycle, beat index)
};

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    unsigned n_formulas = 300, seed = 1, lat = 1;
    uint64_t max_cycles = 2000000;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a.rfind("+n=", 0) == 0) n_formulas = unsigned(std::stoul(a.substr(3)));
        else if (a.rfind("+seed=", 0) == 0) seed = unsigned(std::stoul(a.substr(6)));
        else if (a.rfind("+lat=", 0) == 0) lat = unsigned(std::stoul(a.substr(5)));
        else if (a.rfind("+maxcycles=", 0) == 0) max_cycles = std::stoull(a.substr(11));
    }
    std::mt19937 rng(seed);
    auto top = std::make_unique<Vboner_cdcl_hbm_top>();
    uint64_t cycle = 0;
    Mem mem;

    auto tick = [&]() {
        top->hbm_req_ready = 1;
        top->hbm_rsp_valid = 0;
        for (int i = 0; i < 16; ++i) top->hbm_rsp_rdata[i] = 0;
        if (!mem.q.empty() && mem.q.front().first <= cycle) {
            top->hbm_rsp_valid = 1;
            const uint32_t b = mem.q.front().second;
            for (int i = 0; i < 16; ++i) top->hbm_rsp_rdata[i] = b < mem.beats.size() ? mem.beats[b][i] : 0;
        }
        top->clk = 0;
        top->eval();
        const bool took = top->hbm_req_valid && top->hbm_req_ready;
        const uint32_t addr = top->hbm_req_addr;
        const bool popped = top->hbm_rsp_valid;
        top->clk = 1;
        top->eval();
        if (popped) mem.q.pop_front();
        if (took) mem.q.push_back({cycle + lat, addr});
        ++cycle;
    };

    top->rst_n = 0;
    top->solve_start = 0;
    for (int i = 0; i < 4; ++i) tick();
    top->rst_n = 1;
    tick();

    unsigned fails = 0, nsat = 0, nunsat = 0, nbig = 0;
    uint64_t worst = 0;
    for (unsigned t = 0; t < n_formulas; ++t) {
        // a mix: small dense formulas (often UNSAT), sparse ones, and wide
        // ones that need more decision levels than the old 64-entry stack.
        // The wide ones are satisfied by the all-true assignment the solver
        // tries first, so they test the stack's depth rather than the search:
        // a random wide formula would take exponential time, since the search
        // backtracks chronologically and learns nothing (docs/INTEGRATION.md).
        const unsigned kind = t % 4;
        unsigned n = 3 + rng() % 12;                   // variables 2..n
        if (kind == 3) n = 70 + rng() % 200;
        const unsigned ne = kind == 0 ? n * (2 + rng() % 3)
                          : kind == 1 ? 1 + rng() % (n + 1)
                          : kind == 2 ? n + rng() % (2 * n)
                                      : n / 2 + rng() % n;
        std::vector<Edge> f;                           // the second formula is empty
        for (unsigned i = 0; t != 1 && i < ne; ++i) {
            Edge e{2 + unsigned(rng() % (n - 1)), bool(rng() & 1), 2 + unsigned(rng() % (n - 1)), bool(rng() & 1)};
            f.push_back(e);
        }
        bool want;
        if (kind != 3) want = brute(f, n);
        else {
            // every edge true -> true, so the all-true assignment is a model
            for (Edge& e : f) { e.st = true; e.dt = true; }
            want = true;
            ++nbig;
        }

        mem.beats.assign((f.size() + 15) / 16, {});
        for (size_t i = 0; i < f.size(); ++i) mem.beats[i / 16][i % 16] = pack(f[i]);

        top->num_vars = n;
        top->clause_base_addr = 0;
        top->clause_num_beats = uint16_t(mem.beats.size());
        top->solve_start = 1;
        uint64_t c0 = cycle;
        tick();                       // the flags of the last search clear when this one starts
        tick();
        while (top->solve_busy && cycle - c0 < max_cycles) tick();
        const bool got_sat = top->sat_found, got_unsat = top->unsat_proven;

        bool model_ok = true;
        if (got_sat) {
            std::vector<int> val(n + 1, 0);
            for (unsigned b = 0; b < 16; ++b) {
                top->asg_rd_bank = b;
                top->eval();
                for (unsigned i = 0; i < 256; ++i) {
                    const unsigned v = 256 * b + i;
                    if (v < 2 || v > n) continue;
                    const bool tr = (top->asg_trues[i / 32] >> (i % 32)) & 1;
                    const bool fa = (top->asg_falses[i / 32] >> (i % 32)) & 1;
                    if (tr == fa) model_ok = false;          // every variable gets exactly one value
                    val[v] = tr;
                }
            }
            model_ok = model_ok && satisfies(f, val);
        }
        const bool ok = (got_sat || got_unsat) && got_sat == want && model_ok;
        if (!ok) {
            ++fails;
            if (fails <= 10)
                std::printf("FAIL formula %u: vars 2..%u, %zu edges: want %s, got %s%s%s\n", t, n, f.size(),
                            want ? "SAT" : "UNSAT", got_sat ? "SAT" : got_unsat ? "UNSAT" : "no answer",
                            got_sat && !model_ok ? " (bad model)" : "",
                            top->search_overflow ? " (stack overflow)" : "");
        }
        if (cycle - c0 > worst) worst = cycle - c0;
        (want ? nsat : nunsat)++;
        top->solve_start = 0;
        for (int i = 0; i < 4; ++i) tick();
    }
    std::printf("%u formulas (%u SAT, %u UNSAT, %u with 70-270 variables), %u failures, %llu cycles, worst %llu\n",
                n_formulas, nsat, nunsat, nbig, fails, (unsigned long long)cycle, (unsigned long long)worst);
    if (!fails) std::printf("ALL TESTS PASSED\n");
    return fails ? 1 : 0;
}
