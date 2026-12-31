// Package testbench (Verilator): all four dies and their links.
//
//   Vbonercores_pkg +cpu=host.elf [+agi=firmware.elf] [+hbmlat=N] [+maxcycles=N]
//
// The CPU and AGI dies each get their own memory model (one queue per
// pseudo-channel, in order, +hbmlat cycles) with their own program in it, as
// their boot loaders would leave it. The host program ends the run through the
// CPU die's test-status device. Console output of the AGI die is marked.
#include "Vbonercores_pkg.h"
#include "verilated.h"

#include <array>
#include <cstdio>
#include <cstring>
#include <deque>
#include <fstream>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

using Line = std::array<uint32_t, 16>;
static constexpr uint64_t RAM_BASE = 0x80000000ull;
static constexpr unsigned NCH = 4, CAW = 27;      // 32 GB over 4 pseudo-channels

static uint64_t field(const uint32_t* w, unsigned lo, unsigned n) {
    uint64_t v = 0;
    for (unsigned i = 0; i < n; ++i) v |= uint64_t((w[(lo + i) / 32] >> ((lo + i) % 32)) & 1u) << i;
    return v;
}

struct Pending { uint64_t ready; uint32_t tag; Line data; };

struct Memory {
    std::unordered_map<uint64_t, Line> lines;
    std::array<std::deque<Pending>, NCH> q;

    bool load(const std::string& path) {
        std::ifstream f(path, std::ios::binary);
        std::vector<char> b((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
        if (b.size() < 64 || std::memcmp(b.data(), "\177ELF\2", 5) != 0) return false;
        auto rd = [&](size_t o, unsigned n) { uint64_t v = 0; std::memcpy(&v, &b.at(o), n); return v; };
        const uint64_t ph = rd(0x20, 8);
        for (unsigned i = 0; i < rd(0x38, 2); ++i) {
            const size_t p = size_t(ph) + 56 * i;
            if (rd(p, 4) != 1) continue;
            const uint64_t off = rd(p + 8, 8), pa = rd(p + 24, 8), n = rd(p + 32, 8);
            for (uint64_t k = 0; k < n; ++k) {
                const uint64_t a = pa + k - RAM_BASE;
                reinterpret_cast<uint8_t*>(lines[a >> 6].data())[a & 63] = uint8_t(b.at(size_t(off + k)));
            }
        }
        return true;
    }

    // one die's memory ports; tags are at most 4 bits here
    template <class V1, class VA, class VD, class VM, class VT, class R1, class RT, class RD>
    void answer(uint64_t cycle, R1& rsp_valid, RT& rsp_tag, RD& rsp_rdata, unsigned tw) {
        rsp_valid = 0;
        for (unsigned c = 0; c < NCH; ++c)
            if (!q[c].empty() && q[c].front().ready <= cycle) {
                const Pending& p = q[c].front();
                rsp_valid = R1(rsp_valid | (1u << c));
                rsp_tag = RT((rsp_tag & ~(((1u << tw) - 1) << (c * tw))) | (p.tag << (c * tw)));
                for (unsigned i = 0; i < 16; ++i) rsp_rdata[c * 16 + i] = p.data[i];
            }
    }
    template <class V1, class VA, class VD, class VM, class VT, class R1>
    void take(uint64_t cycle, uint64_t lat, const V1& valid, const V1& we, const VA& addr, const VD& wdata,
              const VM& wmask, const VT& tag, unsigned tw, const R1& rsp_valid) {
        for (unsigned c = 0; c < NCH; ++c) {
            if ((rsp_valid >> c) & 1) q[c].pop_front();
            if (!((valid >> c) & 1)) continue;
            Line& L = lines[field(addr.data(), c * CAW, CAW) * NCH + c];
            if ((we >> c) & 1) {
                uint8_t* d = reinterpret_cast<uint8_t*>(L.data());
                for (unsigned i = 0; i < 64; ++i)
                    if ((wmask[(c * 64 + i) / 32] >> ((c * 64 + i) % 32)) & 1)
                        d[i] = uint8_t(wdata[c * 16 + i / 4] >> (8 * (i % 4)));
            } else q[c].push_back({cycle + lat, uint32_t((tag >> (c * tw)) & ((1u << tw) - 1)), L});
        }
    }
};

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    std::string cpu, agi;
    uint64_t lat = 100, max_cycles = 20000000;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a.rfind("+cpu=", 0) == 0) cpu = a.substr(5);
        else if (a.rfind("+agi=", 0) == 0) agi = a.substr(5);
        else if (a.rfind("+hbmlat=", 0) == 0) lat = std::stoull(a.substr(8));
        else if (a.rfind("+maxcycles=", 0) == 0) max_cycles = std::stoull(a.substr(11));
    }
    Memory mc, ma;
    if (!mc.load(cpu) || (!agi.empty() && !ma.load(agi))) { std::printf("cannot load the programs\n"); return 1; }

    auto top = std::make_unique<Vbonercores_pkg>();
    constexpr unsigned CTW = 2, ATW = 3;              // $clog2(2 cores + 1), $clog2(4 RZN lanes + 3)
    top->cpu_req_ready = (1u << NCH) - 1;
    top->agi_req_ready = (1u << NCH) - 1;
    top->die_on = 0xF;                                 // and no package 2: x_up stays 0
    top->rst_n = 0;
    for (int i = 0; i < 8; ++i) { top->clk = !top->clk; top->eval(); }
    top->clk = 0;
    top->rst_n = 1;

    bool pass = false, ended = false, line_start = true;
    uint64_t cycle = 0;
    for (; cycle < max_cycles && !ended; ++cycle) {
        auto answer = [&](Memory& m, auto& v, auto& t, auto& d, unsigned tw) {
            m.answer<int, int, int, int, int>(cycle, v, t, d, tw);
        };
        answer(mc, top->cpu_rsp_valid, top->cpu_rsp_tag, top->cpu_rsp_rdata, CTW);
        answer(ma, top->agi_rsp_valid, top->agi_rsp_tag, top->agi_rsp_rdata, ATW);
        top->clk = 0;
        top->eval();
        mc.take(cycle, lat, top->cpu_req_valid, top->cpu_req_we, top->cpu_req_addr, top->cpu_req_wdata,
                top->cpu_req_wmask, top->cpu_req_tag, CTW, top->cpu_rsp_valid);
        ma.take(cycle, lat, top->agi_req_valid, top->agi_req_we, top->agi_req_addr, top->agi_req_wdata,
                top->agi_req_wmask, top->agi_req_tag, ATW, top->agi_rsp_valid);
        top->clk = 1;
        top->eval();
        if (top->cpu_tx_valid) { std::putchar(top->cpu_tx_data); std::fflush(stdout); }
        if (top->agi_tx_valid) {
            if (line_start) std::printf("[AGI die] ");
            std::putchar(top->agi_tx_data);
            line_start = top->agi_tx_data == '\n';
        }
        if (top->exit_valid) { ended = true; pass = top->exit_code == 0; }
    }
    if (!ended) std::printf("cycle limit reached (host retired %llu, AGI %llu instructions)\n",
                            (unsigned long long)top->cpu_minstret0, (unsigned long long)top->agi_minstret0);
    std::printf("package test %s  %llu cycles\n", pass ? "PASS" : "FAIL", (unsigned long long)cycle);
    if (pass) std::printf("ALL TESTS PASSED\n");
    return pass ? 0 : 1;
}
