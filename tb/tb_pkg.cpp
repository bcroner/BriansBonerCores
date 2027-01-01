// Package testbench (Verilator): all four dies and their links.
//
//   Vbonercores_pkg +cpu=host.elf [+agi=firmware.elf] [+maxcycles=N]
//
// Every die gets its own DRAM, one model per pseudo-channel, and the CPU die an
// NVMe drive (tb/nvme_device.hpp); the CPU and AGI dies' hold their programs, as their boot
// loaders would leave them. The host program ends the run through the
// CPU die's test-status device. Console output of the AGI die is marked.
#include "Vbonercores_pkg.h"
#include "verilated.h"

#include "dram.hpp"
#include "nvme_device.hpp"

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

// one die's memory: a DRAM model per pseudo-channel (tb/dram.hpp), which checks the
// controllers' commands against the timing rules
struct Memory {
    std::array<Dram, NCH> ch;
    static constexpr unsigned CW = 330;                 // bits of dram_cmd_t

    Memory() { for (auto& c : ch) c.row_bits = CAW - 8; }
    Line& line(uint64_t n) { Dram& d = ch[n % NCH]; return d.lines[d.where(n / NCH)]; }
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
                reinterpret_cast<uint8_t*>(line(a >> 6).data())[a & 63] = uint8_t(b.at(size_t(off + k)));
            }
        }
        return true;
    }
    // before the clock edge: the commands of this cycle
    template <class C> void take(int64_t now, const C& cmd) {
        for (unsigned c = 0; c < NCH; ++c) {
            const uint32_t* w = cmd.data();
            const unsigned o = c * CW;
            uint32_t data[8] = {};
            DramCmd x;
            const uint32_t top = uint32_t(field(w, o + 297, 2)), row = uint32_t(field(w, o + 327, 3));
            x.wvalid = field(w, o + 288, 1);
            x.ccmd = top; x.rcmd = row;
            if (top) { x.col = unsigned(field(w, o + 289, 4)); x.cbank = unsigned(field(w, o + 293, 4)); }
            if (row) { x.row = field(w, o + 299, 24); x.rbank = unsigned(field(w, o + 323, 4)); }
            if (x.wvalid) {
                for (unsigned i = 0; i < 8; ++i) data[i] = uint32_t(field(w, o + 32 * i, 32));
                x.wmask = uint32_t(field(w, o + 256, 32));
            }
            x.wdata = data;
            ch[c].step(now, x);
        }
    }
    // after it: the read data of the next one
    template <class V, class D> void answer(int64_t now, V& valid, D& data) {
        valid = 0;
        for (unsigned c = 0; c < NCH; ++c)
            if (const uint32_t* b = ch[c].read_beat(now)) {
                valid = V(valid | (1u << c));
                for (unsigned i = 0; i < 8; ++i) data[c * 8 + i] = b[i];
            }
    }
};

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    std::string cpu, agi;
    uint64_t max_cycles = 20000000;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a.rfind("+cpu=", 0) == 0) cpu = a.substr(5);
        else if (a.rfind("+agi=", 0) == 0) agi = a.substr(5);
        else if (a.rfind("+maxcycles=", 0) == 0) max_cycles = std::stoull(a.substr(11));
    }
    auto mem = std::make_unique<std::array<Memory, 4>>();
    auto& [mc, ma, ms, mn] = *mem;
    NvmeDevice drive;
    for (size_t i = 0; i < drive.disk.size(); ++i) drive.disk[i] = uint8_t(i * 7 + (i >> 9));     // pkg_test.c knows this pattern
    if (!mc.load(cpu) || (!agi.empty() && !ma.load(agi))) { std::printf("cannot load the programs\n"); return 1; }

    auto top = std::make_unique<Vbonercores_pkg>();
    top->mem_phy_ready = 1;
    top->rst_n = 0;
    for (int i = 0; i < 8; ++i) { top->clk = !top->clk; top->eval(); }
    top->clk = 0;
    top->rst_n = 1;

    bool pass = false, ended = false, line_start = true;
    uint64_t cycle = 0;
    for (; cycle < max_cycles && !ended; ++cycle) {
        top->clk = 0;
        top->eval();
        const int64_t now = int64_t(cycle);
        mc.take(now, top->cpu_mem_cmd); ma.take(now, top->agi_mem_cmd); ms.take(now, top->sc_mem_cmd); mn.take(now, top->arch_mem_cmd);
        const NvmeDevice::Phy phy = drive.step(top->nvme_phy_tx.data(), top->nvme_phy_recover);
        top->clk = 1;
        top->eval();
        mc.answer(now + 1, top->cpu_mem_rd_valid, top->cpu_mem_rd_data); ma.answer(now + 1, top->agi_mem_rd_valid, top->agi_mem_rd_data);
        ms.answer(now + 1, top->sc_mem_rd_valid, top->sc_mem_rd_data); mn.answer(now + 1, top->arch_mem_rd_valid, top->arch_mem_rd_data);
        top->nvme_phy_up = phy.up; top->nvme_phy_l0 = phy.l0; top->nvme_phy_rx_valid = phy.rx_valid;
        for (size_t i = 0; i < 4; ++i) top->nvme_phy_rx[i] = phy.rx[i];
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
