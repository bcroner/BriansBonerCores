#include <chrono>
// BriansRISCV-256 CPU die testbench (Verilator), same model as tb_agi.cpp.
//
//   Vcpu_die +elf=prog.elf [+elf=...] [+hbmlat=N] [+maxcycles=N] [+verbose] [+progress=N]
//            [+type=script.txt]
//   (+type: a console session. Each time the program prints a shell prompt,
//   "# " at the start of a line, the next line of the file is typed into the UART)
//   (+progress: every N cycles, print cycles, instructions and speed on stderr)
//
// Each ELF runs on a fresh die: the image is placed in the HBM model, reset is
// released, and every hart starts in the boot ROM and jumps to 0x8000_0000.
// A run ends when the program writes the test-status device (pass/fail) or
// riscv-tests' tohost word; writes are watched on the die's write monitors
// (where they enter the L3), since a write-back L3 may never send them to HBM.
//
// HBM model: one per pseudo-channel port. Each takes one request per cycle
// (up to 64 queued), performs it in order, and answers a read after
// +hbmlat cycles (default 100), one answer per cycle.
#include "Vcpu_die.h"
#include "verilated.h"
#include "nvme_device.hpp"


#include <array>
#include <cstring>
#include <type_traits>
#include <cstdio>
#include <deque>
#include <fstream>
#include <memory>
#include <random>
#include <string>
#include <unordered_map>
#include <vector>

#ifndef TB_NCH
#define TB_NCH 4
#endif
#ifndef TB_CORES
#define TB_CORES 8
#endif
#ifndef TB_TW
#define TB_TW 4
#endif

using Line = std::array<uint8_t, 64>;

static constexpr uint64_t RAM_BASE = 0x80000000ull;

struct Memory {
    std::unordered_map<uint64_t, Line> lines;   // global line number -> bytes
    Line& line(uint64_t ln) {
        auto it = lines.find(ln);
        if (it == lines.end()) { Line z{}; it = lines.emplace(ln, z).first; }
        return it->second;
    }
    void write(uint64_t a, const void* p, size_t n) {
        const uint8_t* b = static_cast<const uint8_t*>(p);
        for (size_t i = 0; i < n; ++i) line((a - RAM_BASE) >> 6)[(a - RAM_BASE) & 63] = b[i], ++a;
    }
    void w64(uint64_t a, uint64_t v) { write(a, &v, 8); }
};

static bool load_elf(const std::string& path, Memory& mem, uint64_t& tohost) {
    std::ifstream f(path, std::ios::binary);
    if (!f) return false;
    std::vector<uint8_t> b((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    auto rd = [&](size_t off, unsigned n) {
        uint64_t v = 0;
        for (unsigned i = 0; i < n; ++i) v |= uint64_t(b.at(off + i)) << (8 * i);
        return v;
    };
    if (b.size() < 64 || b[0] != 0x7F || b[1] != 'E' || b[4] != 2) return false;
    uint64_t phoff = rd(0x20, 8), shoff = rd(0x28, 8);
    unsigned phnum = unsigned(rd(0x38, 2)), shnum = unsigned(rd(0x3C, 2));
    for (unsigned i = 0; i < phnum; ++i) {
        size_t ph = size_t(phoff) + 56 * i;
        if (rd(ph, 4) != 1) continue;
        uint64_t off = rd(ph + 8, 8), paddr = rd(ph + 24, 8), filesz = rd(ph + 32, 8);
        if (filesz) mem.write(paddr, &b.at(size_t(off)), size_t(filesz));
    }
    tohost = 0;
    for (unsigned i = 0; i < shnum; ++i) {
        size_t sh = size_t(shoff) + 64 * i;
        if (rd(sh + 4, 4) != 2) continue;
        uint64_t off = rd(sh + 24, 8), size = rd(sh + 32, 8);
        unsigned link = unsigned(rd(sh + 40, 4));
        uint64_t stroff = rd(size_t(shoff) + 64 * link + 24, 8);
        for (uint64_t s = 0; s + 24 <= size; s += 24) {
            const char* name = reinterpret_cast<const char*>(&b.at(size_t(stroff + rd(size_t(off + s), 4))));
            if (std::string(name) == "tohost") tohost = rd(size_t(off + s + 8), 8);
        }
    }
    return true;
}

struct Pending { uint64_t ready; uint32_t tag; Line data; };

// bit access to a Verilator port: a plain integer or a VlWide word array
template <class T> static uint32_t get_bit(const T& w, unsigned i) {
    if constexpr (std::is_integral_v<T>) return unsigned((uint64_t(w) >> i) & 1u);
    else return (w[i / 32] >> (i % 32)) & 1u;
}
template <class T> static void set_bit(T& w, unsigned i, unsigned v) {
    if constexpr (std::is_integral_v<T>) {
        if (v) w = T(w | (T(1) << i)); else w = T(w & ~(T(1) << i));
    } else {
        if (v) w[i / 32] |= (1u << (i % 32)); else w[i / 32] &= ~(1u << (i % 32));
    }
}
template <class T> static uint64_t get_field(const T& w, unsigned lo, unsigned n) {
    uint64_t v = 0;
    for (unsigned i = 0; i < n; ++i) v |= uint64_t(get_bit(w, lo + i)) << i;
    return v;
}

struct Result { bool pass = false; uint64_t cycles = 0; std::string why, uart; };

static uint64_t g_progress = 0;
static std::vector<std::string> g_type;
static bool g_nvme = false;
static unsigned g_noise = 0;
static std::string g_disk;

static Result run(const std::string& elf, uint64_t lat, uint64_t max_cycles, bool verbose) {
    Result r;
    Memory mem;
    uint64_t tohost = 0;
    if (!load_elf(elf, mem, tohost)) { r.why = "cannot load " + elf; return r; }
    auto top = std::make_unique<Vcpu_die>();
    std::vector<std::deque<Pending>> q(TB_NCH);
    uint64_t cycle = 0, last_progress = 0;
    uint64_t last_minstret = 0;
    size_t next_line = 0;
    std::deque<char> typing;
    std::unique_ptr<NvmeDevice> drive;
    if (g_nvme) {
        drive = std::make_unique<NvmeDevice>();
        drive->noise = g_noise;
        if (!g_disk.empty()) {
            std::ifstream f(g_disk, std::ios::binary);
            std::vector<char> b((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
            drive->disk.assign(b.begin(), b.end());
            drive->disk.resize((drive->disk.size() + 511) & ~size_t(511));
        }
    }
    std::string tail;                       // the console line being printed

    constexpr unsigned CAW = 35 - 6 - __builtin_ctz(TB_NCH);   // 32 GB of HBM

    top->rst_n = 0;
    top->clk = 0;
    for (int c = 0; c < TB_NCH; ++c) top->hbm_req_ready |= (1u << c);
    top->eval();
    for (int i = 0; i < 4; ++i) { top->clk = 1; top->eval(); top->clk = 0; top->eval(); }
    top->rst_n = 1;

    while (cycle < max_cycles) {
        // answers due this cycle (one per channel)
        top->hbm_rsp_valid = 0;
        for (int c = 0; c < TB_NCH; ++c) {
            if (!q[size_t(c)].empty() && q[size_t(c)].front().ready <= cycle) {
                const Pending& p = q[size_t(c)].front();
                top->hbm_rsp_valid |= (1u << c);
                for (unsigned i = 0; i < TB_TW; ++i) set_bit(top->hbm_rsp_tag, unsigned(c) * TB_TW + i, (p.tag >> i) & 1);
                for (unsigned byte = 0; byte < 64; ++byte)
                    for (unsigned k = 0; k < 8; ++k) set_bit(top->hbm_rsp_rdata, unsigned(c) * 512 + 8 * byte + k, (p.data[byte] >> k) & 1);
            }
        }
        top->uart_rx_valid = !typing.empty();
        if (!typing.empty()) top->uart_rx_data = uint8_t(typing.front());
        top->clk = 0;
        top->eval();
        if (!typing.empty() && top->uart_rx_ready) typing.pop_front();
        // requests taken at this edge (valid && ready)
        const uint32_t valid = uint32_t(get_field(top->hbm_req_valid, 0, TB_NCH)) & uint32_t(get_field(top->hbm_req_ready, 0, TB_NCH));
        for (int c = 0; c < TB_NCH; ++c) {
            if (!((valid >> c) & 1)) continue;
            const bool we = (top->hbm_req_we >> c) & 1;
            const uint64_t caddr = get_field(top->hbm_req_addr, unsigned(c) * CAW, CAW);
            const uint32_t tag = uint32_t(get_field(top->hbm_req_tag, unsigned(c) * TB_TW, TB_TW));
            const uint64_t ln = caddr * TB_NCH + uint64_t(c);
            Line& L = mem.line(ln);
            if (we) {
                for (unsigned byte = 0; byte < 64; ++byte)
                    if (get_bit(top->hbm_req_wmask, unsigned(c) * 64 + byte))
                        L[byte] = uint8_t(get_field(top->hbm_req_wdata, unsigned(c) * 512 + 8 * byte, 8));
            } else {
                q[size_t(c)].push_back({cycle + lat, tag, L});
            }
        }
        for (int c = 0; c < TB_NCH; ++c)
            if ((top->hbm_rsp_valid >> c) & 1) q[size_t(c)].pop_front();
        NvmeDevice::Phy phy;
        if (drive) phy = drive->step(top->phy_tx.data(), top->phy_recover);
        // writes entering the L3 at this edge: riscv-tests' tohost
        if (tohost)
            for (int c = 0; c < TB_NCH; ++c) {
                if (!((top->mon_wr >> c) & 1)) continue;
                const uint64_t ln = get_field(top->mon_addr, unsigned(c) * CAW, CAW) * TB_NCH + uint64_t(c);
                if ((tohost - RAM_BASE) >> 6 != ln) continue;
                const unsigned off = unsigned(tohost & 63);
                if (!get_bit(top->mon_wmask, unsigned(c) * 64 + off)) continue;
                const uint32_t v = uint32_t(get_field(top->mon_wdata, unsigned(c) * 512 + 8 * off, 32));
                if (v) {
                    r.pass = v == 1;
                    if (!r.pass) r.why = "tohost reports failure in test " + std::to_string(v >> 1);
                    r.cycles = cycle;
                    return r;
                }
            }
        // and stores that a core performs in a line it owns
        if (tohost)
            for (int c = 0; c < 2 * TB_CORES; ++c) {                 // two per core
                if (!get_bit(top->mon_st, unsigned(c))) continue;
                if (get_field(top->mon_st_addr, unsigned(c) * 64, 64) != (tohost & ~7ull)) continue;
                if (!get_bit(top->mon_st_mask, unsigned(c) * 8 + unsigned(tohost & 7))) continue;
                const uint32_t v = uint32_t(get_field(top->mon_st_data, unsigned(c) * 64 + 8 * unsigned(tohost & 7), 32));
                if (v) {
                    r.pass = v == 1;
                    if (!r.pass) r.why = "tohost reports failure in test " + std::to_string(v >> 1);
                    r.cycles = cycle;
                    return r;
                }
            }
        top->clk = 1;
        top->eval();
        ++cycle;
        if (drive) {                                    // changes after the edge, like everything registered
            top->phy_up = phy.up; top->phy_l0 = phy.l0; top->phy_rx_valid = phy.rx_valid;
            for (int i = 0; i < 4; ++i) top->phy_rx[i] = phy.rx[size_t(i)];
        }
        for (int c = 0; c < TB_NCH; ++c) {
            if (q[size_t(c)].size() >= 64) top->hbm_req_ready &= ~(1u << c);
            else top->hbm_req_ready |= (1u << c);
        }
        if (top->uart_tx_valid) {
            const char ch = char(top->uart_tx_data);
            r.uart += ch;
            if (ch == '\n' || ch == '\r') tail.clear(); else tail += ch;
            const bool prompt = tail.size() >= 2 && tail.compare(tail.size() - 2, 2, "# ") == 0 && tail.size() <= 6;
            if (prompt && typing.empty() && next_line < g_type.size())
                for (char k : g_type[next_line++] + "\n") typing.push_back(k);
            if (verbose) { std::putchar(char(top->uart_tx_data)); std::fflush(stdout); }
        }
        if (top->exit_valid) {
            r.pass = top->exit_code == 0;
            if (drive && verbose)
                std::printf("[drive] %llu commands, %llu read and %llu write requests, %llu damaged packets seen, %llu replays, %llu recoveries\n",
                            (unsigned long long)drive->n_cmds, (unsigned long long)drive->n_reads, (unsigned long long)drive->n_writes,
                            (unsigned long long)drive->n_bad, (unsigned long long)drive->n_replay, (unsigned long long)drive->n_recover);
            if (!r.pass) r.why = "test status reports failure code " + std::to_string(top->exit_code);
            r.cycles = cycle;
            return r;
        }
        uint64_t mi = 0;
        for (int h = 0; h < TB_CORES; ++h) mi += top->minstret[h];
        if (g_progress && cycle % g_progress == 0) {
            static auto t0 = std::chrono::steady_clock::now();
            const double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
            std::fprintf(stderr, "[progress] cycle %llu  instret %llu  IPC %.3f  %.0f s  %.0f cycles/s\n",
                         (unsigned long long)cycle, (unsigned long long)mi, cycle ? double(mi) / double(cycle) : 0.0,
                         s, s > 0 ? double(cycle) / s : 0.0);
        }
        if (mi != last_minstret) { last_minstret = mi; last_progress = cycle; }
        if (cycle - last_progress > 200000) { r.why = "no instruction retired for 200000 cycles"; r.cycles = cycle; return r; }
    }
    r.why = "cycle limit reached";
    r.cycles = cycle;
    return r;
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    std::vector<std::string> elfs;
    bool verbose = false;
    uint64_t lat = 100, max_cycles = 5000000;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a.rfind("+elf=", 0) == 0) elfs.push_back(a.substr(5));
        else if (a == "+verbose") verbose = true;
        else if (a.rfind("+hbmlat=", 0) == 0) lat = std::stoull(a.substr(8));
        else if (a.rfind("+maxcycles=", 0) == 0) max_cycles = std::stoull(a.substr(11));
        else if (a.rfind("+type=", 0) == 0) {
            std::ifstream f(a.substr(6));
            for (std::string l; std::getline(f, l);) g_type.push_back(l);
        }
        else if (a == "+nvme") g_nvme = true;
        else if (a.rfind("+disk=", 0) == 0) { g_nvme = true; g_disk = a.substr(6); }
        else if (a.rfind("+noise=", 0) == 0) g_noise = unsigned(std::stoul(a.substr(7)));
        else if (a.rfind("+progress=", 0) == 0) g_progress = std::stoull(a.substr(10));
    }
    int fails = 0;
    for (auto& e : elfs) {
        const Result r = run(e, lat, max_cycles, verbose);
        std::string name = e.substr(e.find_last_of('/') + 1);
        std::printf("%-28s %s  %llu cycles%s%s\n", name.c_str(), r.pass ? "PASS" : "FAIL", (unsigned long long)r.cycles,
                    r.why.empty() ? "" : "  ", r.why.c_str());
        if (!verbose && !r.uart.empty() && (r.uart.size() < 4000 || !r.pass)) std::printf("%s", r.uart.c_str());
        fails += !r.pass;
    }
    std::printf("%zu runs, %d failures\n", elfs.size(), fails);
    if (!fails) std::printf("ALL TESTS PASSED\n");
    return fails ? 1 : 0;
}
