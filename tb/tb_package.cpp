// The whole package (Verilator): the CPU die and the AGI die each run a
// program out of their own memory; dies 2 and 3 are stubs.
//
//   Vboner_package +cpu=a.elf +agi=b.elf [+hbmlat=N] [+maxcycles=N]
//
// Passes when both programs report success and all twelve link directions have
// carried flits. The memory model is tb_agi.cpp's, one per real die.
#include "Vboner_package.h"
#include "verilated.h"

#include <array>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <fstream>
#include <memory>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <vector>

using Line = std::array<uint8_t, 64>;
static constexpr uint64_t RAM_BASE = 0x80000000ull;
static constexpr unsigned CAW = 36 - 6 - __builtin_ctz(TB_NCH);        // 64 GB a die

template <class T> static uint64_t field(const T& w, unsigned lo, unsigned n) {
    uint64_t v = 0;
    for (unsigned i = 0; i < n; ++i) {
        const unsigned b = lo + i;
        if constexpr (std::is_integral_v<T>) v |= ((uint64_t(w) >> b) & 1) << i;
        else v |= uint64_t((w[b / 32] >> (b % 32)) & 1u) << i;
    }
    return v;
}
template <class T> static void set_field(T& w, unsigned lo, unsigned n, uint64_t v) {
    for (unsigned i = 0; i < n; ++i) {
        const unsigned b = lo + i;
        const uint32_t x = uint32_t((v >> i) & 1);
        if constexpr (std::is_integral_v<T>) w = T((w & ~(T(1) << b)) | (T(x) << b));
        else w[b / 32] = (w[b / 32] & ~(1u << (b % 32))) | (x << (b % 32));
    }
}

struct Die {
    struct Pending { uint64_t ready; uint32_t tag; Line data; };
    std::string name, uart;
    unsigned tw = 0;
    std::unordered_map<uint64_t, Line> mem;
    std::deque<Pending> q[TB_NCH];
    bool done = false;
    uint64_t code = 0, cycles = 0;

    bool load(const std::string& path) {
        std::ifstream f(path, std::ios::binary);
        std::vector<uint8_t> b((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
        auto rd = [&](size_t off, unsigned n) {
            uint64_t v = 0;
            for (unsigned i = 0; i < n; ++i) v |= uint64_t(b.at(off + i)) << (8 * i);
            return v;
        };
        if (b.size() < 64 || b[0] != 0x7F || b[1] != 'E' || b[4] != 2) return false;
        const uint64_t phoff = rd(0x20, 8);
        for (unsigned i = 0, n = unsigned(rd(0x38, 2)); i < n; ++i) {
            const size_t ph = size_t(phoff) + 56 * i;
            if (rd(ph, 4) != 1) continue;
            const uint64_t off = rd(ph + 8, 8), pa = rd(ph + 24, 8) - RAM_BASE, sz = rd(ph + 32, 8);
            for (uint64_t k = 0; k < sz; ++k) mem[(pa + k) >> 6][(pa + k) & 63] = b.at(size_t(off + k));
        }
        return true;
    }
    template <class V, class T, class D> void answer(uint64_t cycle, V& valid, T& tag, D& data) {
        valid = 0;
        for (unsigned c = 0; c < TB_NCH; ++c) {
            if (q[c].empty() || q[c].front().ready > cycle) continue;
            valid |= V(1u << c);
            set_field(tag, c * tw, tw, q[c].front().tag);
            std::memcpy(reinterpret_cast<uint8_t*>(&data[0]) + 64 * c, q[c].front().data.data(), 64);
        }
    }
    template <class V, class A, class D, class M, class T>
    void take(uint64_t cycle, uint64_t lat, V valid, V we, const A& addr, const D& wdata, const M& wmask, const T& tag,
              V answered) {
        for (unsigned c = 0; c < TB_NCH; ++c) {
            if ((answered >> c) & 1) q[c].pop_front();
            if (!((valid >> c) & 1)) continue;
            Line& L = mem[field(addr, c * CAW, CAW) * TB_NCH + c];
            if ((we >> c) & 1) {
                const uint64_t m = field(wmask, c * 64, 64);
                const uint8_t* d = reinterpret_cast<const uint8_t*>(&wdata[0]) + 64 * c;
                for (unsigned i = 0; i < 64; ++i) if ((m >> i) & 1) L[i] = d[i];
            } else q[c].push_back({cycle + lat, uint32_t(field(tag, c * tw, tw)), L});
        }
    }
    uint8_t ready() const {
        uint8_t r = 0;
        for (unsigned c = 0; c < TB_NCH; ++c) if (q[c].size() < 64) r |= uint8_t(1u << c);
        return r;
    }
    void watch(uint64_t cycle, bool tx, uint8_t ch, bool exit, uint64_t xcode) {
        if (tx) uart += char(ch);
        if (exit && !done) { done = true; code = xcode; cycles = cycle; }
    }
};

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    uint64_t lat = 100, max_cycles = 20000000;
    std::string cpu_elf, agi_elf;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a.rfind("+cpu=", 0) == 0) cpu_elf = a.substr(5);
        else if (a.rfind("+agi=", 0) == 0) agi_elf = a.substr(5);
        else if (a.rfind("+hbmlat=", 0) == 0) lat = std::stoull(a.substr(8));
        else if (a.rfind("+maxcycles=", 0) == 0) max_cycles = std::stoull(a.substr(11));
    }
    Die cpu, agi;
    cpu.name = "CPU die"; cpu.tw = TB_CTW;
    agi.name = "AGI die"; agi.tw = TB_ATW;
    if (!cpu.load(cpu_elf) || !agi.load(agi_elf)) { std::printf("cannot load the programs\n"); return 1; }
    auto top = std::make_unique<Vboner_package>();
    top->rst_n = 0; top->clk = 0; top->eval();
    for (int i = 0; i < 4; ++i) { top->clk = 1; top->eval(); top->clk = 0; top->eval(); }
    top->rst_n = 1;

    uint64_t cycle = 0;
    bool failed = false;
    while (cycle < max_cycles && !(cpu.done && agi.done) && !failed) {
        top->c_hbm_req_ready = cpu.ready();
        top->a_hbm_req_ready = agi.ready();
        cpu.answer(cycle, top->c_hbm_rsp_valid, top->c_hbm_rsp_tag, top->c_hbm_rsp_rdata);
        agi.answer(cycle, top->a_hbm_rsp_valid, top->a_hbm_rsp_tag, top->a_hbm_rsp_rdata);
        top->clk = 0; top->eval();
        cpu.take(cycle, lat, uint8_t(top->c_hbm_req_valid & top->c_hbm_req_ready), uint8_t(top->c_hbm_req_we),
                 top->c_hbm_req_addr, top->c_hbm_req_wdata, top->c_hbm_req_wmask, top->c_hbm_req_tag, uint8_t(top->c_hbm_rsp_valid));
        agi.take(cycle, lat, uint8_t(top->a_hbm_req_valid & top->a_hbm_req_ready), uint8_t(top->a_hbm_req_we),
                 top->a_hbm_req_addr, top->a_hbm_req_wdata, top->a_hbm_req_wmask, top->a_hbm_req_tag, uint8_t(top->a_hbm_rsp_valid));
        top->clk = 1; top->eval();
        ++cycle;
        cpu.watch(cycle, top->c_uart_tx_valid, top->c_uart_tx_data, top->c_exit_valid, top->c_exit_code);
        agi.watch(cycle, top->a_uart_tx_valid, top->a_uart_tx_data, top->a_exit_valid, top->a_exit_code);
        failed = (cpu.done && cpu.code) || (agi.done && agi.code);
    }
    bool ok = true;
    for (Die* d : {&cpu, &agi}) {
        std::printf("%s", d->uart.c_str());
        const bool good = d->done && d->code == 0;
        if (!good && d->done) std::printf("%s: failure code %llu\n", d->name.c_str(), (unsigned long long)d->code);
        if (!good && !d->done) std::printf("%s: did not finish\n", d->name.c_str());
        ok = ok && good;
    }
    std::printf("flits each way:");
    static const char* pair[6] = {"0-1", "0-2", "0-3", "1-2", "1-3", "2-3"};
    for (int k = 0; k < 6; ++k) {
        const uint64_t f = top->link_flits[k][0], b = top->link_flits[k][1];
        std::printf("  %s %llu/%llu", pair[k], (unsigned long long)f, (unsigned long long)b);
        if (ok && (!f || !b)) { ok = false; std::printf(" (idle)"); }
    }
    std::printf("\n%llu cycles, memory latency %llu: %s\n", (unsigned long long)cycle, (unsigned long long)lat,
                ok ? "ALL TESTS PASSED" : "FAILED");
    return ok ? 0 : 1;
}
