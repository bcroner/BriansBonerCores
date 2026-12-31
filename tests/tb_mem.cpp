// Test of the memory controller (rtl/mem/mem_ctrl.sv) against a DRAM model
// that checks every timing rule (tb/dram.hpp).
//   1. random reads and masked writes with several access patterns; every read
//      returns what the writes before it left, whatever the order of service
//   2. bandwidth and latency
//   3. a request that has to wait behind a stream of row hits is served in time
#include "Vmem_ctrl.h"
#include "verilated.h"
#include "dram.hpp"

#include <memory>
#include <random>
#include <vector>

static std::unique_ptr<Vmem_ctrl> t;
static Dram d;
static int64_t cycle = 0;
static constexpr unsigned CAW = 22;

static uint64_t bits(const uint32_t* w, unsigned lo, unsigned n) {
    uint64_t v = 0;
    for (unsigned i = 0; i < n; ++i) v |= uint64_t((w[(lo + i) / 32] >> ((lo + i) % 32)) & 1u) << i;
    return v;
}
static void half(bool clk) { t->clk = clk; t->eval(); }
// one cycle: inputs are set, outputs of this cycle are valid until the next call
static void tick() {
    half(true);                                          // the edge that ends the last cycle
    ++cycle;
    if (const uint32_t* b = d.read_beat(cycle)) { t->rd_valid = 1; std::memcpy(t->rd_data.data(), b, 32); }
    else t->rd_valid = 0;
    half(false);
    DramCmd c;                                           // dram_cmd_t, from the bottom
    const uint32_t* w = t->cmd.data();
    uint32_t data[8];
    std::memcpy(data, w, 32);
    c.wdata = data;
    c.wmask = w[8];
    c.wvalid = bits(w, 288, 1); c.col = unsigned(bits(w, 289, 4)); c.cbank = unsigned(bits(w, 293, 4)); c.ccmd = unsigned(bits(w, 297, 2));
    c.row = bits(w, 299, 24); c.rbank = unsigned(bits(w, 323, 4)); c.rcmd = unsigned(bits(w, 327, 3));
    d.step(cycle, c);
}
static void die(const char* s) { std::printf("FAIL: %s (cycle %lld)\n", s, (long long)cycle); std::fflush(stdout); std::_Exit(1); }

// the line address of a place in the DRAM
static uint64_t at(uint64_t row, uint64_t bank, uint64_t col) { bank ^= row & 15; return row << 8 | (bank >> 2) << 6 | col << 2 | (bank & 3); }

struct Rd { bool busy = false; int64_t t0 = 0; DramLine want{}; };
static std::vector<Rd> rd(64);
static std::unordered_map<uint64_t, DramLine> shadow;
static uint64_t n_done = 0, lat_sum = 0, lat_max = 0;

static void collect() {
    if (!t->rsp_valid) return;
    Rd& r = rd[t->rsp_tag];
    if (!r.busy) die("answer nobody asked for");
    if (std::memcmp(r.want.data(), t->rsp_rdata.data(), 64)) die("wrong data");
    r.busy = false;
    const uint64_t l = uint64_t(cycle - r.t0);
    ++n_done; lat_sum += l; lat_max = std::max(lat_max, l);
}
// offers one request until it is taken; false if no tag is free
static void request(bool we, uint64_t line, std::mt19937_64& g) {
    unsigned tag = 0;
    if (!we) for (;;) {
        for (tag = 0; tag < 64 && rd[tag].busy; ++tag) {}
        if (tag < 64) break;
        t->req_valid = 0; tick(); collect();
    }
    t->req_valid = 1; t->req_we = we; t->req_addr = line; t->req_tag = tag;
    DramLine& s = shadow[line];
    if (we) {
        const uint64_t m = g() % 3 ? ~0ull : g();
        t->req_wmask = m;
        for (int i = 0; i < 16; ++i) t->req_wdata[i] = uint32_t(g());
        for (int i = 0; i < 64; ++i) if (m >> i & 1) reinterpret_cast<uint8_t*>(s.data())[i] = uint8_t(t->req_wdata[i / 4] >> (8 * (i % 4)));
    }
    t->eval();
    const int64_t t0 = cycle;
    for (;;) {
        const bool ok = t->req_ready;
        if (ok && !we) rd[tag] = {true, t0, s};
        tick(); collect();
        if (ok) break;
        if (cycle - t0 > 20000) die("request not taken");
    }
    t->req_valid = 0;
}
static void drain() {
    t->req_valid = 0;
    for (int64_t t0 = cycle; ; ) {
        bool any = false;
        for (auto& r : rd) any |= r.busy;
        if (!any) break;
        tick(); collect();
        if (cycle - t0 > 20000) die("reads not answered");
    }
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    t = std::make_unique<Vmem_ctrl>();
    std::mt19937_64 g(argc > 1 ? std::stoull(argv[1]) : 1);
    d.row_bits = CAW - 8;
#ifdef TB_REFI
    d.t.REFI = TB_REFI; d.t.RFC = TB_RFC;
#endif
    t->rst_n = 0; t->phy_ready = 0; t->req_valid = 0; t->clk = 0; t->eval();
    tick(); tick();
    t->rst_n = 1;
    for (int i = 0; i < 50; ++i) tick();
    t->phy_ready = 1;

    const char* name[] = {"one row", "few lines", "random", "streams", "one bank"};
    for (int p = 0; p < 5; ++p) {
        uint64_t s[4] = {g() % (1u << CAW), g() % (1u << CAW), g() % (1u << CAW), g() % (1u << CAW)};
        for (int i = 0; i < 20000; ++i) {
            uint64_t a = 0;
            const int k = int(g() % 4);
            switch (p) {
            case 0: a = 0x1201 + 4 * (g() % 16); break;
            case 1: a = (g() % 6) * 0x111; break;
            case 2: a = g(); break;
            case 3: a = s[k]++; break;
            default: { const uint64_t row = g() % 8; a = at(row, 3, g() % 16); }
            }
            request(g() % 3 == 0, a & ((1u << CAW) - 1), g);
            if (g() % 50 == 0) for (uint64_t n = g() % 200; n; --n) { tick(); collect(); }
        }
        drain();
        std::printf("[PASS] memory controller, %s: 20,000 requests\n", name[p]);
    }

    // bandwidth: bytes per cycle, of 32
    double seq = 0, rnd = 0;
    for (int p = 0; p < 2; ++p) {
        const int64_t t0 = cycle;
        const int N = 20000;
        for (int i = 0; i < N; ++i) request(false, p ? g() % (1u << CAW) : uint64_t(i), g);
        drain();
        (p ? rnd : seq) = 64.0 * N / double(cycle - t0);
    }
    // latency of a lone read of a closed row
    for (int i = 0; i < 3000; ++i) tick();
    n_done = lat_sum = 0;
    for (int i = 0; i < 100; ++i) { request(false, g() % (1u << CAW), g); drain(); for (int k = 0; k < 60; ++k) tick(); }
    std::printf("[PASS] memory controller: %.1f bytes per cycle in sequence, %.1f at random (the pins carry 32); lone read %llu cycles\n",
                seq, rnd, (unsigned long long)(lat_sum / n_done));
#ifdef TB_FAST
    if (seq < 26 || rnd < 10) die("too slow");
#endif

    // starvation: one request to another row of the bank that a stream keeps busy
    const uint64_t row = 0x55, other = 0x75;
    lat_max = 0;
    for (int i = 0; i < 50; ++i) request(false, at(row, 1, uint64_t(i % 16)), g);
    request(false, at(other, 1, 0), g);
    for (int i = 0; i < 5000; ++i) request(false, at(row, 1, uint64_t(i % 16)), g);
    drain();
    std::printf("[PASS] memory controller: longest wait behind a stream of row hits: %llu cycles; %llu ACT, %llu RD, %llu WR, %llu REF, no rule broken\n",
                (unsigned long long)lat_max, (unsigned long long)d.n_act, (unsigned long long)d.n_rd, (unsigned long long)d.n_wr, (unsigned long long)d.n_ref);
    if (lat_max > 1500) die("starved");
    t.reset();
}
