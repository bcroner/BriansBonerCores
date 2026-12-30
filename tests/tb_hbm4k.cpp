#include "Vboner_hbm_streamer_4k.h"
#include "verilated.h"
#include <cassert>
#include <cstdint>
#include <iostream>
#include <vector>

static uint32_t pack_4k_edge(uint16_t src_v, bool src_t, uint16_t dst_v, bool dst_t) {
    return uint32_t(src_v & 0xFFFU) | (src_t ? (1U << 12) : 0U) |
           (uint32_t(dst_v & 0xFFFU) << 16) | (dst_t ? (1U << 28) : 0U);
}

static void tick(Vboner_hbm_streamer_4k* dut) {
    dut->clk = 0; dut->eval();
    dut->clk = 1; dut->eval();
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Vboner_hbm_streamer_4k dut;
    dut.clk = 0; dut.rst_n = 0; dut.seed_we = 0; dut.start = 0;
    dut.hbm_req_ready = 1; dut.hbm_rsp_valid = 0;
    tick(&dut); dut.rst_n = 1; tick(&dut);

    dut.seed_we = 1; dut.seed_bank = 3900 >> 8;
    dut.seed_trues[1] = (1U << (60 - 32));
    tick(&dut); dut.seed_we = 0;

    std::vector<std::vector<uint32_t>> hbm(2, std::vector<uint32_t>(16, 0));
    hbm[0][0] = pack_4k_edge(3900, true, 2048, false);
    hbm[1][0] = pack_4k_edge(2048, false, 10, true);
    hbm[1][1] = pack_4k_edge(3900, true, 10, false);

    dut.base_line_addr = 0x1000; dut.num_hbm_beats = 2; dut.start = 1;
    tick(&dut); dut.start = 0;

    for (int b = 0; b < 2; ++b) {
        dut.hbm_rsp_valid = 1;
        for (int w = 0; w < 16; ++w) dut.hbm_rsp_rdata[w] = hbm[b][w];
        tick(&dut);
    }
    dut.hbm_rsp_valid = 0;
    tick(&dut);

    assert(dut.done == 1 && dut.beats_processed == 2 && dut.contradiction == 1);
    std::cout << "[PASS] v2.0.0 512-Bit SIMD 4,096-Variable HBM3 Clause Streamer | "
              << "Beats=2 (32 edges @ 16 edges/cycle) | 4K-Var Conflict Detected="
              << int(dut.contradiction) << "\n";
    return 0;
}
