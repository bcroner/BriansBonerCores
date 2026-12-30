#include "CoreSim.hpp"
#include "Vboner_dma_2sat.h"
#include "verilated.h"
#include <array>
#include <cassert>
#include <iostream>
#include <vector>

using namespace bbc;

static void tick(Vboner_dma_2sat* dut, const std::vector<uint32_t>& sram,
                 std::array<std::array<uint32_t, 8>, 32>& vregs) {
    dut->clk = 0;
    dut->eval();
    if (dut->mem_rd_en) {
        size_t widx = (dut->mem_rd_addr >> 2) % sram.size();
        dut->mem_rd_data = sram[widx];
    }
    dut->clk = 1;
    dut->eval();
    if (dut->vreg_wr_en && dut->vreg_wr_idx != 0) {
        for (int w = 0; w < 8; ++w) {
            vregs[dut->vreg_wr_idx][w] = dut->vreg_wr_data[w];
        }
    }
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Vboner_dma_2sat dut;

    std::vector<uint32_t> sram(64, 0);
    std::array<std::array<uint32_t, 8>, 32> vregs{};

    // Populate 12 getfactors cdopcell 2SAT implication edges starting at byte addr 0x10 (word 4)
    for (uint32_t i = 0; i < 12; ++i) {
        sram[4 + i] = BonerCore::pack_2sat_edge(uint8_t(2 + i), (i % 2) == 0,
                                                uint8_t(20 + i), (i % 3) == 0);
    }

    dut.clk = 0; dut.rst_n = 0; dut.dma_start = 0;
    dut.dma_base_addr = 0; dut.dma_edge_count = 0; dut.dma_dst_vreg_base = 0;
    dut.mem_rd_data = 0;
    dut.eval();
    dut.rst_n = 1;
    dut.eval();

    // Launch 12-edge burst starting at SRAM byte 0x10 into vregs starting at v4
    dut.dma_base_addr = 0x0010;
    dut.dma_edge_count = 12;
    dut.dma_dst_vreg_base = 4;
    dut.dma_start = 1;
    tick(&dut, sram, vregs);
    dut.dma_start = 0;

    int guard = 0;
    while (!dut.dma_done && guard++ < 100) {
        tick(&dut, sram, vregs);
    }

    assert(dut.dma_done == 1 && dut.edges_streamed == 12);
    for (int lane = 0; lane < 8; ++lane) assert(vregs[4][lane] == sram[4 + lane]);
    for (int lane = 0; lane < 4; ++lane) assert(vregs[5][lane] == sram[12 + lane]);
    for (int lane = 4; lane < 8; ++lane) assert(vregs[5][lane] == 0);

    std::cout << "[PASS] getfactors 2SAT Clause-Table DMA Engine | Streamed=" << dut.edges_streamed
              << " edges into v4..v5 | Zero-padded tail verified!\n";
    return 0;
}
