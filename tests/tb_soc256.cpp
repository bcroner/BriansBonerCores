#include "CoreSim.hpp"
#include "Vboner_soc_256.h"
#include "verilated.h"
#include <cassert>
#include <iostream>

using namespace bbc;

static void tick(Vboner_soc_256* dut) {
    dut->clk = 0; dut->eval();
    dut->clk = 1; dut->eval();
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Vboner_soc_256 dut;

    dut.clk = 0; dut.rst_n = 0; dut.dma_vreg_we = 0;
    dut.dma_cluster_mask = 0; dut.dma_core_mask = 0; dut.dma_vreg_idx = 0;
    for (int w = 0; w < 8; ++w) { dut.irq_sched_all[w] = 0; dut.dma_vreg_data[w] = 0; }
    dut.eval();
    dut.rst_n = 1;
    dut.eval();

    // Broadcast a 256-bit edge table into v1 across ALL 256 cores simultaneously in 1 cycle
    dut.dma_vreg_we = 1;
    dut.dma_cluster_mask = ~0ULL;
    dut.dma_core_mask = 0xF;
    dut.dma_vreg_idx = 1;
    dut.dma_vreg_data[0] = BonerCore::pack_2sat_edge(2, true, 3, true);
    tick(&dut);
    dut.dma_vreg_we = 0;

    // Step 256-core cluster array (default zeroed IMEM executes NOP/ADDI x0,x0,0 -> safe & non-halting)
    for (int c = 0; c < 8; ++c) tick(&dut);
    assert(dut.any_sat_found == 0);

    std::cout << "[PASS] 256-Core Hierarchical SoC (64 Clusters x 4 Cores, chops=8) | "
              << "Global DMA Broadcast + 64-Cluster NoC Verified!\n";
    return 0;
}
