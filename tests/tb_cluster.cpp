#include "CoreSim.hpp"
#include "Vboner_cluster.h"
#include "Vboner_cluster___024root.h"
#include "verilated.h"
#include <cassert>
#include <cstdlib>
#include <iostream>
#include <vector>

using namespace bbc;

static void tick(Vboner_cluster* dut) {
    dut->clk = 0;
    dut->eval();
    dut->clk = 1;
    dut->eval();
}

static void load_core_imem(Vboner_cluster* dut, int cid, const std::vector<uint32_t>& prog) {
    auto* root = dut->rootp;
    uint32_t* imem = nullptr;
    if (cid == 0) imem = root->boner_cluster__DOT__gen_cluster_cores__BRA__0__KET____DOT__u_core__DOT__imem.data();
    if (cid == 1) imem = root->boner_cluster__DOT__gen_cluster_cores__BRA__1__KET____DOT__u_core__DOT__imem.data();
    if (cid == 2) imem = root->boner_cluster__DOT__gen_cluster_cores__BRA__2__KET____DOT__u_core__DOT__imem.data();
    if (cid == 3) imem = root->boner_cluster__DOT__gen_cluster_cores__BRA__3__KET____DOT__u_core__DOT__imem.data();
    for (size_t i = 0; i < 256; ++i) {
        imem[i] = (i < prog.size()) ? prog[i] : BonerCore::encode_ebreak();
    }
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Vboner_cluster dut;

    dut.clk = 0; dut.rst_n = 0; dut.irq_sched = 0; dut.dma_vreg_we = 0; dut.dma_core_mask = 0; dut.dma_vreg_idx = 0; dut.l1_req_valid = 0; dut.l1_req_we = 0;
    for (int w = 0; w < 8; ++w) { dut.l1_req_addr_flat[w] = 0; dut.l1_req_wdata_flat[w] = 0; }
    dut.eval();
    dut.rst_n = 1;
    dut.eval();

    // Load distinct workloads onto all 4 cluster cores simultaneously
    load_core_imem(&dut, 0, { BonerCore::encode_addi(1, 0, 20), BonerCore::encode_addi(10, 1, 22), BonerCore::encode_ebreak() });
    load_core_imem(&dut, 1, { BonerCore::encode_addi(10, 0, 101), BonerCore::encode_ebreak() });
    load_core_imem(&dut, 2, { BonerCore::encode_addi(10, 0, 202), BonerCore::encode_ebreak() });
    load_core_imem(&dut, 3, { BonerCore::encode_addi(10, 0, 303), BonerCore::encode_ebreak() });

    // Assert simultaneous L1 writes from all 4 cores to test round-robin arbitration + snooping
    dut.l1_req_valid = 0b1111;
    dut.l1_req_we    = 0b1111;
    for (int i = 0; i < 4; ++i) {
        dut.l1_req_addr_flat[i * 2]  = uint32_t(i * 8);
        dut.l1_req_wdata_flat[i * 2] = 0xCAFE0000U + i;
    }

    uint8_t expected_grants[4] = {0b0001, 0b0010, 0b0100, 0b1000};
    for (int c = 0; c < 4; ++c) {
        dut.eval();
        if (dut.l1_req_grant != expected_grants[c]) {
            std::cerr << "[FAIL] RR Arbiter cycle " << c << ": got grant=0x"
                      << std::hex << int(dut.l1_req_grant) << std::dec << "\n";
            std::exit(1);
        }
        tick(&dut);
        if (!dut.snoop_valid || dut.snoop_addr != static_cast<uint64_t>(c * 8)) {
            std::cerr << "[FAIL] Snoop mismatch at cycle " << c << "\n";
            std::exit(1);
        }
        // Deassert granted core's request
        dut.l1_req_valid &= ~expected_grants[c];
    }

    while (dut.core_halted != 0b1111) tick(&dut);

    assert(dut.core_r10_flat[0] == 42 && dut.core_r10_flat[2] == 101 && dut.core_r10_flat[4] == 202 && dut.core_r10_flat[6] == 303);
    assert(dut.rootp->boner_cluster__DOT__shared_l1[3] == 0xCAFE0003ULL);

    std::cout << "[PASS] 4-Core Coherent Cluster | RR Arbiter (0->1->2->3) + Snoops + 4-Core Execution verified!\n";
    return 0;
}
