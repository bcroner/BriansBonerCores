#include "CoreSim.hpp"
#include "Vboner_core.h"
#include "Vboner_core___024root.h"
#include "verilated.h"
#include <cstdlib>
#include <iostream>
#include <vector>

using namespace bbc;

static void tick_rtl(Vboner_core* dut) {
    dut->clk = 0; dut->eval();
    dut->clk = 1; dut->eval();
}

static void set_rtl_vreg(Vboner_core* dut, size_t idx, const VReg256& v) {
    for (int w = 0; w < 4; ++w) {
        dut->rootp->boner_core__DOT__vregs[idx][w * 2]     = uint32_t(v[w] & 0xFFFFFFFFULL);
        dut->rootp->boner_core__DOT__vregs[idx][w * 2 + 1] = uint32_t(v[w] >> 32);
    }
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);

    // 256-variable implication chain across word boundaries:
    // var 200 (word 3) == 1 -> var 150 (word 2) == 0 -> var 2 (word 0) == 1
    // var 200 (word 3) == 1 -> var 2 (word 0) == 0  (contradiction on var 2!)
    uint32_t e0 = BonerCore::pack_2sat_edge(200, true,  150, false);
    uint32_t e1 = BonerCore::pack_2sat_edge(150, false, 2,   true);
    uint32_t e2 = BonerCore::pack_2sat_edge(200, true,  2,   false);
    VReg256 v_edges = { (uint64_t(e1) << 32) | e0, uint64_t(e2), 0, 0 };
    VReg256 v_trues = { 0, 0, 0, (1ULL << (200 - 192)) };
    // 256-bit Z with bits 62..65 set -> carry at ix=62 ripples across word 0->1 boundary to bit 66!
    VReg256 v_z     = { (3ULL << 62), 3ULL, 0, 0 };

    std::vector<uint32_t> prog = {
        BonerCore::encode_imp2_step_v8(2, 1, 2),
        BonerCore::encode_imp2_step_v8(2, 1, 2),
        BonerCore::encode_addi(7, 0, 62),
        BonerCore::encode_z_carry_adv(6, 5, 7),
        BonerCore::encode_add(10, 30, 31), // x10 = new_ix (66) + contradiction (1) = 67
        BonerCore::encode_ebreak()
    };

    Vboner_core dut;
    BonerCore ref(0);
    dut.clk = 0; dut.rst_n = 0; dut.irq_sched = 0; dut.ext_vreg_we = 0; dut.ext_vreg_idx = 0; dut.eval();
    dut.rst_n = 1; dut.eval();

    ref.reset();
    dut.rootp->boner_core__DOT__mtvec = ref.mtvec();
    for (size_t i = 0; i < 256; ++i)
        dut.rootp->boner_core__DOT__imem[i] = (i < prog.size()) ? prog[i] : BonerCore::encode_ebreak();
    set_rtl_vreg(&dut, 1, v_edges); ref.set_vreg(1, v_edges);
    set_rtl_vreg(&dut, 2, v_trues); ref.set_vreg(2, v_trues);
    set_rtl_vreg(&dut, 5, v_z);     ref.set_vreg(5, v_z);
    ref.load_program(prog, WorkloadType::Sat3Logic);

    uint64_t step = 0;
    while (!ref.is_halted() || !dut.halted) {
        if (step++ > 200) { std::cerr << "[FAIL] Timeout!\n"; std::exit(1); }
        tick_rtl(&dut);
        ref.step_cycle(false);
        for (size_t r = 0; r < 32; ++r) {
            if (dut.rootp->boner_core__DOT__regs[r] != ref.reg(r)) {
                std::cerr << "[MISMATCH] cycle " << step << " x" << r << "\n";
                std::exit(1);
            }
        }
    }

    if (dut.debug_r10 != 67) { std::cerr << "[FAIL] Expected 67, got " << dut.debug_r10 << "\n"; std::exit(1); }
    std::cout << "[PASS] 256-Var IMP2_STEP_V8 + Cross-Word Z_CARRY_ADV | Cycles=" << dut.cycle_count
              << " | new_ix(x30)=" << dut.rootp->boner_core__DOT__regs[30]
              << " | Contradiction(x31)=" << dut.rootp->boner_core__DOT__regs[31] << "\n";
    return 0;
}
