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

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);

    uint32_t e0 = BonerCore::pack_2sat_edge(4, true,  3, false);
    uint32_t e1 = BonerCore::pack_2sat_edge(3, false, 2, true);
    uint32_t e2 = BonerCore::pack_2sat_edge(4, true,  2, false);
    VReg256 v_edges = { (uint64_t(e1) << 32) | e0, uint64_t(e2), 0, 0 };

    std::vector<uint32_t> prog = {
        BonerCore::encode_addi(2, 0, 16),
        BonerCore::encode_addi(3, 0, 0),
        BonerCore::encode_imp2_step_v8(2, 1, 2),
        BonerCore::encode_imp2_step_v8(2, 1, 2),
        BonerCore::encode_addi(6, 0, 30),
        BonerCore::encode_addi(7, 0, 2),
        BonerCore::encode_z_carry_adv(8, 6, 7),
        BonerCore::encode_add(10, 8, 9),
        BonerCore::encode_ebreak()
    };

    Vboner_core dut;
    BonerCore ref(0);
    dut.clk = 0; dut.rst_n = 0; dut.irq_sched = 0; dut.eval();
    dut.rst_n = 1; dut.eval();

    ref.reset();
    dut.rootp->boner_core__DOT__mtvec = ref.mtvec();
    for (size_t i = 0; i < 256; ++i)
        dut.rootp->boner_core__DOT__imem[i] = (i < prog.size()) ? prog[i] : BonerCore::encode_ebreak();
    for (int w = 0; w < 4; ++w) {
        dut.rootp->boner_core__DOT__vregs[1][w * 2]     = uint32_t(v_edges[w] & 0xFFFFFFFFULL);
        dut.rootp->boner_core__DOT__vregs[1][w * 2 + 1] = uint32_t(v_edges[w] >> 32);
    }
    ref.set_vreg(1, v_edges);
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

    if (dut.rootp->boner_core__DOT__regs[31] != 1 || dut.debug_r10 != 37) {
        std::cerr << "[FAIL] Unexpected final result!\n"; std::exit(1);
    }
    std::cout << "[PASS] getfactors_IMP2_STEP_V8_and_Z_CARRY_ADV | Cycles=" << dut.cycle_count
              << " | Contradiction(x31)=" << dut.rootp->boner_core__DOT__regs[31]
              << " | Z_next+ix_next(x10)=" << dut.debug_r10 << "\n";
    return 0;
}
