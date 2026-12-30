#include "CoreSim.hpp"
#include "Vboner_core.h"
#include "Vboner_core___024root.h"
#include "verilated.h"
#include <cstdlib>
#include <iostream>
#include <vector>

using namespace bbc;

static void tick_rtl(Vboner_core* dut, bool irq) {
    dut->irq_sched = irq ? 1 : 0;
    dut->clk = 0; dut->eval();
    dut->clk = 1; dut->eval();
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);

    // 8 clauses in DMEM that are all satisfied ONLY when x0=1, x1=1, x2=1 (assignment = 7)
    std::vector<uint32_t> dmem_clauses = {
        BonerCore::pack_3sat_clause(0, false, 0, false, 0, false), // x0
        BonerCore::pack_3sat_clause(1, false, 1, false, 1, false), // x1
        BonerCore::pack_3sat_clause(2, false, 2, false, 2, false), // x2
        BonerCore::pack_3sat_clause(0, false, 1, true,  2, true),  // x0 | !x1 | !x2
        BonerCore::pack_3sat_clause(0, true,  1, false, 2, true),  // !x0 | x1 | !x2
        BonerCore::pack_3sat_clause(0, true,  1, true,  2, false), // !x0 | !x1 | x2
        BonerCore::pack_3sat_clause(0, false, 1, false, 2, true),  // x0 | x1 | !x2
        BonerCore::pack_3sat_clause(0, false, 1, false, 2, false)  // x0 | x1 | x2
    };

    // Native 3SAT Backtracking Solver Loop:
    // 0: VLOAD_3SAT v1, x0, 0        (load 8 clauses from dmem[0..7])
    // 1: ADDI x2, x0, 0              (x2 = candidate assignment = 0)
    // 2: ADDI x3, x0, 255            (x3 = target 8-bit SAT mask 0xFF)
    // 3: SAT3_EVAL_V8 x4, v1, x2     (x4 = eval 8 clauses against x2)
    // 4: BEQ x4, x3, +12             (if x4 == 0xFF, jump to pc=28 [word 7])
    // 5: ADDI x2, x2, 1              (backtrack / increment candidate assignment)
    // 6: BNE x2, x0, -12             (loop back to pc=12 [word 3])
    // 7: ADDI x10, x2, 0             (x10 = winning assignment = 7)
    // 8: EBREAK
    std::vector<uint32_t> solver_prog = {
        BonerCore::encode_vload_3sat(1, 0, 0),
        BonerCore::encode_addi(2, 0, 0),
        BonerCore::encode_addi(3, 0, 255),
        BonerCore::encode_sat3_eval_v8(4, 1, 2),
        BonerCore::encode_beq(4, 3, 12),
        BonerCore::encode_addi(2, 2, 1),
        BonerCore::encode_bne(2, 0, -12),
        BonerCore::encode_addi(10, 2, 0),
        BonerCore::encode_ebreak()
    };

    Vboner_core dut;
    BonerCore ref(0);
    dut.clk = 0; dut.rst_n = 0; dut.irq_sched = 0; dut.eval();
    dut.rst_n = 1; dut.eval();

    ref.reset();
    dut.rootp->boner_core__DOT__mtvec = ref.mtvec();
    for (size_t i = 0; i < 256; ++i) {
        dut.rootp->boner_core__DOT__imem[i] = (i < solver_prog.size()) ? solver_prog[i] : BonerCore::encode_ebreak();
        uint32_t dw = (i < dmem_clauses.size()) ? dmem_clauses[i] : 0;
        dut.rootp->boner_core__DOT__dmem[i] = dw;
        ref.load_dmem_word(i, dw);
    }
    ref.load_program(solver_prog, WorkloadType::Sat3Logic);

    uint64_t step = 0;
    while (!ref.is_halted() || !dut.halted) {
        if (step++ > 500) { std::cerr << "[FAIL] Solver loop timeout!\n"; std::exit(1); }
        tick_rtl(&dut, false);
        ref.step_cycle(false);
        if (dut.halted != ref.is_halted() || dut.cycle_count != ref.stats().cycles ||
            dut.rootp->boner_core__DOT__pc != ref.pc() || dut.debug_r10 != ref.reg(10)) {
            std::cerr << "[MISMATCH] @ cycle " << step << "\n";
            std::exit(1);
        }
    }

    if (dut.debug_r10 != 7) { std::cerr << "[FAIL] Expected assignment 7, got " << dut.debug_r10 << "\n"; std::exit(1); }
    std::cout << "[PASS] Native_3SAT_Backtrack_Loop | Cycles=" << dut.cycle_count
              << " | ClausesEvaluated=" << ref.stats().sat3_clauses_eval
              << " | Solution(x10)=0b111 (" << dut.debug_r10 << ")\n";
    return 0;
}
