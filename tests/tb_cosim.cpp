#include "CoreSim.hpp"
#include "Vboner_core.h"
#include "Vboner_core___024root.h"
#include "verilated.h"
#include <cstdlib>
#include <iostream>
#include <vector>

using namespace bbc;

struct CosimTestCase {
    std::string name;
    WorkloadType wtype;
    std::vector<uint32_t> prog;
    std::vector<std::pair<uint8_t, uint64_t>> init_regs;
    std::vector<std::pair<uint8_t, VReg256>> init_vregs;
    uint64_t irq_at_cycle = 0;
};

static void tick_rtl(Vboner_core* dut, bool irq) {
    dut->irq_sched = irq ? 1 : 0;
    dut->clk = 0;
    dut->eval();
    dut->clk = 1;
    dut->eval();
}

static void run_cosim_case(const CosimTestCase& tc) {
    Vboner_core dut;
    BonerCore ref(0);

    dut.clk = 0;
    dut.rst_n = 0;
    dut.irq_sched = 0;
    dut.eval();
    dut.rst_n = 1;
    dut.eval();

    ref.reset();
    dut.rootp->boner_core__DOT__mtvec = ref.mtvec();
    for (size_t i = 0; i < 256; ++i) {
        dut.rootp->boner_core__DOT__imem[i] =
            (i < tc.prog.size()) ? tc.prog[i] : BonerCore::encode_ebreak();
    }
    for (const auto& [r_idx, val] : tc.init_regs) {
        if ((r_idx & 31) != 0) {
            dut.rootp->boner_core__DOT__regs[r_idx & 31] = val;
            ref.set_reg(r_idx, val);
        }
    }
    for (const auto& [v_idx, vval] : tc.init_vregs) {
        if ((v_idx & 31) != 0) {
            for (int w = 0; w < 4; ++w) {
                dut.rootp->boner_core__DOT__vregs[v_idx & 31][w * 2] =
                    static_cast<uint32_t>(vval[w] & 0xFFFFFFFFULL);
                dut.rootp->boner_core__DOT__vregs[v_idx & 31][w * 2 + 1] =
                    static_cast<uint32_t>(vval[w] >> 32);
            }
            ref.set_vreg(v_idx, vval);
        }
    }
    ref.load_program(tc.prog, tc.wtype);

    uint64_t step = 0;
    while (!ref.is_halted() || !dut.halted) {
        if (step++ > 1000) {
            std::cerr << "[FAIL] " << tc.name << ": Timeout!\n";
            std::exit(1);
        }

        bool fire_irq = (tc.irq_at_cycle != 0 && step == tc.irq_at_cycle);
        tick_rtl(&dut, fire_irq);
        ref.step_cycle(fire_irq);

        if (dut.halted != ref.is_halted() ||
            dut.cycle_count != ref.stats().cycles ||
            dut.rootp->boner_core__DOT__pc != ref.pc() ||
            dut.rootp->boner_core__DOT__mepc != ref.mepc() ||
            dut.rootp->boner_core__DOT__mcause != ref.mcause()) {
            std::cerr << "[CSR/PC MISMATCH] " << tc.name << " @ cycle " << step << "\n"
                      << std::hex
                      << "  RTL: pc=0x" << dut.rootp->boner_core__DOT__pc
                      << " mepc=0x" << dut.rootp->boner_core__DOT__mepc
                      << " mcause=0x" << dut.rootp->boner_core__DOT__mcause << "\n"
                      << "  REF: pc=0x" << ref.pc()
                      << " mepc=0x" << ref.mepc()
                      << " mcause=0x" << ref.mcause() << std::dec << "\n";
            std::exit(1);
        }

        for (size_t r = 0; r < 32; ++r) {
            if (dut.rootp->boner_core__DOT__regs[r] != ref.reg(r)) {
                std::cerr << "[REG MISMATCH] " << tc.name << " @ cycle " << step
                          << " x" << r << "\n";
                std::exit(1);
            }
        }
    }

    std::cout << "[PASS] " << tc.name
              << " | Cycles=" << dut.cycle_count
              << " | Final x10=0x" << std::hex << dut.debug_r10 << std::dec << "\n";
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);

    uint32_t c_sat   = BonerCore::pack_3sat_clause(0, false, 1, false, 2, false);
    uint32_t c_unsat = BonerCore::pack_3sat_clause(0, true,  1, true,  2, true);
    VReg256 v_mixed = {
        (static_cast<uint64_t>(c_sat) << 32) | c_unsat,
        (static_cast<uint64_t>(c_sat) << 32) | c_unsat,
        (static_cast<uint64_t>(c_sat) << 32) | c_unsat,
        (static_cast<uint64_t>(c_sat) << 32) | c_unsat
    };

    std::vector<uint32_t> irq_prog(244, BonerCore::encode_ebreak());
    irq_prog[0] = BonerCore::encode_addi(1, 0, 10);
    irq_prog[1] = BonerCore::encode_addi(2, 0, 32);
    irq_prog[2] = BonerCore::encode_add(10, 1, 2);
    irq_prog[3] = BonerCore::encode_ebreak();
    irq_prog[240] = BonerCore::encode_csrrw(5, BonerCore::CSR_MCAUSE, 0);
    irq_prog[241] = BonerCore::encode_mret();

    std::vector<CosimTestCase> suite = {
        {
            "3SAT_SIMD8_Mixed_0xAA",
            WorkloadType::Sat3Logic,
            { BonerCore::encode_sat3_eval_v8(10, 1, 2), BonerCore::encode_ebreak() },
            {{2, 0b111}}, {{1, v_mixed}}, 0
        },
        {
            "BriansDB_DeltaPack",
            WorkloadType::BriansDBComp,
            { BonerCore::encode_bdb_pack(10, 1, 2), BonerCore::encode_ebreak() },
            {{1, 0x0040003000200010ULL}, {2, 0x003F002E001D000CULL}}, {}, 0
        },
        {
            "Preempt_Timer_IRQ_MRET",
            WorkloadType::GeneralCompute,
            irq_prog,
            {}, {}, 2
        }
    };

    std::cout << "=== Running Verilator RTL vs C++20 Cycle-Accurate Cosimulation ===\n";
    for (const auto& tc : suite) run_cosim_case(tc);
    std::cout << "All " << suite.size() << " RTL cosimulation tests (including IRQ/CSR/MRET) passed!\n";
    return 0;
}
