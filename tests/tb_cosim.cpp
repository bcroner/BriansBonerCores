#include "CoreSim.hpp"
#include "Vboner_core.h"
#include "Vboner_core___024root.h"
#include "verilated.h"
#include <cassert>
#include <cstdlib>
#include <iostream>
#include <vector>

using namespace bbc;

struct CosimTestCase {
    std::string name;
    WorkloadType wtype;
    std::vector<uint32_t> prog;
    std::vector<std::pair<uint8_t, uint64_t>> init_regs;
};

static void tick_rtl(Vboner_core* dut) {
    dut->clk = 0;
    dut->eval();
    dut->clk = 1;
    dut->eval();
}

static void run_cosim_case(const CosimTestCase& tc) {
    Vboner_core dut;
    BonerCore ref(0);

    // 1. Assert async reset on RTL
    dut.clk = 0;
    dut.rst_n = 0;
    dut.irq_sched = 0;
    dut.eval();
    dut.rst_n = 1;
    dut.eval();

    // 2. Load instruction memory and initial registers into both RTL and C++ model
    ref.reset();
    for (size_t i = 0; i < 256; ++i) {
        dut.rootp->boner_core__DOT__imem[i] = (i < tc.prog.size()) ? tc.prog[i] : BonerCore::encode_ebreak();
    }
    for (const auto& [r_idx, val] : tc.init_regs) {
        if (r_idx != 0 && r_idx < 32) {
            dut.rootp->boner_core__DOT__regs[r_idx] = val;
            ref.set_reg(r_idx, val);
        }
    }
    ref.load_program(tc.prog, tc.wtype);

    // 3. Step cycle-for-cycle and compare state after every rising edge
    uint64_t step = 0;
    while (!ref.is_halted() || !dut.halted) {
        if (step++ > 1000) {
            std::cerr << "[FAIL] " << tc.name << ": Timeout waiting for halt!\n";
            std::exit(1);
        }

        tick_rtl(&dut);
        ref.step_cycle();

        if (dut.halted != ref.is_halted() ||
            dut.cycle_count != ref.stats().cycles ||
            dut.debug_r10 != ref.reg(10)) {
            std::cerr << "[MISMATCH] " << tc.name << " @ cycle " << step << "\n"
                      << "  RTL: halted=" << int(dut.halted)
                      << " cycles=" << dut.cycle_count
                      << " x10=0x" << std::hex << dut.debug_r10 << std::dec << "\n"
                      << "  REF: halted=" << int(ref.is_halted())
                      << " cycles=" << ref.stats().cycles
                      << " x10=0x" << std::hex << ref.reg(10) << std::dec << "\n";
            std::exit(1);
        }

        for (size_t r = 0; r < 32; ++r) {
            if (dut.rootp->boner_core__DOT__regs[r] != ref.reg(r)) {
                std::cerr << "[REG MISMATCH] " << tc.name << " @ cycle " << step
                          << " x" << r << ": RTL=0x" << std::hex << dut.rootp->boner_core__DOT__regs[r]
                          << " REF=0x" << ref.reg(r) << std::dec << "\n";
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

    uint64_t clause = (0) | ((0x200 | 1) << 10) | (2 << 20);

    std::vector<CosimTestCase> suite = {
        {
            "GeneralCompute_ALU",
            WorkloadType::GeneralCompute,
            {
                BonerCore::encode_addi(1, 0, 21),
                BonerCore::encode_addi(2, 0, 21),
                BonerCore::encode_add(10, 1, 2),
                BonerCore::encode_ebreak()
            },
            {}
        },
        {
            "3SAT_ClauseSolver_SAT",
            WorkloadType::Sat3Logic,
            {
                BonerCore::encode_sat3_eval(10, 1, 2),
                BonerCore::encode_ebreak()
            },
            {{1, clause}, {2, 0b000}}
        },
        {
            "3SAT_ClauseSolver_UNSAT",
            WorkloadType::Sat3Logic,
            {
                BonerCore::encode_sat3_eval(10, 1, 2),
                BonerCore::encode_ebreak()
            },
            {{1, clause}, {2, 0b010}}
        },
        {
            "BriansDB_DeltaPack",
            WorkloadType::BriansDBComp,
            {
                BonerCore::encode_bdb_pack(10, 1, 2),
                BonerCore::encode_ebreak()
            },
            {{1, 0x0040003000200010ULL}, {2, 0x003F002E001D000CULL}}
        }
    };

    std::cout << "=== Running Verilator RTL vs C++20 Cycle-Accurate Cosimulation ===\n";
    for (const auto& tc : suite) {
        run_cosim_case(tc);
    }
    std::cout << "All " << suite.size() << " RTL cosimulation tests matched 100% cycle-for-cycle!\n";
    return 0;
}
