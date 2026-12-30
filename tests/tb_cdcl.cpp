#include "Vboner_cdcl_hbm_top.h"
#include "verilated.h"
#include <cassert>
#include <cstdint>
#include <cstdio>

static inline uint32_t pack_edge12(uint16_t src_v, bool src_t, uint16_t dst_v, bool dst_t) {
    return (uint32_t)(src_v & 0xFFFU) | (src_t ? (1U << 12) : 0U) |
           ((uint32_t)(dst_v & 0xFFFU) << 16) | (dst_t ? (1U << 28) : 0U);
}

static void tick(Vboner_cdcl_hbm_top* top, uint32_t l0, uint32_t l1, uint32_t l2 = 0, uint32_t l3 = 0) {
    static bool rsp_pending = false;

    top->hbm_req_ready = 1;
    top->hbm_rsp_valid = rsp_pending ? 1 : 0;
    for (int i = 0; i < 16; ++i) top->hbm_rsp_rdata[i] = 0;
    if (rsp_pending) {
        top->hbm_rsp_rdata[0] = l0;
        top->hbm_rsp_rdata[1] = l1;
        top->hbm_rsp_rdata[2] = l2;
        top->hbm_rsp_rdata[3] = l3;
    }

    top->clk = 0;
    top->eval();

    bool next_rsp = (top->hbm_req_valid && top->hbm_req_ready);

    top->clk = 1;
    top->eval();

    rsp_pending = next_rsp;
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Vboner_cdcl_hbm_top* top = new Vboner_cdcl_hbm_top;

    // Reset
    top->rst_n = 0;
    top->solve_start = 0;
    for (int i = 0; i < 4; ++i) tick(top, 0, 0);
    top->rst_n = 1;
    tick(top, 0, 0);

    // Test 1: SAT with forced backjump on var 2
    // Clauses: (x2 -> x3) and (x2 -> ~x3) => x2=1 causes conflict, backjumps to x2=0, x3=1 -> SAT!
    uint32_t e0 = pack_edge12(2, true,  3, true);
    uint32_t e1 = pack_edge12(2, true,  3, false);

    top->num_vars         = 3;
    top->clause_base_addr = 0;
    top->clause_num_beats = 1;
    top->solve_start      = 1;

    int cycles = 0;
    while (!top->sat_found && !top->unsat_proven && cycles < 500) {
        tick(top, e0, e1);
        cycles++;
    }

    assert(top->sat_found == 1);
    assert(top->unsat_proven == 0);
    assert(top->conflict_count >= 1);
    printf("[PASS] Test 1 (SAT after hardware backjump): conflicts=%u decisions=%u cycles=%d\n",
           top->conflict_count, top->decision_count, cycles);

    // Deassert solve_start to return to IDLE
    top->solve_start = 0;
    for (int i = 0; i < 4; ++i) tick(top, 0, 0);

    // Test 2: UNSAT formula
    // (x2 -> x3), (x2 -> ~x3), (~x2 -> x3), (~x2 -> ~x3) => both phases of x2 contradict on x3 -> UNSAT!
    uint32_t u0 = pack_edge12(2, true,  3, true);
    uint32_t u1 = pack_edge12(2, true,  3, false);
    uint32_t u2 = pack_edge12(2, false, 3, true);
    uint32_t u3 = pack_edge12(2, false, 3, false);

    top->num_vars         = 3;
    top->clause_base_addr = 0;
    top->clause_num_beats = 1;
    top->solve_start      = 1;
    tick(top, u0, u1, u2, u3);

    cycles = 1;
    while (!top->sat_found && !top->unsat_proven && cycles < 500) {
        tick(top, u0, u1, u2, u3);
        cycles++;
    }

    if (!top->unsat_proven) { printf("DEBUG Test2: sat=%d unsat=%d conflicts=%u decisions=%u cycles=%d\n", top->sat_found, top->unsat_proven, top->conflict_count, top->decision_count, cycles); }
    assert(top->unsat_proven == 1);
    assert(top->sat_found == 0);
    assert(top->conflict_count == 2);
    printf("[PASS] Test 2 (UNSAT exhaustion): conflicts=%u decisions=%u cycles=%d\n",
           top->conflict_count, top->decision_count, cycles);

    delete top;
    return 0;
}
