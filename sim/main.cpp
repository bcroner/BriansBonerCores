#include "CoreScheduler.hpp"
#include <iostream>

using namespace bbc;

int main() {
    CoreScheduler sched(4);

    SchedTask gen_task{
        101, "GeneralCompute_ALU", WorkloadType::GeneralCompute,
        {
            BonerCore::encode_addi(1, 0, 21),
            BonerCore::encode_addi(2, 0, 21),
            BonerCore::encode_add(10, 1, 2),
            BonerCore::encode_ebreak()
        },
        {}, {}, 5
    };

    uint64_t clause = BonerCore::pack_3sat_clause(0, false, 1, true, 2, false);
    SchedTask sat_task{
        102, "3SAT_ScalarSolver", WorkloadType::Sat3Logic,
        {
            BonerCore::encode_sat3_eval(10, 1, 2),
            BonerCore::encode_ebreak()
        },
        {{1, clause}, {2, 0b000}}, {}, 10
    };

    SchedTask bdb_task{
        103, "BriansDB_DeltaPack", WorkloadType::BriansDBComp,
        {
            BonerCore::encode_bdb_pack(10, 1, 2),
            BonerCore::encode_ebreak()
        },
        {{1, 0x0040003000200010ULL}, {2, 0x003F002E001D000CULL}}, {}, 8
    };

    uint32_t c_sat   = BonerCore::pack_3sat_clause(0, false, 1, false, 2, false);
    uint32_t c_unsat = BonerCore::pack_3sat_clause(0, true,  1, true,  2, true);
    VReg256 v_batch = {
        (static_cast<uint64_t>(c_sat) << 32) | c_unsat,
        (static_cast<uint64_t>(c_sat) << 32) | c_unsat,
        (static_cast<uint64_t>(c_sat) << 32) | c_unsat,
        (static_cast<uint64_t>(c_sat) << 32) | c_unsat
    };
    SchedTask simd_sat_task{
        104, "3SAT_SIMD8_Batch", WorkloadType::Sat3Logic,
        {
            BonerCore::encode_sat3_eval_v8(10, 1, 2),
            BonerCore::encode_ebreak()
        },
        {{2, 0b111}}, {{1, v_batch}}, 12
    };

    sched.enqueue_task(gen_task);
    sched.enqueue_task(sat_task);
    sched.enqueue_task(bdb_task);
    sched.enqueue_task(simd_sat_task);

    sched.run_until_idle();
    sched.print_telemetry();
    return 0;
}
