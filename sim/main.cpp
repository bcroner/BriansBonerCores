#include "CoreScheduler.hpp"
#include <iostream>

using namespace bbc;

int main() {
    CoreScheduler sched(4);

    // Task 1: General Compute (Fibonacci/Accumulator kernel)
    SchedTask gen_task{
        101, "GeneralCompute_ALU", WorkloadType::GeneralCompute,
        {
            BonerCore::encode_addi(1, 0, 21),
            BonerCore::encode_addi(2, 0, 21),
            BonerCore::encode_add(10, 1, 2),
            BonerCore::encode_ebreak()
        },
        {}, 5
    };

    // Task 2: 3SAT Logic Acceleration (Clause: x0 OR !x1 OR x2, Assignment: 0b010 -> x1=1)
    uint64_t clause = (0) | ((0x200 | 1) << 10) | (2 << 20);
    SchedTask sat_task{
        102, "3SAT_ClauseSolver", WorkloadType::Sat3Logic,
        {
            BonerCore::encode_sat3_eval(10, 1, 2),
            BonerCore::encode_ebreak()
        },
        {{1, clause}, {2, 0b000}}, 10
    };

    // Task 3: BriansDB Compression (Delta-pack 4x 16-bit lanes)
    SchedTask bdb_task{
        103, "BriansDB_DeltaPack", WorkloadType::BriansDBComp,
        {
            BonerCore::encode_bdb_pack(10, 1, 2),
            BonerCore::encode_ebreak()
        },
        {{1, 0x0040003000200010ULL}, {2, 0x003F002E001D000CULL}}, 8
    };

    sched.enqueue_task(gen_task);
    sched.enqueue_task(sat_task);
    sched.enqueue_task(bdb_task);

    sched.run_until_idle();
    sched.print_telemetry();
    return 0;
}
