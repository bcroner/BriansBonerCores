#pragma once
#include "CoreSim.hpp"
#include <deque>
#include <memory>
#include <string>
#include <vector>

namespace bbc {

struct SchedTask {
    uint64_t tid;
    std::string name;
    WorkloadType type;
    std::vector<uint32_t> bytecode;
    std::vector<std::pair<uint8_t, uint64_t>> init_regs;
    std::vector<std::pair<uint8_t, VReg256>> init_vregs;
    uint8_t priority;
};

class CoreScheduler {
public:
    explicit CoreScheduler(size_t num_cores);

    void enqueue_task(SchedTask task);
    void tick_cluster();
    void run_until_idle(uint64_t max_cycles = 100000);
    void print_telemetry() const;

private:
    std::vector<std::unique_ptr<BonerCore>> cores_;
    std::deque<SchedTask> run_queue_;
    std::vector<std::string> active_task_names_;
};

} // namespace bbc
