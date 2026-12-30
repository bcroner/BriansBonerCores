#pragma once
#include "CoreSim.hpp"
#include <deque>
#include <memory>
#include <optional>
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
    std::optional<ArchContext> saved_ctx = std::nullopt;
};

class CoreScheduler {
public:
    explicit CoreScheduler(size_t num_cores, uint64_t time_quantum = 4);

    void enqueue_task(SchedTask task);
    void tick_cluster();
    void run_until_idle(uint64_t max_cycles = 100000);
    void print_telemetry() const;

private:
    uint64_t quantum_;
    std::vector<std::unique_ptr<BonerCore>> cores_;
    std::deque<SchedTask> run_queue_;
    std::vector<std::optional<SchedTask>> running_tasks_;
    std::vector<uint64_t> slice_ticks_;
    std::vector<std::string> last_task_names_;
};

} // namespace bbc
