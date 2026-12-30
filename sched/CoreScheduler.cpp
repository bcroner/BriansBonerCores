#include "CoreScheduler.hpp"
#include <algorithm>
#include <iostream>

namespace bbc {

CoreScheduler::CoreScheduler(size_t num_cores) {
    cores_.reserve(num_cores);
    active_task_names_.resize(num_cores, "IDLE");
    for (size_t i = 0; i < num_cores; ++i) {
        cores_.push_back(std::make_unique<BonerCore>(static_cast<uint32_t>(i)));
    }
}

void CoreScheduler::enqueue_task(SchedTask task) {
    run_queue_.push_back(std::move(task));
    std::sort(run_queue_.begin(), run_queue_.end(),
              [](const SchedTask& a, const SchedTask& b) { return a.priority > b.priority; });
}

void CoreScheduler::tick_cluster() {
    for (size_t i = 0; i < cores_.size(); ++i) {
        if (cores_[i]->is_halted() && !run_queue_.empty()) {
            SchedTask next = std::move(run_queue_.front());
            run_queue_.pop_front();

            cores_[i]->reset();
            for (const auto& [reg_idx, val] : next.init_regs) {
                cores_[i]->set_reg(reg_idx, val);
            }
            for (const auto& [vreg_idx, vval] : next.init_vregs) {
                cores_[i]->set_vreg(vreg_idx, vval);
            }
            active_task_names_[i] = next.name;
            cores_[i]->load_program(next.bytecode, next.type);
        }
        cores_[i]->step_cycle();
    }
}

void CoreScheduler::run_until_idle(uint64_t max_cycles) {
    for (uint64_t c = 0; c < max_cycles; ++c) {
        bool any_active = !run_queue_.empty();
        for (const auto& core : cores_) {
            if (!core->is_halted()) any_active = true;
        }
        if (!any_active) break;
        tick_cluster();
    }
}

void CoreScheduler::print_telemetry() const {
    std::cout << "=== BriansBonerCores Cluster Telemetry ===\n";
    for (size_t i = 0; i < cores_.size(); ++i) {
        const auto& s = cores_[i]->stats();
        std::cout << "Core " << i << " [" << active_task_names_[i] << "] "
                  << "Cycles=" << s.cycles
                  << " Retired=" << s.retired_insts
                  << " 3SAT_Clauses=" << s.sat3_clauses_eval
                  << " BDB_Packed=" << s.bdb_bytes_packed << "B"
                  << " Out(x10)=0x" << std::hex << cores_[i]->reg(10) << std::dec << "\n";
    }
}

} // namespace bbc
