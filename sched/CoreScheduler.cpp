#include "CoreScheduler.hpp"
#include <algorithm>
#include <iostream>

namespace bbc {

CoreScheduler::CoreScheduler(size_t num_cores, uint64_t time_quantum)
    : quantum_(time_quantum) {
    cores_.reserve(num_cores);
    running_tasks_.resize(num_cores);
    slice_ticks_.resize(num_cores, 0);
    last_task_names_.resize(num_cores, "IDLE");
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
        bool preempt = false;
        if (!cores_[i]->is_halted() && running_tasks_[i].has_value() &&
            slice_ticks_[i] >= quantum_ && !run_queue_.empty()) {
            // Fire hardware timer interrupt to latch mepc/mcause
            cores_[i]->step_cycle(true);
            ArchContext ctx = cores_[i]->save_context();
            ctx.pc = ctx.mepc; // Resume at interrupted PC when scheduled again
            SchedTask preempted = std::move(*running_tasks_[i]);
            preempted.saved_ctx = ctx;
            running_tasks_[i].reset();
            enqueue_task(std::move(preempted));
            preempt = true;
        }

        if ((cores_[i]->is_halted() || preempt) && !run_queue_.empty()) {
            SchedTask next = std::move(run_queue_.front());
            run_queue_.pop_front();

            last_task_names_[i] = next.name;
            slice_ticks_[i] = 0;
            if (next.saved_ctx.has_value()) {
                cores_[i]->restore_context(*next.saved_ctx, next.bytecode, next.type);
            } else {
                cores_[i]->reset();
                for (const auto& [r, val] : next.init_regs) cores_[i]->set_reg(r, val);
                for (const auto& [vr, vval] : next.init_vregs) cores_[i]->set_vreg(vr, vval);
                cores_[i]->load_program(next.bytecode, next.type);
            }
            running_tasks_[i] = std::move(next);
        }

        if (!cores_[i]->is_halted()) {
            cores_[i]->step_cycle(false);
            slice_ticks_[i]++;
        }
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
    std::cout << "=== BriansBonerCores Preemptive Cluster Telemetry ===\n";
    for (size_t i = 0; i < cores_.size(); ++i) {
        const auto& s = cores_[i]->stats();
        std::cout << "Core " << i << " [Last: " << last_task_names_[i] << "] "
                  << "Cycles=" << s.cycles
                  << " Retired=" << s.retired_insts
                  << " Preempts=" << s.preemptions
                  << " 3SAT=" << s.sat3_clauses_eval
                  << " BDB=" << s.bdb_bytes_packed << "B"
                  << " Out(x10)=0x" << std::hex << cores_[i]->reg(10) << std::dec << "\n";
    }
}

} // namespace bbc
