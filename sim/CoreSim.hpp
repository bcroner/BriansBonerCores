#pragma once
#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace bbc {

enum class WorkloadType : uint8_t {
    GeneralCompute = 0,
    Sat3Logic      = 1,
    BriansDBComp   = 2
};

struct CoreStats {
    uint64_t cycles = 0;
    uint64_t retired_insts = 0;
    uint64_t sat3_clauses_eval = 0;
    uint64_t bdb_bytes_packed = 0;
};

class BonerCore {
public:
    explicit BonerCore(uint32_t id);

    void reset();
    void load_program(const std::vector<uint32_t>& prog, WorkloadType wtype);
    void step_cycle();

    bool is_halted() const { return halted_; }
    uint32_t id() const { return id_; }
    WorkloadType workload() const { return workload_; }
    uint64_t reg(size_t idx) const { return regs_[idx & 31]; }
    void set_reg(size_t idx, uint64_t val) { if (idx != 0) regs_[idx & 31] = val; }
    const CoreStats& stats() const { return stats_; }

    // ISA Encoders (RV64I + BriansArch Custom-0)
    static uint32_t encode_addi(uint8_t rd, uint8_t rs1, int16_t imm);
    static uint32_t encode_add(uint8_t rd, uint8_t rs1, uint8_t rs2);
    static uint32_t encode_sat3_eval(uint8_t rd, uint8_t rs1, uint8_t rs2);
    static uint32_t encode_bdb_pack(uint8_t rd, uint8_t rs1, uint8_t rs2);
    static uint32_t encode_ebreak();

private:
    uint32_t id_;
    uint64_t pc_ = 0;
    std::array<uint64_t, 32> regs_{};
    std::vector<uint32_t> imem_;
    bool halted_ = true;
    WorkloadType workload_ = WorkloadType::GeneralCompute;
    CoreStats stats_{};

    static uint64_t eval_3sat_hw(uint64_t clause, uint64_t assignment);
    static uint64_t bdb_delta_pack_hw(uint64_t curr, uint64_t prev);
};

} // namespace bbc
