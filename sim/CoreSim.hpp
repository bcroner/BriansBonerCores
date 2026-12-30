#pragma once
#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace bbc {

using VReg256 = std::array<uint64_t, 4>;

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
    uint64_t preemptions = 0;
};

struct ArchContext {
    uint64_t pc = 0;
    uint64_t mepc = 0;
    uint64_t mcause = 0;
    uint64_t mtvec = 0x3C0;
    std::array<uint64_t, 32> regs{};
    std::array<VReg256, 32> vregs{};
};

class BonerCore {
public:
    static constexpr uint16_t CSR_MTVEC  = 0x305;
    static constexpr uint16_t CSR_MEPC   = 0x341;
    static constexpr uint16_t CSR_MCAUSE = 0x342;
    static constexpr uint64_t CAUSE_TIMER = 0x8000000000000007ULL;

    explicit BonerCore(uint32_t id);

    void reset();
    void load_program(const std::vector<uint32_t>& prog, WorkloadType wtype);
    void load_dmem_word(size_t word_idx, uint32_t val);
    uint32_t dmem_word(size_t word_idx) const { return dmem_[word_idx & 255]; }
    void step_cycle(bool irq_sched = false);

    ArchContext save_context() const;
    void restore_context(const ArchContext& ctx, const std::vector<uint32_t>& prog, WorkloadType wtype);

    bool is_halted() const { return halted_; }
    uint32_t id() const { return id_; }
    uint64_t pc() const { return pc_; }
    uint64_t mepc() const { return mepc_; }
    uint64_t mcause() const { return mcause_; }
    uint64_t mtvec() const { return mtvec_; }
    WorkloadType workload() const { return workload_; }

    uint64_t reg(size_t idx) const { return regs_[idx & 31]; }
    void set_reg(size_t idx, uint64_t val) { if ((idx & 31) != 0) regs_[idx & 31] = val; }

    VReg256 vreg(size_t idx) const { return vregs_[idx & 31]; }
    void set_vreg(size_t idx, const VReg256& val) { if ((idx & 31) != 0) vregs_[idx & 31] = val; }

    const CoreStats& stats() const { return stats_; }

    static uint32_t encode_addi(uint8_t rd, uint8_t rs1, int16_t imm);
    static uint32_t encode_add(uint8_t rd, uint8_t rs1, uint8_t rs2);
    static uint32_t encode_beq(uint8_t rs1, uint8_t rs2, int16_t offset);
    static uint32_t encode_bne(uint8_t rs1, uint8_t rs2, int16_t offset);
    static uint32_t encode_sat3_eval(uint8_t rd, uint8_t rs1, uint8_t rs2);
    static uint32_t encode_bdb_pack(uint8_t rd, uint8_t rs1, uint8_t rs2);
    static uint32_t encode_sat3_eval_v8(uint8_t rd, uint8_t vs1, uint8_t rs2);
    static uint32_t encode_vload_3sat(uint8_t vd, uint8_t rs1, int16_t imm);
    static uint32_t encode_imp2_step_v8(uint8_t rd, uint8_t vs1, uint8_t rs2);
    static uint32_t encode_z_carry_adv(uint8_t rd, uint8_t rs1, uint8_t rs2);
    static uint32_t pack_2sat_edge(uint8_t src_v, bool src_t, uint8_t dst_v, bool dst_t);
    static uint32_t encode_csrrw(uint8_t rd, uint16_t csr, uint8_t rs1);
    static uint32_t encode_mret();
    static uint32_t encode_ebreak();
    static uint32_t pack_3sat_clause(uint8_t v0, bool n0, uint8_t v1, bool n1, uint8_t v2, bool n2);

private:
    uint32_t id_;
    uint64_t pc_ = 0;
    uint64_t mepc_ = 0;
    uint64_t mcause_ = 0;
    uint64_t mtvec_ = 0x3C0;
    std::array<uint64_t, 32> regs_{};
    std::array<VReg256, 32> vregs_{};
    std::vector<uint32_t> imem_;
    std::array<uint32_t, 256> dmem_{};
    bool halted_ = true;
    WorkloadType workload_ = WorkloadType::GeneralCompute;
    CoreStats stats_{};

    static uint64_t eval_3sat_hw(uint64_t clause, uint64_t assignment);
    static uint64_t eval_3sat_v8_hw(const VReg256& clauses, uint64_t assignment);
    static uint64_t bdb_delta_pack_hw(uint64_t curr, uint64_t prev);
};

} // namespace bbc
