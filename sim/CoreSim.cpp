#include "CoreSim.hpp"

namespace bbc {

BonerCore::BonerCore(uint32_t id) : id_(id) { reset(); }

void BonerCore::reset() {
    pc_ = 0;
    mepc_ = 0;
    mcause_ = 0;
    mtvec_ = 0x3C0;
    regs_.fill(0);
    for (auto& v : vregs_) v.fill(0);
    halted_ = true;
    stats_ = CoreStats{};
}

void BonerCore::load_program(const std::vector<uint32_t>& prog, WorkloadType wtype) {
    imem_ = prog;
    workload_ = wtype;
    pc_ = 0;
    halted_ = prog.empty();
}

ArchContext BonerCore::save_context() const {
    return ArchContext{pc_, mepc_, mcause_, mtvec_, regs_, vregs_};
}

void BonerCore::restore_context(const ArchContext& ctx, const std::vector<uint32_t>& prog, WorkloadType wtype) {
    imem_ = prog;
    workload_ = wtype;
    pc_ = ctx.pc;
    mepc_ = ctx.mepc;
    mcause_ = ctx.mcause;
    mtvec_ = ctx.mtvec;
    regs_ = ctx.regs;
    vregs_ = ctx.vregs;
    halted_ = prog.empty();
}

uint32_t BonerCore::pack_3sat_clause(uint8_t v0, bool n0, uint8_t v1, bool n1, uint8_t v2, bool n2) {
    uint32_t l0 = (v0 & 0x3F) | (n0 ? 0x200 : 0);
    uint32_t l1 = (v1 & 0x3F) | (n1 ? 0x200 : 0);
    uint32_t l2 = (v2 & 0x3F) | (n2 ? 0x200 : 0);
    return l0 | (l1 << 10) | (l2 << 20);
}

uint64_t BonerCore::eval_3sat_hw(uint64_t clause, uint64_t assignment) {
    for (int i = 0; i < 3; ++i) {
        uint16_t lit = (clause >> (i * 10)) & 0x3FF;
        bool val = ((assignment >> (lit & 0x3F)) & 0x1) ^ ((lit >> 9) & 0x1);
        if (val) return 1;
    }
    return 0;
}

uint64_t BonerCore::eval_3sat_v8_hw(const VReg256& clauses, uint64_t assignment) {
    uint64_t mask = 0;
    for (int lane = 0; lane < 8; ++lane) {
        uint32_t c32 = static_cast<uint32_t>((clauses[lane / 2] >> ((lane % 2) * 32)) & 0xFFFFFFFFULL);
        if (eval_3sat_hw(c32, assignment)) mask |= (1ULL << lane);
    }
    return mask;
}

uint64_t BonerCore::bdb_delta_pack_hw(uint64_t curr, uint64_t prev) {
    uint64_t out = 0;
    for (int i = 0; i < 4; ++i) {
        uint16_t d = static_cast<uint16_t>(((curr >> (i * 16)) & 0xFFFF) - ((prev >> (i * 16)) & 0xFFFF));
        out |= (static_cast<uint64_t>(d) << (i * 16));
    }
    return out;
}

void BonerCore::step_cycle(bool irq_sched) {
    if (halted_) return;
    stats_.cycles++;
    regs_[0] = 0;
    vregs_[0].fill(0);

    if (irq_sched) {
        mepc_ = pc_;
        mcause_ = CAUSE_TIMER;
        pc_ = mtvec_;
        stats_.preemptions++;
        return;
    }

    size_t idx = pc_ / 4;
    if (idx >= imem_.size()) { halted_ = true; return; }

    uint32_t inst   = imem_[idx];
    uint8_t opcode  = inst & 0x7F;
    uint8_t rd      = (inst >> 7) & 0x1F;
    uint8_t funct3  = (inst >> 12) & 0x7;
    uint8_t rs1     = (inst >> 15) & 0x1F;
    uint8_t rs2     = (inst >> 20) & 0x1F;
    uint16_t f12    = (inst >> 20) & 0xFFF;
    int32_t imm_i   = static_cast<int32_t>(inst) >> 20;

    switch (opcode) {
        case 0x13:
            if (funct3 == 0x0 && rd != 0) regs_[rd] = regs_[rs1] + imm_i;
            pc_ += 4;
            break;
        case 0x33:
            if (funct3 == 0x0 && rd != 0) regs_[rd] = regs_[rs1] + regs_[rs2];
            pc_ += 4;
            break;
        case 0x0B:
            if (funct3 == 0x0) {
                if (rd != 0) regs_[rd] = eval_3sat_hw(regs_[rs1], regs_[rs2]);
                stats_.sat3_clauses_eval++;
            } else if (funct3 == 0x1) {
                if (rd != 0) regs_[rd] = bdb_delta_pack_hw(regs_[rs1], regs_[rs2]);
                stats_.bdb_bytes_packed += 8;
            } else if (funct3 == 0x2) {
                if (rd != 0) regs_[rd] = eval_3sat_v8_hw(vregs_[rs1], regs_[rs2]);
                stats_.sat3_clauses_eval += 8;
            }
            pc_ += 4;
            break;
        case 0x73:
            if (funct3 == 0x1) {
                uint64_t old = (f12 == CSR_MTVEC) ? mtvec_ : (f12 == CSR_MEPC) ? mepc_ : (f12 == CSR_MCAUSE) ? mcause_ : 0;
                uint64_t wval = regs_[rs1];
                if (rd != 0) regs_[rd] = old;
                if (f12 == CSR_MTVEC) mtvec_ = wval;
                else if (f12 == CSR_MEPC) mepc_ = wval;
                else if (f12 == CSR_MCAUSE) mcause_ = wval;
                pc_ += 4;
            } else if (funct3 == 0x0 && f12 == 0x302) {
                mcause_ = 0;
                pc_ = mepc_;
            } else {
                halted_ = true;
            }
            break;
        default:
            pc_ += 4;
            break;
    }
    stats_.retired_insts++;
}

uint32_t BonerCore::encode_addi(uint8_t rd, uint8_t rs1, int16_t imm) {
    return ((static_cast<uint32_t>(imm) & 0xFFF) << 20) | (rs1 << 15) | (rd << 7) | 0x13;
}
uint32_t BonerCore::encode_add(uint8_t rd, uint8_t rs1, uint8_t rs2) {
    return (rs2 << 20) | (rs1 << 15) | (rd << 7) | 0x33;
}
uint32_t BonerCore::encode_sat3_eval(uint8_t rd, uint8_t rs1, uint8_t rs2) {
    return (rs2 << 20) | (rs1 << 15) | (rd << 7) | 0x0B;
}
uint32_t BonerCore::encode_bdb_pack(uint8_t rd, uint8_t rs1, uint8_t rs2) {
    return (rs2 << 20) | (rs1 << 15) | (0x1 << 12) | (rd << 7) | 0x0B;
}
uint32_t BonerCore::encode_sat3_eval_v8(uint8_t rd, uint8_t vs1, uint8_t rs2) {
    return (rs2 << 20) | (vs1 << 15) | (0x2 << 12) | (rd << 7) | 0x0B;
}
uint32_t BonerCore::encode_csrrw(uint8_t rd, uint16_t csr, uint8_t rs1) {
    return ((static_cast<uint32_t>(csr) & 0xFFF) << 20) | (rs1 << 15) | (0x1 << 12) | (rd << 7) | 0x73;
}
uint32_t BonerCore::encode_mret() {
    return (0x302 << 20) | 0x73;
}
uint32_t BonerCore::encode_ebreak() {
    return 0x00100073;
}

} // namespace bbc
