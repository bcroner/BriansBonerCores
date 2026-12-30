#include "CoreSim.hpp"

namespace bbc {

BonerCore::BonerCore(uint32_t id) : id_(id) {
    reset();
}

void BonerCore::reset() {
    pc_ = 0;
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

uint32_t BonerCore::pack_3sat_clause(uint8_t v0, bool n0, uint8_t v1, bool n1, uint8_t v2, bool n2) {
    uint32_t l0 = (v0 & 0x3F) | (n0 ? 0x200 : 0);
    uint32_t l1 = (v1 & 0x3F) | (n1 ? 0x200 : 0);
    uint32_t l2 = (v2 & 0x3F) | (n2 ? 0x200 : 0);
    return l0 | (l1 << 10) | (l2 << 20);
}

uint64_t BonerCore::eval_3sat_hw(uint64_t clause, uint64_t assignment) {
    for (int i = 0; i < 3; ++i) {
        uint16_t lit = (clause >> (i * 10)) & 0x3FF;
        uint8_t var_idx = lit & 0x3F;
        bool neg = (lit >> 9) & 0x1;
        bool val = ((assignment >> var_idx) & 0x1) ^ neg;
        if (val) return 1;
    }
    return 0;
}

uint64_t BonerCore::eval_3sat_v8_hw(const VReg256& clauses, uint64_t assignment) {
    uint64_t mask = 0;
    for (int lane = 0; lane < 8; ++lane) {
        uint64_t word = clauses[lane / 2];
        uint32_t clause32 = static_cast<uint32_t>((word >> ((lane % 2) * 32)) & 0xFFFFFFFFULL);
        if (eval_3sat_hw(clause32, assignment)) {
            mask |= (1ULL << lane);
        }
    }
    return mask;
}

uint64_t BonerCore::bdb_delta_pack_hw(uint64_t curr, uint64_t prev) {
    uint64_t out = 0;
    for (int i = 0; i < 4; ++i) {
        uint16_t c = (curr >> (i * 16)) & 0xFFFF;
        uint16_t p = (prev >> (i * 16)) & 0xFFFF;
        uint16_t d = static_cast<uint16_t>(c - p);
        out |= (static_cast<uint64_t>(d) << (i * 16));
    }
    return out;
}

void BonerCore::step_cycle() {
    if (halted_) return;
    stats_.cycles++;
    regs_[0] = 0;
    vregs_[0].fill(0);

    size_t idx = pc_ / 4;
    if (idx >= imem_.size()) {
        halted_ = true;
        return;
    }

    uint32_t inst = imem_[idx];
    uint8_t opcode = inst & 0x7F;
    uint8_t rd     = (inst >> 7) & 0x1F;
    uint8_t funct3 = (inst >> 12) & 0x7;
    uint8_t rs1    = (inst >> 15) & 0x1F;
    uint8_t rs2    = (inst >> 20) & 0x1F;
    int32_t imm_i  = static_cast<int32_t>(inst) >> 20;

    switch (opcode) {
        case 0x13: // OP-IMM (ADDI)
            if (funct3 == 0x0 && rd != 0) regs_[rd] = regs_[rs1] + imm_i;
            pc_ += 4;
            break;
        case 0x33: // OP-REG (ADD)
            if (funct3 == 0x0 && rd != 0) regs_[rd] = regs_[rs1] + regs_[rs2];
            pc_ += 4;
            break;
        case 0x0B: // CUSTOM-0 (BriansArch ISA)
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
        case 0x73: // SYSTEM (EBREAK)
            halted_ = true;
            break;
        default:
            pc_ += 4;
            break;
    }
    stats_.retired_insts++;
}

uint32_t BonerCore::encode_addi(uint8_t rd, uint8_t rs1, int16_t imm) {
    return ((static_cast<uint32_t>(imm) & 0xFFF) << 20) | (rs1 << 15) | (0x0 << 12) | (rd << 7) | 0x13;
}

uint32_t BonerCore::encode_add(uint8_t rd, uint8_t rs1, uint8_t rs2) {
    return (rs2 << 20) | (rs1 << 15) | (0x0 << 12) | (rd << 7) | 0x33;
}

uint32_t BonerCore::encode_sat3_eval(uint8_t rd, uint8_t rs1, uint8_t rs2) {
    return (rs2 << 20) | (rs1 << 15) | (0x0 << 12) | (rd << 7) | 0x0B;
}

uint32_t BonerCore::encode_bdb_pack(uint8_t rd, uint8_t rs1, uint8_t rs2) {
    return (rs2 << 20) | (rs1 << 15) | (0x1 << 12) | (rd << 7) | 0x0B;
}

uint32_t BonerCore::encode_sat3_eval_v8(uint8_t rd, uint8_t vs1, uint8_t rs2) {
    return (rs2 << 20) | (vs1 << 15) | (0x2 << 12) | (rd << 7) | 0x0B;
}

uint32_t BonerCore::encode_ebreak() {
    return 0x00100073;
}

} // namespace bbc
