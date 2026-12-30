`timescale 1ns / 1ps

module boner_core #(
    parameter int CORE_ID = 0
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        irq_sched,
    output logic [63:0] cycle_count,
    output logic [63:0] debug_r10,
    output logic        halted
);

    // Custom BriansArch / RISC-V Opcodes
    localparam logic [6:0] OP_IMM     = 7'b0010011;
    localparam logic [6:0] OP_REG     = 7'b0110011;
    localparam logic [6:0] OP_BRIANS  = 7'b0001011; // Custom-0: 3SAT + BriansDB
    localparam logic [6:0] OP_SYSTEM  = 7'b1110011;

    logic [63:0] pc;
    logic [63:0] regs [0:31];
    logic [31:0] imem [0:255];

    wire [31:0] instr  = imem[pc[9:2]];
    wire [6:0]  opcode = instr[6:0];
    wire [4:0]  rd     = instr[11:7];
    wire [2:0]  funct3 = instr[14:12];
    wire [4:0]  rs1    = instr[19:15];
    wire [4:0]  rs2    = instr[24:20];
    wire [6:0]  funct7 = instr[31:25];
    wire [63:0] imm_i  = {{52{instr[31]}}, instr[31:20]};

    // 3SAT Clause Hardware Accelerator (3 literals packed in rs1, variable assignment in rs2)
    // Each 10-bit literal in rs1[29:0]: bit[9] = negated, bits[5:0] = var index
    function automatic logic eval_3sat(input logic [63:0] clause, input logic [63:0] assign_vec);
        logic [9:0] l0, l1, l2;
        logic v0, v1, v2;
        begin
            l0 = clause[9:0];
            l1 = clause[19:10];
            l2 = clause[29:20];
            v0 = assign_vec[l0[5:0]] ^ l0[9];
            v1 = assign_vec[l1[5:0]] ^ l1[9];
            v2 = assign_vec[l2[5:0]] ^ l2[9];
            eval_3sat = v0 | v1 | v2;
        end
    endfunction

    // BriansDB Hardware Delta-Packer (packs 4x 16-bit deltas into 64-bit word)
    function automatic logic [63:0] bdb_delta_pack(input logic [63:0] curr, input logic [63:0] prev);
        logic [63:0] res;
        begin
            res[15:0]  = curr[15:0]  - prev[15:0];
            res[31:16] = curr[31:16] - prev[31:16];
            res[47:32] = curr[47:32] - prev[47:32];
            res[63:48] = curr[63:48] - prev[63:48];
            bdb_delta_pack = res;
        end
    endfunction

    integer i;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pc <= 64'd0;
            cycle_count <= 64'd0;
            halted <= 1'b0;
            for (i = 0; i < 32; i = i + 1) regs[i] <= 64'd0;
        end else if (!halted && !irq_sched) begin
            cycle_count <= cycle_count + 64'd1;
            regs[0] <= 64'd0;

            case (opcode)
                OP_IMM: begin
                    if (funct3 == 3'b000 && rd != 5'd0)
                        regs[rd] <= regs[rs1] + imm_i;
                    pc <= pc + 64'd4;
                end
                OP_REG: begin
                    if (funct3 == 3'b000 && rd != 5'd0)
                        regs[rd] <= (funct7[5]) ? (regs[rs1] - regs[rs2]) : (regs[rs1] + regs[rs2]);
                    pc <= pc + 64'd4;
                end
                OP_BRIANS: begin
                    if (rd != 5'd0) begin
                        case (funct3)
                            3'b000: regs[rd] <= {63'd0, eval_3sat(regs[rs1], regs[rs2])}; // SAT3_EVAL
                            3'b001: regs[rd] <= bdb_delta_pack(regs[rs1], regs[rs2]);       // BDB_PACK
                            default: regs[rd] <= 64'd0;
                        endcase
                    end
                    pc <= pc + 64'd4;
                end
                OP_SYSTEM: begin
                    halted <= 1'b1;
                end
                default: pc <= pc + 64'd4;
            endcase
        end
    end

    assign debug_r10 = regs[10];

endmodule
