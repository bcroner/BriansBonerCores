`timescale 1ns / 1ps

module boner_core #(
    parameter int CORE_ID = 0
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        irq_sched,
    output logic [31:0] core_id_out,
    output logic [63:0] cycle_count,
    output logic [63:0] debug_r10,
    output logic        halted
);

    assign core_id_out = 32'(CORE_ID);

    // Custom BriansArch / RISC-V Opcodes
    localparam logic [6:0] OP_IMM     = 7'b0010011;
    localparam logic [6:0] OP_REG     = 7'b0110011;
    localparam logic [6:0] OP_BRIANS  = 7'b0001011; // Custom-0: 3SAT + SIMD 3SAT + BriansDB
    localparam logic [6:0] OP_SYSTEM  = 7'b1110011;

    logic [63:0]  pc;
    logic [63:0]  regs  [0:31]  /*verilator public_flat_rw*/;
    logic [255:0] vregs [0:31]  /*verilator public_flat_rw*/;
    logic [31:0]  imem  [0:255] /*verilator public_flat_rw*/;

    wire [31:0] instr      = imem[pc[9:2]];
    wire [6:0]  opcode     = instr[6:0];
    wire [4:0]  rd         = instr[11:7];
    wire [2:0]  funct3     = instr[14:12];
    wire [4:0]  rs1        = instr[19:15];
    wire [4:0]  rs2        = instr[24:20];
    wire        funct7_sub = instr[30];
    wire [63:0] imm_i      = {{52{instr[31]}}, instr[31:20]};

    // Scalar 21-bit active literal descriptor: {neg2, var2[5:0], neg1, var1[5:0], neg0, var0[5:0]}
    wire [20:0] sat3_packed = {
        regs[rs1][29], regs[rs1][25:20],
        regs[rs1][19], regs[rs1][15:10],
        regs[rs1][9],  regs[rs1][5:0]
    };

    // 3SAT Single-Clause Hardware Evaluator
    function automatic logic eval_3sat(input logic [20:0] clause_packed, input logic [63:0] assign_vec);
        logic v0, v1, v2;
        begin
            v0 = assign_vec[clause_packed[5:0]]   ^ clause_packed[6];
            v1 = assign_vec[clause_packed[12:7]]  ^ clause_packed[13];
            v2 = assign_vec[clause_packed[19:14]] ^ clause_packed[20];
            eval_3sat = v0 | v1 | v2;
        end
    endfunction

    // 8-Wide SIMD 3SAT Parallel Lane Evaluators (256-bit vregs[rs1] -> 8-bit SAT bitmask)
    wire [7:0] sat3_v8_mask;

    genvar lane;
    generate
        for (lane = 0; lane < 8; lane = lane + 1) begin : gen_sat3_simd8
            wire [20:0] lane_packed = {
                vregs[rs1][lane*32 + 29], vregs[rs1][lane*32 + 25 : lane*32 + 20],
                vregs[rs1][lane*32 + 19], vregs[rs1][lane*32 + 15 : lane*32 + 10],
                vregs[rs1][lane*32 + 9],  vregs[rs1][lane*32 + 5  : lane*32 + 0]
            };
            assign sat3_v8_mask[lane] = eval_3sat(lane_packed, regs[rs2]);
        end
    endgenerate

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
            for (i = 0; i < 32; i = i + 1) begin
                regs[i]  <= 64'd0;
                vregs[i] <= 256'd0;
            end
        end else if (!halted && !irq_sched) begin
            cycle_count <= cycle_count + 64'd1;
            regs[0]  <= 64'd0;
            vregs[0] <= 256'd0;

            case (opcode)
                OP_IMM: begin
                    if (funct3 == 3'b000 && rd != 5'd0)
                        regs[rd] <= regs[rs1] + imm_i;
                    pc <= pc + 64'd4;
                end
                OP_REG: begin
                    if (funct3 == 3'b000 && rd != 5'd0)
                        regs[rd] <= funct7_sub ? (regs[rs1] - regs[rs2]) : (regs[rs1] + regs[rs2]);
                    pc <= pc + 64'd4;
                end
                OP_BRIANS: begin
                    if (rd != 5'd0) begin
                        case (funct3)
                            3'b000: regs[rd] <= {63'd0, eval_3sat(sat3_packed, regs[rs2])}; // SAT3_EVAL
                            3'b001: regs[rd] <= bdb_delta_pack(regs[rs1], regs[rs2]);      // BDB_PACK
                            3'b010: regs[rd] <= {56'd0, sat3_v8_mask};                     // SAT3_EVAL_V8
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
