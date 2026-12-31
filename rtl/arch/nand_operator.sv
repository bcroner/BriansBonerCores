module nand_operator
    import brians_arch_pkg::*;
(
    input  logic           clk,
    input  logic           rst_n,

    // Configuration / load interface from Unit Mux/Demux Fabric.
    // A 320-bit instruction arrives in two 256-bit beats: load_en carries
    // pid, l_addr, r_addr and wb_addr; load_cache_en carries cond_branch_ip and
    // this operator's 16-bit cache block (tag, data, clean flags).
    input  logic           load_en,
    input  nand_inst_t     inst_in,
    input  logic           load_cache_en,
    input  logic [63:0]    branch_ip_in,
    input  cache_block16_t cache_in,

    // Tree cascade bypass inputs from previous reduction level. cascade_*_wired is
    // fixed by the operator's place in the tree: a wired operand always comes from
    // the child operator, and the gate waits for that child to fire.
    input  logic           cascade_l_wired,
    input  logic           cascade_r_wired,
    input  logic           cascade_l_valid,
    input  logic           cascade_l_bit,
    input  logic           cascade_r_valid,
    input  logic           cascade_r_bit,

    // Execution control & outputs
    input  logic           exec_en,
    output logic           ready_to_fire,
    output logic           fired_done,
    output logic           nand_result_bit,
    output logic           branch_taken,
    output logic [63:0]    next_ip,
    output cache_block16_t cache_out
);

    nand_inst_t     inst_reg;
    cache_block16_t cache_reg;
    logic           result_reg;  // NAND output latched when the gate fires

    wire [3:0] l_off  = inst_reg.l_addr[3:0];
    wire [3:0] r_off  = inst_reg.r_addr[3:0];
    wire [3:0] wb_off = inst_reg.wb_addr[3:0];

    // Check dependency scoreboard: both L and R bits must be CLEAN (or supplied via tree cascade).
    // This operator's own pending write-back never blocks its own read: an operand that
    // is also the destination is read before the result replaces it.
    wire l_ready = cascade_l_wired ? cascade_l_valid : (cache_reg.clean[l_off] || (l_off == wb_off));
    wire r_ready = cascade_r_wired ? cascade_r_valid : (cache_reg.clean[r_off] || (r_off == wb_off));

    wire l_val = cascade_l_wired ? cascade_l_bit : cache_reg.data[l_off];
    wire r_val = cascade_r_wired ? cascade_r_bit : cache_reg.data[r_off];

    // Core NAND gate evaluation: ~(L & R)
    wire nand_out = ~(l_val & r_val);

    // Outputs come from the value latched at firing: the write-back can change this
    // operator's own operand bit, which would change nand_out afterwards.
    assign ready_to_fire   = exec_en && !fired_done && l_ready && r_ready;
    assign nand_result_bit = result_reg;
    assign branch_taken    = fired_done && result_reg;
    assign next_ip         = (fired_done && result_reg) ? inst_reg.cond_branch_ip : 64'd0;
    assign cache_out       = cache_reg;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            inst_reg   <= '0;
            cache_reg  <= '0;
            result_reg <= 1'b0;
            fired_done <= 1'b0;
        end else if (load_en) begin
            inst_reg   <= inst_in;
            fired_done <= 1'b0;
        end else if (load_cache_en) begin
            inst_reg.cond_branch_ip <= branch_ip_in;
            cache_reg               <= cache_in;
            // Mark destination write-back bit DIRTY until this NAND gate fires
            cache_reg.clean[wb_off]    <= 1'b0;
            cache_reg.read_ack[wb_off] <= 1'b0;
            fired_done                 <= 1'b0;
        end else if (ready_to_fire) begin
            // Write result bit, mark destination CLEAN, and mark source operands READ_ACK
            cache_reg.data[wb_off]     <= nand_out;
            cache_reg.clean[wb_off]    <= 1'b1;
            cache_reg.read_ack[l_off]  <= 1'b1;
            cache_reg.read_ack[r_off]  <= 1'b1;
            result_reg                 <= nand_out;
            fired_done                 <= 1'b1;
        end
    end

    // pid and the upper address bits route instructions to this operator; the
    // operator itself uses only the 4-bit offsets within its 16-bit block.
    /* verilator lint_off UNUSEDSIGNAL */
    wire unused_ok = &{1'b0, inst_reg.pid, inst_reg.l_addr[63:4], inst_reg.r_addr[63:4],
                       inst_reg.wb_addr[63:4]};
    /* verilator lint_on UNUSEDSIGNAL */

endmodule : nand_operator
