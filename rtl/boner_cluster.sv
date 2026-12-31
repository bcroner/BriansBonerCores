`timescale 1ns / 1ps

module boner_cluster #(
    parameter int NUM_CORES = 4,
    parameter int CORE_ID_BASE = 0
)(
    input  logic         clk,
    input  logic         rst_n,
    input  logic [3:0]   irq_sched,
    input  logic         dma_vreg_we,
    input  logic [3:0]   dma_core_mask,
    input  logic [4:0]   dma_vreg_idx,
    input  logic [255:0] dma_vreg_data,
    input  logic [3:0]   l1_req_valid,
    input  logic [3:0]   l1_req_we,
    input  logic [255:0] l1_req_addr_flat,
    input  logic [255:0] l1_req_wdata_flat,
    output logic [3:0]   l1_req_grant,
    output logic [63:0]  l1_rdata,
    output logic         snoop_valid,
    output logic [63:0]  snoop_addr,
    output logic [255:0] core_r10_flat,
    output logic [3:0]   core_halted
);
    logic [63:0] shared_l1 [0:255] /*verilator public_flat_rw*/;
    logic [1:0]  rr_ptr            /*verilator public_flat_rw*/;
    logic [1:0]  grant_idx;
    logic        any_req;

    always_comb begin
        any_req   = 1'b0;
        grant_idx = rr_ptr;
        for (int k = 0; k < 4; k++) begin
            logic [1:0] idx;
            idx = rr_ptr + 2'(k);
            if (!any_req && l1_req_valid[idx]) begin
                any_req   = 1'b1;
                grant_idx = idx;
            end
        end
        l1_req_grant = any_req ? (4'b0001 << grant_idx) : 4'b0000;
    end

    wire [63:0] sel_addr  = l1_req_addr_flat[grant_idx * 64 +: 64];
    wire [63:0] sel_wdata = l1_req_wdata_flat[grant_idx * 64 +: 64];

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rr_ptr <= 2'd0; l1_rdata <= 64'd0; snoop_valid <= 1'b0; snoop_addr <= 64'd0;
        end else begin
            snoop_valid <= 1'b0;
            if (any_req) begin
                rr_ptr <= grant_idx + 2'd1;
                if (l1_req_we[grant_idx]) begin
                    snoop_valid <= 1'b1;
                    snoop_addr  <= sel_addr;
                end else begin
                    l1_rdata <= shared_l1[sel_addr[10:3]];
                end
            end
        end
    end

    // The shared L1 words, one register each so that reset can clear them all
    // (a reset loop over the array is not accepted by Verilator or Yosys).
    wire l1_wr = any_req && l1_req_we[grant_idx];
    genvar w;
    generate
        for (w = 0; w < 256; w = w + 1) begin : gen_l1_word
            always_ff @(posedge clk or negedge rst_n) begin
                if (!rst_n)                              shared_l1[w] <= 64'd0;
                else if (l1_wr && sel_addr[10:3] == 8'(w)) shared_l1[w] <= sel_wdata;
            end
        end
    endgenerate

    wire [31:0] unused_id [0:3];
    wire [63:0] unused_cycles [0:3];
    genvar c;
    generate
        for (c = 0; c < NUM_CORES; c = c + 1) begin : gen_cluster_cores
            boner_core #(.CORE_ID(CORE_ID_BASE + c)) u_core (
                .clk(clk), .rst_n(rst_n), .irq_sched(irq_sched[c]),
                .ext_vreg_we(dma_vreg_we & dma_core_mask[c]),
                .ext_vreg_idx(dma_vreg_idx), .ext_vreg_wdata(dma_vreg_data),
                .core_id_out(unused_id[c]), .cycle_count(unused_cycles[c]),
                .debug_r10(core_r10_flat[c * 64 +: 64]), .halted(core_halted[c])
            );
        end
    endgenerate
endmodule
