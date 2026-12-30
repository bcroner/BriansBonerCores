`timescale 1ns / 1ps

module boner_cluster #(
    parameter int NUM_CORES = 4
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic [3:0]  irq_sched,
    input  logic [3:0]  l1_req_valid,
    input  logic [3:0]  l1_req_we,
    input  logic [63:0] l1_req_addr  [0:3],
    input  logic [63:0] l1_req_wdata [0:3],
    output logic [3:0]  l1_req_grant,
    output logic [63:0] l1_rdata,
    output logic        snoop_valid,
    output logic [63:0] snoop_addr,
    output logic [63:0] core_r10     [0:3],
    output logic [3:0]  core_halted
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

    integer m;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rr_ptr      <= 2'd0;
            l1_rdata    <= 64'd0;
            snoop_valid <= 1'b0;
            snoop_addr  <= 64'd0;
            for (m = 0; m < 256; m = m + 1) shared_l1[m] <= 64'd0;
        end else begin
            snoop_valid <= 1'b0;
            if (any_req) begin
                rr_ptr <= grant_idx + 2'd1;
                if (l1_req_we[grant_idx]) begin
                    shared_l1[l1_req_addr[grant_idx][10:3]] <= l1_req_wdata[grant_idx];
                    snoop_valid <= 1'b1;
                    snoop_addr  <= l1_req_addr[grant_idx];
                end else begin
                    l1_rdata <= shared_l1[l1_req_addr[grant_idx][10:3]];
                end
            end
        end
    end

    wire [31:0] unused_id     [0:3];
    wire [63:0] unused_cycles [0:3];

    genvar c;
    generate
        for (c = 0; c < NUM_CORES; c = c + 1) begin : gen_cluster_cores
            boner_core #(.CORE_ID(c)) u_core (
                .clk         (clk),
                .rst_n       (rst_n),
                .irq_sched   (irq_sched[c]),
                .core_id_out (unused_id[c]),
                .cycle_count (unused_cycles[c]),
                .debug_r10   (core_r10[c]),
                .halted      (core_halted[c])
            );
        end
    endgenerate

endmodule
