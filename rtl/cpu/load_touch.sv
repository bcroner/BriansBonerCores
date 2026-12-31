// Early load addresses: the ALU pipes compute them out of order, long before
// the loads are performed in order at the ROB head. Their lines are passed
// on, one per cycle, as prefetch hints for the L2.
//
// A hint changes no architectural state and never faults: the user of va_o
// translates it and drops it if it misses in the TLB or is not allowed. Loads
// on a mispredicted path may leave hints behind (as in every core that
// fetches data early, that is visible to a timing side channel).
module load_touch
    import riscv_mclass_pkg::*;
#(
    parameter int unsigned DEPTH = 16
)(
    input  logic            clk,
    input  logic            rst_n,
    input  logic            flush_i,
    input  logic [NUM_ALU-1:0] ld_valid_i,
    input  logic [XLEN-1:0] ld_va_i [NUM_ALU],
    output logic            valid_o,
    output logic [XLEN-1:0] va_o
);
    localparam int unsigned DB = $clog2(DEPTH);
    logic [DEPTH-1:0][57:0] q;
    logic [DB-1:0]          h, t;
    logic [DB:0]            n;
    logic [57:0]            last;           // line pushed last: runs of loads to one line are one hint

    logic [NUM_ALU-1:0]     push;
    logic [57:0]            last_n;
    int unsigned            np;
    always_comb begin
        last_n = last;
        np     = 0;
        push   = '0;
        for (int p = 0; p < int'(NUM_ALU); p++)
            if (ld_valid_i[p] && ld_va_i[p][63:6] != last_n && 32'(n) + np < DEPTH) begin
                push[p] = 1'b1;
                np      = np + 1;
                last_n  = ld_va_i[p][63:6];
            end
    end
    assign valid_o = n != '0;
    assign va_o    = valid_o ? {q[h], 6'd0} : '0;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            q <= '0; h <= '0; t <= '0; n <= '0; last <= '1;
        end else if (flush_i) begin
            h <= '0; t <= '0; n <= '0;
        end else begin
            logic [DB-1:0] k;
            k = t;
            for (int p = 0; p < int'(NUM_ALU); p++)
                if (push[p]) begin
                    q[k] <= ld_va_i[p][63:6];
                    k = k + 1'b1;
                end
            t    <= t + DB'(np);
            last <= last_n;
            if (valid_o) h <= h + 1'b1;
            n    <= n + (DB+1)'(np) - (DB+1)'(valid_o);
        end
    end
endmodule : load_touch
