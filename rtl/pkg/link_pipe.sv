// One direction of one channel of a die-to-die link: LAT registered stages with
// valid/ready flow control, one packet per cycle, in order.
module link_pipe #(
    parameter int unsigned W   = 8,
    parameter int unsigned LAT = 8
)(
    input  logic         clk,
    input  logic         rst_n,
    input  logic         in_valid,
    output logic         in_ready,
    input  logic [W-1:0] in_data,
    output logic         out_valid,
    input  logic         out_ready,
    output logic [W-1:0] out_data
);
    logic [LAT:0]        v /* verilator split_var */;
    logic [LAT:0]        r /* verilator split_var */;
    logic [LAT:0][W-1:0] d /* verilator split_var */;
    assign v[0]      = in_valid;
    assign d[0]      = in_data;
    assign in_ready  = r[0];
    assign r[LAT]    = out_ready;
    assign out_valid = v[LAT];
    assign out_data  = d[LAT];
    for (genvar i = 0; i < int'(LAT); i++) begin : gen_st
        logic         sv;
        logic [W-1:0] sd;
        assign r[i]   = !sv || r[i+1];
        assign v[i+1] = sv;
        assign d[i+1] = sd;
        always_ff @(posedge clk or negedge rst_n)
            if (!rst_n)    sv <= 1'b0;
            else if (r[i]) sv <= v[i];
        always_ff @(posedge clk)
            if (r[i] && v[i]) sd <= d[i];
    end
endmodule : link_pipe
