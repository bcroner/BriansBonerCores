// A Supercompute lane's refill port (128-byte lines) on the die's memory
// (64-byte lines): two transfers for one. An address outside memory is
// answered with an error, which the lane turns into an access fault.
module lane_mem #(
    parameter logic [63:0] RAM_BASE  = 64'h8000_0000,
    parameter logic [63:0] RAM_BYTES = 64'h8_0000_0000
)(
    input  logic          clk,
    input  logic          rst_n,
    input  logic          l_req,
    input  logic          l_we,
    input  logic [63:0]   l_addr,
    input  logic [1023:0] l_wdata,
    input  logic [127:0]  l_wmask,
    output logic          l_ready,
    output logic [1023:0] l_rdata,
    output logic          l_err,
    output logic          m_req,
    output logic          m_we,
    output logic [63:0]   m_addr,
    output logic [511:0]  m_wline,
    output logic [63:0]   m_lmask,
    input  logic          m_gnt,
    input  logic [511:0]  m_rline
);
    logic         hi;                     // the second half
    logic [511:0] lo;
    wire          ok = l_addr >= RAM_BASE && l_addr - RAM_BASE < RAM_BYTES;
    assign m_req   = l_req && ok;
    assign m_we    = l_we;
    assign m_addr  = {l_addr[63:7], hi, 6'd0};
    assign m_wline = hi ? l_wdata[1023:512] : l_wdata[511:0];
    assign m_lmask = hi ? l_wmask[127:64] : l_wmask[63:0];
    assign l_err   = l_req && !ok;
    assign l_ready = l_req && (!ok || (m_gnt && hi));
    assign l_rdata = {m_rline, lo};
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)     hi <= 1'b0;
        else if (m_gnt) hi <= !hi;
    always_ff @(posedge clk)
        if (m_gnt && !hi) lo <= m_rline;
    wire unused_ok = &{1'b0, l_addr[6:0]};
endmodule : lane_mem
