// Two line-wide memory ports (die_port.sv, pcie_rc.sv) onto one crossbar port.
// They take turns; a request stays chosen until it is taken. The top bit of the
// id says whose read an answer belongs to.
module line_arb (
    input  logic              clk,
    input  logic              rst_n,
    input  logic [1:0]        a_req,
    input  logic [1:0]        a_we,
    input  logic [1:0][5:0]   a_id,
    input  logic [1:0][63:0]  a_addr,
    input  logic [1:0][511:0] a_wline,
    input  logic [1:0][63:0]  a_lmask,
    output logic [1:0]        a_acc,
    output logic [1:0]        a_rsp_valid,
    output logic              m_req,
    output logic              m_we,
    output logic [6:0]        m_id,
    output logic [63:0]       m_addr,
    output logic [511:0]      m_wline,
    output logic [63:0]       m_lmask,
    input  logic              m_acc,
    input  logic              m_rsp_valid,
    input  logic              m_rsp_who          // the id's top bit
);
    logic held, last, sel;
    assign sel     = held ? last : last ? !a_req[0] : a_req[1];
    assign m_req   = a_req[sel];
    assign m_we    = a_we[sel];
    assign m_id    = {sel, a_id[sel]};
    assign m_addr  = a_addr[sel];
    assign m_wline = a_wline[sel];
    assign m_lmask = a_lmask[sel];
    always_comb
        for (int i = 0; i < 2; i++) begin
            a_acc[i]       = m_acc && sel == 1'(i);
            a_rsp_valid[i] = m_rsp_valid && m_rsp_who == 1'(i);
        end
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) begin
            held <= 1'b0;
            last <= 1'b0;
        end else if (m_req) begin
            held <= !m_acc;
            last <= sel;
        end
endmodule : line_arb
