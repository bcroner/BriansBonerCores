// Two die ports (die 0 and die 1) joined by one die_link, for tests/tb_link.cpp:
// each port's register interface, memory port and accelerator-register port
// are brought out, index = die.
module link_pair
    import die_link_pkg::*;
#(
    parameter int unsigned LAT       = 8,
    parameter logic [63:0] MEM_BYTES = 64'h10000,
    parameter logic [63:0] REG_BYTES = 64'h100
)(
    input  logic         clk,
    input  logic         rst_n,
    input  logic         up,
    // registers and windows
    input  logic [1:0]   s_req,
    input  logic [1:0]   s_we,
    input  logic [63:0]  s_addr  [2],
    input  logic [63:0]  s_wdata [2],
    input  logic [7:0]   s_wmask [2],
    output logic [1:0]   s_ack,
    output logic [63:0]  s_rdata [2],
    // memory
    output logic [1:0]   m_req,
    output logic [1:0]   m_we,
    output logic [63:0]  m_addr  [2],
    output logic [511:0] m_wline [2],
    output logic [63:0]  m_lmask [2],
    input  logic [1:0]   m_gnt,
    input  logic [511:0] m_rline [2],
    // accelerator registers, reached by the other die
    output logic [1:0]   t_req,
    output logic [1:0]   t_we,
    output logic [63:0]  t_off   [2],
    output logic [63:0]  t_wdata [2],
    output logic [7:0]   t_wmask [2],
    input  logic [1:0]   t_ack,
    input  logic [63:0]  t_rdata [2],
    output logic [1:0]   irq
);
    logic      tqv [2], tqr [2], tcv [2], tcr [2], rqv [2], rqr [2], rcv [2], rcr [2];
    link_req_t tq [2], rq [2];
    link_cpl_t tc [2], rc [2];
    for (genvar p = 0; p < 2; p++) begin : gen_port
        localparam int unsigned O = 1 - p;                 // the other die
        logic      [ND-1:0] vq, vc, yq, yc;
        link_req_t [ND-1:0] iq;
        link_cpl_t [ND-1:0] ic;
        logic               hdb_ready;
        assign tqv[p] = vq[O];
        assign tcv[p] = vc[O];
        assign rqr[p] = yq[O];
        assign rcr[p] = yc[O];
        always_comb begin
            iq    = '0;
            ic    = '0;
            iq[O] = rq[p];
            ic[O] = rc[p];
        end
        die_port #(.SELF(2'(p)), .MEM_BYTES(MEM_BYTES), .REG_BYTES(REG_BYTES), .TIMEOUT(100000)) u_port (
            .clk(clk), .rst_n(rst_n), .link_up(ND'(up) << O),
            .treq_valid(vq), .treq_ready(ND'(tqr[p]) << O), .treq(tq[p]),
            .tcpl_valid(vc), .tcpl_ready(ND'(tcr[p]) << O), .tcpl(tc[p]),
            .rreq_valid(ND'(rqv[p]) << O), .rreq_ready(yq), .rreq(iq),
            .rcpl_valid(ND'(rcv[p]) << O), .rcpl_ready(yc), .rcpl(ic),
            .s_req(s_req[p]), .s_we(s_we[p]), .s_addr(s_addr[p]), .s_wdata(s_wdata[p]), .s_wmask(s_wmask[p]),
            .s_ack(s_ack[p]), .s_rdata(s_rdata[p]),
            .m_req(m_req[p]), .m_we(m_we[p]), .m_addr(m_addr[p]), .m_wline(m_wline[p]), .m_lmask(m_lmask[p]),
            .m_gnt(m_gnt[p]), .m_rline(m_rline[p]),
            .t_req(t_req[p]), .t_we(t_we[p]), .t_off(t_off[p]), .t_wdata(t_wdata[p]), .t_wmask(t_wmask[p]),
            .t_ack(t_ack[p]), .t_rdata(t_rdata[p]),
            .hdb_valid(1'b0), .hdb_ready(hdb_ready), .hdb_data(64'd0), .irq(irq[p])
        );
        wire unused_ok = &{1'b0, vq, vc, yq, yc, hdb_ready};
    end
    die_link #(.LAT(LAT)) u_link (
        .clk(clk), .rst_n(rst_n),
        .a_treq_valid(tqv[0]), .a_treq_ready(tqr[0]), .a_treq(tq[0]),
        .a_tcpl_valid(tcv[0]), .a_tcpl_ready(tcr[0]), .a_tcpl(tc[0]),
        .a_rreq_valid(rqv[0]), .a_rreq_ready(rqr[0]), .a_rreq(rq[0]),
        .a_rcpl_valid(rcv[0]), .a_rcpl_ready(rcr[0]), .a_rcpl(rc[0]),
        .b_treq_valid(tqv[1]), .b_treq_ready(tqr[1]), .b_treq(tq[1]),
        .b_tcpl_valid(tcv[1]), .b_tcpl_ready(tcr[1]), .b_tcpl(tc[1]),
        .b_rreq_valid(rqv[1]), .b_rreq_ready(rqr[1]), .b_rreq(rq[1]),
        .b_rcpl_valid(rcv[1]), .b_rcpl_ready(rcr[1]), .b_rcpl(rc[1])
    );
endmodule : link_pair
