// Two die ports (dies 0 and 1) joined by one link, for tests/tb_link.cpp: each
// port's register interface, memory port and accelerator port brought out.
module link_pair
    import die_link_pkg::*;
#(
    parameter int unsigned LAT = 8
)(
    input  logic               clk,
    input  logic               rst_n,
    input  logic               cut,            // the wires carry nothing
    input  logic [1:0][3:0]    inj,
    output logic [1:0]         up,
    output logic [31:0]        n_bad,
    output logic [31:0]        n_replay,
    input  logic [1:0]         s_req,
    input  logic [1:0]         s_we,
    input  logic [1:0][63:0]   s_addr,
    input  logic [1:0][63:0]   s_wdata,
    output logic [1:0]         s_ack,
    output logic [1:0][63:0]   s_rdata,
    output logic [1:0]         m_req,
    output logic [1:0]         m_we,
    output logic [1:0][63:0]   m_addr,
    output logic [1:0][511:0]  m_wline,
    output logic [1:0][63:0]   m_lmask,
    output logic [1:0][5:0]    m_id,
    input  logic [1:0]         m_acc,
    input  logic [1:0]         m_rsp_valid,
    input  logic [1:0][5:0]    m_rsp_id,
    input  logic [1:0][511:0]  m_rsp_line,
    output logic [1:0]         t_req,
    output logic [1:0][63:0]   t_off,
    input  logic [1:0]         t_ack,
    input  logic [1:0][63:0]   t_rdata,
    output logic [1:0][63:0]   mbox_o          // [p]: the mailbox port p's doorbells land in
);
    logic      [1:0][ND-1:0] tqv, tqr, tcv, tcr, rqv, rqr, rcv, rcr;
    link_req_t [1:0]         tq;
    link_cpl_t [1:0]         tc;
    link_req_t [1:0][ND-1:0] rq;
    link_cpl_t [1:0][ND-1:0] rc;
    logic      [1:0]         t_we, hrdy, irq;
    logic      [1:0][63:0]   t_wdata;
    logic      [1:0][7:0]    t_wmask;
    for (genvar p = 0; p < 2; p++) begin : gen_port
        die_port #(.SELF(2'(p)), .MEM_BYTES(64'h10000), .REG_BYTES(64'h1000), .TIMEOUT(5000)) u_port (
            .clk(clk), .rst_n(rst_n), .link_up(up[p] ? ND'(1) << (1 - p) : '0),
            .treq_valid(tqv[p]), .treq_ready(tqr[p]), .treq(tq[p]),
            .tcpl_valid(tcv[p]), .tcpl_ready(tcr[p]), .tcpl(tc[p]),
            .rreq_valid(rqv[p]), .rreq_ready(rqr[p]), .rreq(rq[p]),
            .rcpl_valid(rcv[p]), .rcpl_ready(rcr[p]), .rcpl(rc[p]),
            .s_req(s_req[p]), .s_we(s_we[p]), .s_addr(s_addr[p]), .s_wdata(s_wdata[p]), .s_wmask(8'hFF),
            .s_ack(s_ack[p]), .s_rdata(s_rdata[p]),
            .m_req(m_req[p]), .m_we(m_we[p]), .m_addr(m_addr[p]), .m_wline(m_wline[p]), .m_lmask(m_lmask[p]),
            .m_id(m_id[p]), .m_acc(m_acc[p]), .m_rsp_valid(m_rsp_valid[p]), .m_rsp_id(m_rsp_id[p]), .m_rsp_line(m_rsp_line[p]),
            .t_req(t_req[p]), .t_we(t_we[p]), .t_off(t_off[p]), .t_wdata(t_wdata[p]), .t_wmask(t_wmask[p]),
            .t_ack(t_ack[p]), .t_rdata(t_rdata[p]),
            .hdb_valid(1'b0), .hdb_ready(hrdy[p]), .hdb_data(64'd0), .irq(irq[p])
        );
        for (genvar d = 0; d < int'(ND); d++) begin : gen_tie
            if (d != 1 - p) begin : gen_none
                assign tqr[p][d] = 1'b0;
                assign tcr[p][d] = 1'b0;
                assign rqv[p][d] = 1'b0;
                assign rcv[p][d] = 1'b0;
                assign rq[p][d]  = '0;
                assign rc[p][d]  = '0;
            end
        end
    end
    assign mbox_o[0] = gen_port[1].u_port.mbox[0];
    assign mbox_o[1] = gen_port[0].u_port.mbox[1];
    die_link #(.LAT(LAT)) u_link (
        .clk(clk), .rst_n(rst_n), .cut(cut), .inj(inj), .a_up(up[0]), .b_up(up[1]), .n_bad(n_bad), .n_replay(n_replay),
        .a_treq_valid(tqv[0][1]), .a_treq_ready(tqr[0][1]), .a_treq(tq[0]),
        .a_tcpl_valid(tcv[0][1]), .a_tcpl_ready(tcr[0][1]), .a_tcpl(tc[0]),
        .a_rreq_valid(rqv[0][1]), .a_rreq_ready(rqr[0][1]), .a_rreq(rq[0][1]),
        .a_rcpl_valid(rcv[0][1]), .a_rcpl_ready(rcr[0][1]), .a_rcpl(rc[0][1]),
        .b_treq_valid(tqv[1][0]), .b_treq_ready(tqr[1][0]), .b_treq(tq[1]),
        .b_tcpl_valid(tcv[1][0]), .b_tcpl_ready(tcr[1][0]), .b_tcpl(tc[1]),
        .b_rreq_valid(rqv[1][0]), .b_rreq_ready(rqr[1][0]), .b_rreq(rq[1][0]),
        .b_rcpl_valid(rcv[1][0]), .b_rcpl_ready(rcr[1][0]), .b_rcpl(rc[1][0])
    );
    wire unused_ok = &{1'b0, tqv, tcv, rqr, rcr, t_we, t_wdata, t_wmask, hrdy, irq};
endmodule : link_pair
