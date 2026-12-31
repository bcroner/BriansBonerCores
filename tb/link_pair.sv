// Two die ports joined by one link, for tests/tb_link.cpp: port A (die 0) and
// port B (die 1), each with its register interface and bus master brought out.
module link_pair #(
    parameter int unsigned WIDTH   = 16,
    parameter int unsigned LAT     = 8,
    parameter int unsigned CREDITS = 8
)(
    input  logic               clk,
    input  logic               rst_n,
    input  logic [1:0]         cfg_req,
    input  logic [1:0]         cfg_we,
    input  logic [63:0]        cfg_addr  [2],
    input  logic [63:0]        cfg_wdata [2],
    output logic [1:0]         cfg_ack,
    output logic [63:0]        cfg_rdata [2],
    output logic [1:0]         m_req,
    output logic [1:0]         m_we,
    output logic [1:0]         m_line,
    output logic [63:0]        m_addr    [2],
    output logic [63:0]        m_wdata   [2],
    output logic [7:0]         m_wmask   [2],
    input  logic [1:0]         m_gnt,
    input  logic [511:0]       m_rline   [2],
    output logic [1:0]         irq,
    output logic [63:0]        flits     [2]
);
    logic [1:0]   tv, tr, td, rv, rr, rd;
    logic [63:0]  ta [2], tm [2], ra [2], rm [2];
    logic [511:0] tq [2], rq [2];
    genvar p;
    generate
        for (p = 0; p < 2; p++) begin : gen_port
            die_port #(.NLINK(1), .NUM_HARTS(1), .DIE_ID(p), .RAM_BYTES(64'h10000)) u_port (
                .clk(clk), .rst_n(rst_n),
                .cfg_req(cfg_req[p]), .cfg_we(cfg_we[p]), .cfg_addr(cfg_addr[p]), .cfg_wdata(cfg_wdata[p]),
                .cfg_ack(cfg_ack[p]), .cfg_rdata(cfg_rdata[p]),
                .tx_valid(tv[p]), .tx_ready(tr[p]), .tx_doorbell(td[p]), .tx_addr(ta[p]),
                .tx_data(tq[p]), .tx_mask(tm[p]),
                .rx_valid(rv[p]), .rx_ready(rr[p]), .rx_doorbell(rd[p]), .rx_addr(ra[p]),
                .rx_data(rq[p]), .rx_mask(rm[p]),
                .m_req(m_req[p]), .m_we(m_we[p]), .m_line(m_line[p]), .m_addr(m_addr[p]),
                .m_wdata(m_wdata[p]), .m_wmask(m_wmask[p]), .m_gnt(m_gnt[p]), .m_rline(m_rline[p]),
                .irq(irq[p])
            );
        end
    endgenerate
    die_link #(.WIDTH(WIDTH), .LAT(LAT), .CREDITS(CREDITS)) u_link (
        .clk(clk), .rst_n(rst_n),
        .a_tx_valid(tv[0]), .a_tx_ready(tr[0]), .a_tx_doorbell(td[0]), .a_tx_addr(ta[0]),
        .a_tx_data(tq[0]), .a_tx_mask(tm[0]),
        .a_rx_valid(rv[0]), .a_rx_ready(rr[0]), .a_rx_doorbell(rd[0]), .a_rx_addr(ra[0]),
        .a_rx_data(rq[0]), .a_rx_mask(rm[0]),
        .b_tx_valid(tv[1]), .b_tx_ready(tr[1]), .b_tx_doorbell(td[1]), .b_tx_addr(ta[1]),
        .b_tx_data(tq[1]), .b_tx_mask(tm[1]),
        .b_rx_valid(rv[1]), .b_rx_ready(rr[1]), .b_rx_doorbell(rd[1]), .b_rx_addr(ra[1]),
        .b_rx_data(rq[1]), .b_rx_mask(rm[1]),
        .a_to_b_flits(flits[0]), .b_to_a_flits(flits[1])
    );
endmodule : link_pair
