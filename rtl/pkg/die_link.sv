// One die-to-die link: full duplex between die a and die b.
//
// Stands in for the pair of PCIe 6.0 x16 controllers and PHYs (vendor IP):
// it has their transaction-layer behavior (lossless, in order per channel,
// flow controlled) and LAT cycles of latency, and moves one 64-byte packet per
// cycle each way, which at 2 GHz is the 128 GB/s of an x16 link. Encoding, retry
// and training belong to the IP.
module die_link
    import die_link_pkg::*;
#(
    parameter int unsigned LAT = 8
)(
    input  logic      clk,
    input  logic      rst_n,
    // die a: transmit, receive
    input  logic      a_treq_valid, output logic a_treq_ready, input  link_req_t a_treq,
    input  logic      a_tcpl_valid, output logic a_tcpl_ready, input  link_cpl_t a_tcpl,
    output logic      a_rreq_valid, input  logic a_rreq_ready, output link_req_t a_rreq,
    output logic      a_rcpl_valid, input  logic a_rcpl_ready, output link_cpl_t a_rcpl,
    // die b
    input  logic      b_treq_valid, output logic b_treq_ready, input  link_req_t b_treq,
    input  logic      b_tcpl_valid, output logic b_tcpl_ready, input  link_cpl_t b_tcpl,
    output logic      b_rreq_valid, input  logic b_rreq_ready, output link_req_t b_rreq,
    output logic      b_rcpl_valid, input  logic b_rcpl_ready, output link_cpl_t b_rcpl
);
    link_pipe #(.W($bits(link_req_t)), .LAT(LAT)) u_ab_req (.clk(clk), .rst_n(rst_n),
        .in_valid(a_treq_valid), .in_ready(a_treq_ready), .in_data(a_treq),
        .out_valid(b_rreq_valid), .out_ready(b_rreq_ready), .out_data(b_rreq));
    link_pipe #(.W($bits(link_cpl_t)), .LAT(LAT)) u_ab_cpl (.clk(clk), .rst_n(rst_n),
        .in_valid(a_tcpl_valid), .in_ready(a_tcpl_ready), .in_data(a_tcpl),
        .out_valid(b_rcpl_valid), .out_ready(b_rcpl_ready), .out_data(b_rcpl));
    link_pipe #(.W($bits(link_req_t)), .LAT(LAT)) u_ba_req (.clk(clk), .rst_n(rst_n),
        .in_valid(b_treq_valid), .in_ready(b_treq_ready), .in_data(b_treq),
        .out_valid(a_rreq_valid), .out_ready(a_rreq_ready), .out_data(a_rreq));
    link_pipe #(.W($bits(link_cpl_t)), .LAT(LAT)) u_ba_cpl (.clk(clk), .rst_n(rst_n),
        .in_valid(b_tcpl_valid), .in_ready(b_tcpl_ready), .in_data(b_tcpl),
        .out_valid(a_rcpl_valid), .out_ready(a_rcpl_ready), .out_data(a_rcpl));
endmodule : die_link
