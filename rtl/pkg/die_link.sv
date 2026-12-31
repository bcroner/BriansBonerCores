// One die-to-die link: a controller at each end (link_ctrl.sv) and the PHYs and
// wires between them, which are modelled as LAT cycles each way. The PHYs are
// the analog part of a PCIe 6.0 x16 port or of a short-reach die-to-die port;
// they are vendor IP.
//
// A flit carries a 64-byte line, its address and its checks: 101 bytes. A PHY
// that moves 128 GB/s each way, as an x16 port does, takes 1.27 billion of
// them per second.
//
// inj: flips bits of (or, with all ones in the header CRC, in effect drops)
// the flit that enters the wires in this cycle, for tests.
module die_link
    import die_link_pkg::*;
    import link_phy_pkg::*;
#(
    parameter int unsigned LAT = 8
)(
    input  logic      clk,
    input  logic      rst_n,
    input  logic      cut,                  // the wires carry nothing
    input  logic [1:0][3:0] inj,            // [a to b, b to a]: 0 none, else a pattern (below)
    output logic      a_up, output logic b_up,
    output logic [31:0] n_bad, output logic [31:0] n_replay,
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
    flit_t a_tx, b_tx;
    flit_t [LAT-1:0] ab, ba;
    logic  [LAT-1:0] abv, bav;
    logic [31:0] a_bad, b_bad, a_rep, b_rep;
    assign n_bad    = a_bad + b_bad;
    assign n_replay = a_rep + b_rep;
    link_ctrl u_a (.clk(clk), .rst_n(rst_n), .up(a_up),
        .treq_valid(a_treq_valid), .treq_ready(a_treq_ready), .treq(a_treq),
        .tcpl_valid(a_tcpl_valid), .tcpl_ready(a_tcpl_ready), .tcpl(a_tcpl),
        .rreq_valid(a_rreq_valid), .rreq_ready(a_rreq_ready), .rreq(a_rreq),
        .rcpl_valid(a_rcpl_valid), .rcpl_ready(a_rcpl_ready), .rcpl(a_rcpl),
        .tx(a_tx), .rx_valid(bav[LAT-1]), .rx(ba[LAT-1]), .n_bad(a_bad), .n_replay(a_rep));
    link_ctrl u_b (.clk(clk), .rst_n(rst_n), .up(b_up),
        .treq_valid(b_treq_valid), .treq_ready(b_treq_ready), .treq(b_treq),
        .tcpl_valid(b_tcpl_valid), .tcpl_ready(b_tcpl_ready), .tcpl(b_tcpl),
        .rreq_valid(b_rreq_valid), .rreq_ready(b_rreq_ready), .rreq(b_rreq),
        .rcpl_valid(b_rcpl_valid), .rcpl_ready(b_rcpl_ready), .rcpl(b_rcpl),
        .tx(b_tx), .rx_valid(abv[LAT-1]), .rx(ab[LAT-1]), .n_bad(b_bad), .n_replay(b_rep));

    function automatic flit_t hurt(input flit_t f, input logic [3:0] k);
        flit_t g;
        g = f;
        case (k)
            4'd0:    ;
            4'd1:    g.pkt[17]       = !f.pkt[17];          // one bit of the packet
            4'd2:    g.pkt[300 +: 16] = ~f.pkt[300 +: 16];  // a burst in it
            4'd3:    g.seq[0]        = !f.seq[0];
            4'd4:    g.ack           = f.ack + 8'd1;
            4'd5:    g.cr_req        = ~f.cr_req;
            4'd6:    g.kind          = fl_kind_e'(f.kind ^ 3'd3);
            4'd7:    g.pcrc[31]      = !f.pcrc[31];
            default: g.hcrc          = ~f.hcrc;             // the whole flit is lost
        endcase
        return g;
    endfunction
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) begin
            abv <= '0;
            bav <= '0;
        end else begin
            abv <= LAT'({abv, !cut});
            bav <= LAT'({bav, !cut});
        end
    always_ff @(posedge clk) begin
        ab[0] <= inj[0] == '0 ? a_tx : hurt(a_tx, inj[0]);
        ba[0] <= inj[1] == '0 ? b_tx : hurt(b_tx, inj[1]);
        for (int i = 1; i < int'(LAT); i++) begin
            ab[i] <= ab[i-1];
            ba[i] <= ba[i-1];
        end
    end
endmodule : die_link
