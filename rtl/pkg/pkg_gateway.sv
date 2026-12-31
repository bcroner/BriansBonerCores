// Joins this package to the second one (bcroner/BriansChip, docs/PACKAGE2.md):
// two BriansOmnibus CPUs and two BWGFGPU graphics dies.
//
// Sits between the BriansArch die and its three links, and translates between
// this package's packets (die_link_pkg.sv) and the other's (pkg_link_pkg.sv).
//
// From this package: a die reaches package 2 through its link to BriansArch.
//   * DMA with peer 3 and a global address (bit 47 set) moves lines of a
//     package 2 die's memory.
//   * The upper half of the BriansArch window, offset 0x0800_0000 and up, is
//     global address PAGE + (offset - 0x0800_0000). PAGE is one register per
//     die, at offset 0x0700_0000.
// From package 2: a request for any die here is performed in that die by its
// link port, as if BriansArch had sent it. Space 0 is memory, 1 the die's
// accelerator registers, 2 its doorbell.
//
// One request each way at a time. A read, or a write to package 2, is answered
// when it has been performed. A write to this package is answered when it is on
// its link: later requests to the same die come after it.
module pkg_gateway
    import die_link_pkg::*;
#(
    parameter logic [1:0] SELF = 2'd3
)(
    input  logic               clk,
    input  logic               rst_n,
    // the links
    output logic [ND-1:0]      l_treq_valid,
    input  logic [ND-1:0]      l_treq_ready,
    output link_req_t          l_treq,
    output logic [ND-1:0]      l_tcpl_valid,
    input  logic [ND-1:0]      l_tcpl_ready,
    output link_cpl_t          l_tcpl,
    input  logic [ND-1:0]      l_rreq_valid,
    output logic [ND-1:0]      l_rreq_ready,
    input  link_req_t [ND-1:0] l_rreq,
    input  logic [ND-1:0]      l_rcpl_valid,
    output logic [ND-1:0]      l_rcpl_ready,
    input  link_cpl_t [ND-1:0] l_rcpl,
    // the die behind it, on the die's side of the same signals; its own index
    // carries package 2's requests to it
    input  logic [ND-1:0]      d_treq_valid,
    output logic [ND-1:0]      d_treq_ready,
    input  link_req_t          d_treq,
    input  logic [ND-1:0]      d_tcpl_valid,
    output logic [ND-1:0]      d_tcpl_ready,
    input  link_cpl_t          d_tcpl,
    output logic [ND-1:0]      d_rreq_valid,
    input  logic [ND-1:0]      d_rreq_ready,
    output link_req_t [ND-1:0] d_rreq,
    // package-to-package link
    output logic                             x_tx_req_valid,
    output logic [pkg_link_pkg::REQ_W-1:0]   x_tx_req,
    input  logic                             x_rx_req_valid,
    input  logic [pkg_link_pkg::REQ_W-1:0]   x_rx_req,
    output logic                             x_tx_rsp_valid,
    output logic [pkg_link_pkg::RSP_W-1:0]   x_tx_rsp,
    input  logic                             x_rx_rsp_valid,
    input  logic [pkg_link_pkg::RSP_W-1:0]   x_rx_rsp
);
    localparam logic [63:0] PAGE_REG = 64'h0700_0000, WINDOW = 64'h0800_0000;

    // ================ package 2 -> here ================
    typedef enum logic [1:0] { I_IDLE, I_SEND, I_WAIT, I_RSP } ist_e;
    ist_e               is;
    pkg_link_pkg::req_t iq;
    pkg_link_pkg::rsp_t ir;
    logic               iq_valid;
    pkg_fifo #(.W(pkg_link_pkg::REQ_W), .D(pkg_link_pkg::QDEPTH)) u_iq (.clk(clk), .rst_n(rst_n), .push(x_rx_req_valid),
        .in(x_rx_req), .valid(iq_valid), .out(iq), .pop(is == I_RSP));
    wire  [1:0] id     = iq.dst[1:0];
    wire  [1:0] ispace = iq.addr[43:42];
    link_req_t  ip;
    always_comb begin
        ip      = '0;
        ip.addr = {22'd0, iq.addr[41:3], 3'd0};
        case (ispace)
            pkg_link_pkg::SPACE_MEM: begin
                ip.op   = iq.we ? LK_MEM_WR : LK_MEM_RD;
                ip.addr = {22'd0, iq.addr[41:6], 6'd0};
                ip.data = iq.line ? iq.wdata : {8{iq.wdata[63:0]}};
                ip.mask = iq.line ? iq.wmask : {56'd0, iq.wmask[7:0]} << {iq.addr[5:3], 3'd0};
            end
            pkg_link_pkg::SPACE_BELL: begin
                ip.op   = LK_MSG;
                ip.data = {448'd0, iq.wdata[63:0]};
            end
            default: begin
                ip.op   = iq.we ? LK_REG_WR : LK_REG_RD;
                ip.data = {448'd0, iq.wdata[63:0]};
                ip.mask = {56'd0, (iq.wmask[7:0] == '0) ? 8'hFF : iq.wmask[7:0]};
            end
        endcase
    end
    wire       ihere   = id == SELF;
    wire       ireads  = ip.op == LK_MEM_RD || ip.op == LK_REG_RD;
    wire       ilink   = is == I_SEND && !ihere && d_treq_valid == '0;      // the die's own packets first
    wire       isent   = is == I_SEND && (ihere ? d_rreq_ready[SELF] : (ilink && l_treq_ready[id]));
    wire       icpl    = ihere ? d_tcpl_valid[SELF] : l_rcpl_valid[id];
    link_cpl_t icplp;
    assign     icplp   = ihere ? d_tcpl : l_rcpl[id];
    assign x_tx_rsp_valid = is == I_RSP;
    assign x_tx_rsp       = ir;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) begin
            is <= I_IDLE;
            ir <= '0;
        end else
            case (is)
                I_IDLE: if (iq_valid) begin
                    ir.dst  <= iq.src;
                    ir.line <= (ispace == pkg_link_pkg::SPACE_BELL && !iq.we) ? '1 : '0;
                    is      <= (ispace == pkg_link_pkg::SPACE_BELL && !iq.we) ? I_RSP : I_SEND;
                end
                I_SEND: if (isent) is <= ireads ? I_WAIT : I_RSP;
                I_WAIT: if (icpl) begin
                    ir.line <= (ispace == pkg_link_pkg::SPACE_MEM && !iq.line)
                               ? {448'd0, icplp.data[64 * 32'(iq.addr[5:3]) +: 64]} : icplp.data;
                    is      <= I_RSP;
                end
                default: is <= I_IDLE;
            endcase

    // ================ here -> package 2 ================
    typedef enum logic [1:0] { O_IDLE, O_WAIT, O_CPL } ost_e;
    ost_e               os;
    logic [ND-1:0]      isx;
    logic [ND-1:0][47:0] page;
    logic [1:0]         osel, op_q;
    logic               oany;
    logic [7:0]         otag;
    logic               ord;
    link_cpl_t          oc;
    always_comb begin
        oany = 1'b0;
        osel = '0;
        for (int p = int'(ND) - 1; p >= 0; p--) begin
            isx[p] = (l_rreq[p].op inside {LK_MEM_RD, LK_MEM_WR}) ? pkg_link_pkg::is_global(l_rreq[p].addr)
                   : (l_rreq[p].op inside {LK_REG_RD, LK_REG_WR}) && l_rreq[p].addr >= PAGE_REG;
            if (l_rreq_valid[p] && isx[p]) begin
                oany = 1'b1;
                osel = 2'(p);
            end
        end
    end
    link_req_t   o;
    assign       o      = l_rreq[osel];
    wire         omem   = o.op inside {LK_MEM_RD, LK_MEM_WR};
    wire         oread  = o.op inside {LK_MEM_RD, LK_REG_RD};
    wire         owin   = !omem && o.addr >= WINDOW;
    wire  [63:0] og     = omem ? o.addr : {16'd0, page[osel]} + (o.addr - WINDOW);
    wire         oleave = (omem || owin) && pkg_link_pkg::is_global(og) && og[46];      // package 2 only
    wire         otake  = os == O_IDLE && oany;
    pkg_link_pkg::req_t ox;
    always_comb begin
        ox.we    = !oread;
        ox.line  = omem;
        ox.addr  = og[43:0];
        ox.wdata = o.data;
        ox.wmask = o.mask;
        ox.src   = {1'b0, SELF};
        ox.dst   = og[46:44];
    end
    assign x_tx_req_valid = otake && oleave;
    assign x_tx_req       = ox;
    pkg_link_pkg::rsp_t xr;
    assign xr = x_rx_rsp;
    wire   ocpl_go = os == O_CPL && (d_tcpl_valid & ~(ND'(1) << SELF)) == '0;           // the die's own answers first
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) begin
            os   <= O_IDLE;
            page <= '0;
            op_q <= '0;
            otag <= '0;
            ord  <= 1'b0;
            oc   <= '0;
        end else
            case (os)
                O_IDLE: if (oany) begin
                    op_q    <= osel;
                    otag    <= o.tag;
                    ord     <= oread;
                    oc.tag  <= o.tag;
                    oc.err  <= 1'b0;
                    if (oleave) os <= O_WAIT;
                    else begin
                        if (o.op == LK_REG_WR && o.addr == PAGE_REG) page[osel] <= o.data[47:0];
                        oc.err  <= o.addr != PAGE_REG;
                        oc.data <= (o.addr == PAGE_REG) ? {464'd0, page[osel]} : '1;
                        if (oread) os <= O_CPL;
                    end
                end
                O_WAIT: if (x_rx_rsp_valid) begin
                    oc.data <= xr.line;
                    os      <= ord ? O_CPL : O_IDLE;
                end
                default: if (ocpl_go && l_tcpl_ready[op_q]) os <= O_IDLE;
            endcase

    // ================ sharing the links with the die ================
    always_comb begin
        l_treq_valid = d_treq_valid;
        l_treq       = d_treq;
        if (ilink) begin
            l_treq_valid[id] = 1'b1;
            l_treq           = ip;
        end
        d_treq_ready = l_treq_ready;

        l_tcpl_valid       = d_tcpl_valid;
        l_tcpl_valid[SELF] = 1'b0;
        l_tcpl             = d_tcpl;
        if (ocpl_go) begin
            l_tcpl_valid[op_q] = 1'b1;
            l_tcpl             = oc;
        end
        d_tcpl_ready       = l_tcpl_ready;
        d_tcpl_ready[SELF] = is == I_WAIT && ihere;

        for (int p = 0; p < int'(ND); p++) begin
            d_rreq_valid[p] = l_rreq_valid[p] && !isx[p];
            d_rreq[p]       = l_rreq[p];
            l_rreq_ready[p] = isx[p] ? (otake && osel == 2'(p)) : d_rreq_ready[p];
        end
        d_rreq_valid[SELF] = is == I_SEND && ihere;
        d_rreq[SELF]       = ip;
        l_rreq_ready[SELF] = 1'b0;

        // this die sends no reads of its own, so every answer is for package 2
        l_rcpl_ready = '1;
    end

    wire unused_ok = &{1'b0, iq.dst[2], iq.addr[2:0], icplp.tag, icplp.err, otag, xr.dst, og[63:47], l_rcpl};
endmodule : pkg_gateway
