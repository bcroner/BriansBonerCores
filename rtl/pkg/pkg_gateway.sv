// Joins this package to the second one (bcroner/BriansChip, docs/PACKAGE2.md):
// two BriansOmnibus CPUs and two BWGFGPU graphics dies.
//
// Sits on the CPU die, between its link port and its three links, and
// translates between this package's packets (die_link_pkg.sv) and the other's
// (pkg_link_pkg.sv). The CPU die is awake whenever the machine is, so reaching
// package 2 wakes no other die.
//
// From this package: a die reaches package 2 through the CPU die, and the CPU
// die through its own entry (d_*[SELF]).
//   * DMA with that peer and a global address (bit 47 set) moves lines of a
//     package 2 die's memory.
//   * The upper half of that window, offset 0x0800_0000 and up, is global
//     address PAGE + (offset - 0x0800_0000). PAGE is one register per die, at
//     offset 0x0700_0000.
// From package 2: a request for any die here is performed in that die by its
// link port. Space 0 is memory, 1 the die's accelerator registers, 2 its
// doorbell, which it sees under its own number.
//
// One request each way at a time. A read, or a write to package 2, is answered
// when it has been performed. A write to this package is answered when it is on
// its link: later requests to the same die come after it. A die that is off, or
// a missing package 2, reads all ones.
module pkg_gateway
    import die_link_pkg::*;
#(
    parameter logic [1:0] SELF = 2'd0
)(
    input  logic               clk,
    input  logic               rst_n,
    input  logic               x_up,       // package 2 is there
    // the links
    input  logic [ND-1:0]      l_up,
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
    // carries its requests to package 2 and package 2's to it
    input  logic [ND-1:0]      d_treq_valid,
    output logic [ND-1:0]      d_treq_ready,
    input  link_req_t          d_treq,
    input  logic [ND-1:0]      d_tcpl_valid,
    output logic [ND-1:0]      d_tcpl_ready,
    input  link_cpl_t          d_tcpl,
    output logic [ND-1:0]      d_rreq_valid,
    input  logic [ND-1:0]      d_rreq_ready,
    output link_req_t [ND-1:0] d_rreq,
    output logic [ND-1:0]      d_rcpl_valid,
    input  logic [ND-1:0]      d_rcpl_ready,
    output link_cpl_t [ND-1:0] d_rcpl,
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
        ip.tag  = TAG_PKG2;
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
    wire       iskip   = (ispace == pkg_link_pkg::SPACE_BELL && !iq.we) || (!ihere && !l_up[id]);   // nothing to ask
    wire       ireads  = ip.op == LK_MEM_RD || ip.op == LK_REG_RD;
    wire       ilink   = is == I_SEND && !ihere && (d_treq_valid & ~(ND'(1) << SELF)) == '0;      // the die's own packets first
    wire       isent   = is == I_SEND && (ihere ? d_rreq_ready[SELF] : (ilink && l_treq_ready[id]));
    wire       icpl    = ihere ? d_tcpl_valid[SELF] : (l_rcpl_valid[id] && l_rcpl[id].tag == TAG_PKG2);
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
                    ir.line <= iskip ? '1 : '0;
                    is      <= iskip ? I_RSP : I_SEND;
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
    // requests for package 2: from the links, and from this die, whose own pass
    // through one register so that its port may look at ready before valid
    logic [ND-1:0]      cv;
    link_req_t [ND-1:0] cr;
    logic               sv, sr;
    link_req_t          sq;
    link_pipe #(.W($bits(link_req_t)), .LAT(1)) u_own (.clk(clk), .rst_n(rst_n),
        .in_valid(d_treq_valid[SELF]), .in_ready(sr), .in_data(d_treq),
        .out_valid(sv), .out_ready(otake && osel == SELF), .out_data(sq));
    always_comb begin
        cv = l_rreq_valid;
        cr = l_rreq;
        cv[SELF] = sv;
        cr[SELF] = sq;
    end
    always_comb begin
        oany = 1'b0;
        osel = '0;
        for (int p = int'(ND) - 1; p >= 0; p--) begin
            isx[p] = 2'(p) == SELF ? 1'b1
                   : (cr[p].op inside {LK_MEM_RD, LK_MEM_WR}) ? pkg_link_pkg::is_global(cr[p].addr)
                   : (cr[p].op inside {LK_REG_RD, LK_REG_WR}) && cr[p].addr >= PAGE_REG;
            if (cv[p] && isx[p]) begin
                oany = 1'b1;
                osel = 2'(p);
            end
        end
    end
    link_req_t   o;
    assign       o      = cr[osel];
    wire         oreg   = o.op inside {LK_REG_RD, LK_REG_WR};
    wire         omem   = o.op inside {LK_MEM_RD, LK_MEM_WR};
    wire         oread  = o.op inside {LK_MEM_RD, LK_REG_RD};
    wire         owin   = oreg && o.addr >= WINDOW;
    wire  [63:0] og     = omem ? o.addr : {16'd0, page[osel]} + (o.addr - WINDOW);
    wire         oleave = x_up && (omem || owin) && pkg_link_pkg::is_global(og) && og[46];      // package 2 only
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
    wire   oself   = op_q == SELF;
    wire   ocpl_go = os == O_CPL && !oself && (d_tcpl_valid & ~(ND'(1) << SELF)) == '0;           // the die's own answers first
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
                        oc.err  <= !(oreg && o.addr == PAGE_REG);
                        oc.data <= (oreg && o.addr == PAGE_REG) ? {464'd0, page[osel]} : '1;
                        if (oread) os <= O_CPL;
                    end
                end
                O_WAIT: if (x_rx_rsp_valid) begin
                    oc.data <= xr.line;
                    os      <= ord ? O_CPL : O_IDLE;
                end
                default: if (oself ? d_rcpl_ready[SELF] : (ocpl_go && l_tcpl_ready[op_q])) os <= O_IDLE;
            endcase

    // ================ sharing the links with the die ================
    always_comb begin
        l_treq_valid = d_treq_valid;
        l_treq_valid[SELF] = 1'b0;
        l_treq       = d_treq;
        if (ilink) begin
            l_treq_valid[id] = 1'b1;
            l_treq           = ip;
        end
        d_treq_ready = l_treq_ready;
        d_treq_ready[SELF] = sr;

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

        // answers to package 2's requests stay here, the die's own go on
        for (int p = 0; p < int'(ND); p++) begin
            d_rcpl_valid[p] = l_rcpl_valid[p] && l_rcpl[p].tag != TAG_PKG2;
            d_rcpl[p]       = l_rcpl[p];
            l_rcpl_ready[p] = l_rcpl[p].tag == TAG_PKG2 || d_rcpl_ready[p];
        end
        d_rcpl_valid[SELF] = os == O_CPL && oself;
        d_rcpl[SELF]       = oc;
        l_rcpl_ready[SELF] = 1'b0;
    end

    wire unused_ok = &{1'b0, iq.dst[2], iq.addr[2:0], icplp.tag, icplp.err, otag, xr.dst, og[63:47], l_treq_ready[SELF], l_tcpl_ready[SELF], l_rreq_valid[SELF],
                       l_rcpl_valid[SELF], l_up[SELF]};
endmodule : pkg_gateway
