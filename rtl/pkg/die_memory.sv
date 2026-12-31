// The memory of a die that is not the CPU or the AGI die: masters, one L3
// slice per pseudo-channel, and the pseudo-channel ports.
//
// Masters 0 .. NM-1 move whole lines, one at a time each: hold the request
// until gnt; read data comes with it. The link port has its own master with
// many reads in flight (die_port's memory interface). Everything meets in the
// L3, so all of them see the same memory. An address outside memory reads
// zeros and ignores writes; the masters check before they ask.
module die_memory
    import die_link_pkg::*;
#(
    parameter int unsigned NM        = 2,
    parameter int unsigned NCH       = 128,
    parameter int unsigned L3_SETS   = 4096,
    parameter int unsigned L3_WAYS   = 16,
    parameter logic [63:0] RAM_BASE  = 64'h8000_0000,
    parameter logic [63:0] RAM_BYTES = 64'h8_0000_0000,       // 32 GB
    localparam int unsigned CAW      = $clog2(RAM_BYTES / 64'd64 / 64'(NCH))
)(
    input  logic                    clk,
    input  logic                    rst_n,
    input  logic [NM-1:0]           m_req,
    input  logic [NM-1:0]           m_we,
    input  logic [NM-1:0][63:0]     m_addr,
    input  logic [NM-1:0][511:0]    m_wline,
    input  logic [NM-1:0][63:0]     m_lmask,
    output logic [NM-1:0]           m_gnt,
    output logic [NM-1:0][511:0]    m_rline,
    // link port
    input  logic                    x_req,
    input  logic                    x_we,
    input  logic [5:0]              x_id,
    input  logic [63:0]             x_addr,
    input  logic [511:0]            x_wline,
    input  logic [63:0]             x_lmask,
    output logic                    x_acc,
    output logic                    x_rsp_valid,
    output logic [5:0]              x_rsp_id,
    output logic [511:0]            x_rsp_line,
    // pseudo-channels
    output logic [NCH-1:0]          hbm_req_valid,
    input  logic [NCH-1:0]          hbm_req_ready,
    output logic [NCH-1:0]          hbm_req_we,
    output logic [NCH-1:0][CAW-1:0] hbm_req_addr,
    output logic [NCH-1:0][511:0]   hbm_req_wdata,
    output logic [NCH-1:0][63:0]    hbm_req_wmask,
    output logic [NCH-1:0][HTW-1:0] hbm_req_tag,
    input  logic [NCH-1:0]          hbm_rsp_valid,
    input  logic [NCH-1:0][HTW-1:0] hbm_rsp_tag,
    input  logic [NCH-1:0][511:0]   hbm_rsp_rdata
);
    localparam int unsigned M   = NM + 1;
    localparam int unsigned STW = $clog2(M) + 1 + 6;
    logic [NCH-1:0]          f_valid, f_ready, f_we, f_rsp_valid, f_rsp_ready;
    logic [NCH-1:0][CAW-1:0] f_addr;
    logic [NCH-1:0][511:0]   f_wdata, f_rsp_rdata;
    logic [NCH-1:0][63:0]    f_wmask;
    logic [NCH-1:0][STW-1:0] f_tag, f_rsp_tag;
    logic [M-1:0]            gnt;
    logic [M-1:0][511:0]     rline;
    logic [M-1:0][63:0]      rdata;
    logic                    racc, inval_valid, io_req, io_we, io_line;
    logic [63:0]             inval_addr, io_addr, io_wdata;
    logic [7:0]              io_wmask;
    chip_fabric #(.M(M), .NCH(NCH), .CAW(CAW), .RAM_BASE(RAM_BASE), .RAM_BYTES(RAM_BYTES)) u_fabric (
        .clk(clk), .rst_n(rst_n),
        .m_req({x_req, m_req}), .m_we({x_we, m_we}), .m_line('1), .m_addr({x_addr, m_addr}),
        .m_wdata('0), .m_wmask('0), .m_wline({x_wline, m_wline}), .m_lmask({x_lmask, m_lmask}),
        .m_gnt(gnt), .m_rdata(rdata), .m_rline(rline),
        .x_split(!x_we), .x_id(x_id), .x_acc(racc), .x_rsp_valid(x_rsp_valid), .x_rsp_id(x_rsp_id),
        .x_rsp_line(x_rsp_line),
        .inval_valid(inval_valid), .inval_addr(inval_addr),
        .hbm_req_valid(f_valid), .hbm_req_ready(f_ready), .hbm_req_we(f_we), .hbm_req_addr(f_addr),
        .hbm_req_wdata(f_wdata), .hbm_req_wmask(f_wmask), .hbm_req_tag(f_tag),
        .hbm_rsp_valid(f_rsp_valid), .hbm_rsp_ready(f_rsp_ready), .hbm_rsp_tag(f_rsp_tag),
        .hbm_rsp_rdata(f_rsp_rdata),
        .io_req(io_req), .io_we(io_we), .io_line(io_line), .io_addr(io_addr), .io_wdata(io_wdata),
        .io_wmask(io_wmask), .io_busy(1'b0), .io_ack(io_req), .io_rdata('0), .io_rline('0)
    );
    assign m_gnt   = gnt[NM-1:0];
    assign m_rline = rline[NM-1:0];
    assign x_acc   = racc || gnt[NM];

    for (genvar c = 0; c < int'(NCH); c++) begin : gen_l3
        l3_slice #(.SETS(L3_SETS), .WAYS(L3_WAYS), .CAW(CAW), .TW(STW), .NMSHR(1 << HTW)) u_l3 (
            .clk(clk), .rst_n(rst_n),
            .in_valid(f_valid[c]), .in_ready(f_ready[c]), .in_we(f_we[c]), .in_addr(f_addr[c]),
            .in_wdata(f_wdata[c]), .in_wmask(f_wmask[c]), .in_tag(f_tag[c]), .in_amo(6'd0),
            .out_rsp_valid(f_rsp_valid[c]), .out_rsp_ready(f_rsp_ready[c]), .out_rsp_tag(f_rsp_tag[c]),
            .out_rsp_rdata(f_rsp_rdata[c]),
            .hbm_valid(hbm_req_valid[c]), .hbm_ready(hbm_req_ready[c]), .hbm_we(hbm_req_we[c]),
            .hbm_addr(hbm_req_addr[c]), .hbm_wdata(hbm_req_wdata[c]), .hbm_wmask(hbm_req_wmask[c]),
            .hbm_tag(hbm_req_tag[c]), .hbm_rsp_valid(hbm_rsp_valid[c]), .hbm_rsp_tag(hbm_rsp_tag[c]), .hbm_rsp_rdata(hbm_rsp_rdata[c])
        );
    end
    wire unused_ok = &{1'b0, rdata, rline[NM], inval_valid, inval_addr, io_we, io_line, io_addr, io_wdata, io_wmask};
endmodule : die_memory
