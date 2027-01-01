// A die's memory controllers: one per pseudo-channel (mem_ctrl.sv).
module mem_channels
    import mem_pkg::*;
#(
    parameter int unsigned NCH = 128,
    parameter int unsigned CAW = 22,
    parameter int unsigned TW  = 1,
    parameter int unsigned QD  = 16
)(
    input  logic                     clk,
    input  logic                     rst_n,
    input  logic                     phy_ready,
    input  logic [NCH-1:0]           req_valid,
    output logic [NCH-1:0]           req_ready,
    input  logic [NCH-1:0]           req_we,
    input  logic [NCH-1:0][CAW-1:0]  req_addr,
    input  logic [NCH-1:0][511:0]    req_wdata,
    input  logic [NCH-1:0][63:0]     req_wmask,
    input  logic [NCH-1:0][TW-1:0]   req_tag,
    output logic [NCH-1:0]           rsp_valid,
    output logic [NCH-1:0][TW-1:0]   rsp_tag,
    output logic [NCH-1:0][511:0]    rsp_rdata,
    output dram_cmd_t [NCH-1:0]      cmd,
    input  logic [NCH-1:0]           rd_valid,
    input  logic [NCH-1:0][255:0]    rd_data
);
    logic rst_sync_n;
    reset_sync u_rst (.clk(clk), .rst_n_in(rst_n), .rst_n_out(rst_sync_n));
    for (genvar c = 0; c < int'(NCH); c++) begin : gen_ch
        mem_ctrl #(.CAW(CAW), .TW(TW), .QD(QD)) u_ctrl (
            .clk(clk), .rst_n(rst_sync_n), .phy_ready(phy_ready),
            .req_valid(req_valid[c]), .req_ready(req_ready[c]), .req_we(req_we[c]), .req_addr(req_addr[c]),
            .req_wdata(req_wdata[c]), .req_wmask(req_wmask[c]), .req_tag(req_tag[c]),
            .rsp_valid(rsp_valid[c]), .rsp_tag(rsp_tag[c]), .rsp_rdata(rsp_rdata[c]),
            .cmd(cmd[c]), .rd_valid(rd_valid[c]), .rd_data(rd_data[c])
        );
    end
endmodule : mem_channels
