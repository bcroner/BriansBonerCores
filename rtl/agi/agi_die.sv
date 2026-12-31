// BriansAGIOptimizer die: the AGI chip of a BriansBonerCores package.
//
//   CPU      NUM_CORES BriansRISCV cores (10-wide out-of-order RV64IMFDC, M/S/U, Sv39), each
//            with a 32 KB L1I and an 8 KB L1D (cpu_cluster.sv)
//   RZN      the RZNAI_AGI integer neural network: forward, reinforce, decay
//            (rzn_engine.sv), RZN_LANES lines in flight
//   Graph    Knowledge Bank breadth-first search (graph_engine.sv)
//   L3       one write-back slice per HBM pseudo-channel (l3_slice.sv):
//            NCH x L3_SETS x L3_WAYS x 64 bytes; at full size
//            128 x 16384 x 20 x 64 B = 2.5 GiB
//   Memory   NCH HBM pseudo-channel ports (32 GB: 4 x 8 GB HBM3 stacks)
//   Devices  boot ROM, CLINT, UART, test status (chip_periph.sv);
//            accelerator registers at 0x2000_0000 (agi_ctrl.sv)
//
// The fabric (chip_fabric.sv) connects the CPU port, the RZN lanes and the
// graph engine to the L3 slices and the devices. Every master's memory traffic
// passes through the L3, so all of them see the same memory; lines written by
// the engines are invalidated in the CPU's L1s.
//
//   Links    the package's other three dies (die_port.sv): doorbells, DMA, and
//            the engines' registers opened to the peers
//
// The PCIe x16 controllers and PHYs under the links and the PCIe x4 NVMe port
// are vendor IP (docs/PACKAGE.md); they are not in this RTL.
module agi_die
    import riscv_mclass_pkg::*;
    import die_link_pkg::*;
#(
    parameter int unsigned NUM_CORES = 4,
    parameter int unsigned NCH       = 128,
    parameter int unsigned L3_SETS   = 16384,
    parameter int unsigned L3_WAYS   = 20,
    parameter int unsigned RZN_LANES = 4,
    parameter int unsigned RZN_MAXN  = 1024,
    parameter int unsigned RZN_NB    = 32,
    parameter int unsigned G_VCAP    = 65536,
    parameter logic [63:0] RAM_BASE  = 64'h8000_0000,
    parameter logic [63:0] RAM_BYTES = 64'h8_0000_0000,       // 32 GB
    localparam int unsigned M        = 1 + RZN_LANES + 1 + 1,
    localparam int unsigned TW       = $clog2(M),
    localparam int unsigned CAW      = $clog2(RAM_BYTES / 64'd64 / 64'(NCH))
)(
    input  logic                    clk,
    input  logic                    rst_n,
    // HBM pseudo-channel ports
    output logic [NCH-1:0]          hbm_req_valid,
    input  logic [NCH-1:0]          hbm_req_ready,
    output logic [NCH-1:0]          hbm_req_we,
    output logic [NCH-1:0][CAW-1:0] hbm_req_addr,
    output logic [NCH-1:0][511:0]   hbm_req_wdata,
    output logic [NCH-1:0][63:0]    hbm_req_wmask,
    output logic [NCH-1:0][TW-1:0]  hbm_req_tag,
    input  logic [NCH-1:0]          hbm_rsp_valid,
    input  logic [NCH-1:0][TW-1:0]  hbm_rsp_tag,
    input  logic [NCH-1:0][511:0]   hbm_rsp_rdata,
    // write monitor (debug/trace): every write as it enters the L3
    output logic [NCH-1:0]          mon_wr,
    output logic [NCH-1:0][CAW-1:0] mon_addr,
    output logic [NCH-1:0][511:0]   mon_wdata,
    output logic [NCH-1:0][63:0]    mon_wmask,
    // UART transmit (to the pad-side serializer), test status
    output logic                    uart_tx_valid,
    output logic [7:0]              uart_tx_data,
    output logic                    exit_valid,
    output logic [63:0]             exit_code,
    input  logic                    uart_rx_valid,
    output logic                    uart_rx_ready,
    input  logic [7:0]              uart_rx_data,
    // package links (die_port.sv); link_up = 0 when the die stands alone
    input  logic [ND-1:0]           link_up,
    output logic [ND-1:0]           treq_valid,
    input  logic [ND-1:0]           treq_ready,
    output link_req_t               treq,
    output logic [ND-1:0]           tcpl_valid,
    input  logic [ND-1:0]           tcpl_ready,
    output link_cpl_t               tcpl,
    input  logic [ND-1:0]           rreq_valid,
    output logic [ND-1:0]           rreq_ready,
    input  link_req_t [ND-1:0]      rreq,
    input  logic [ND-1:0]           rcpl_valid,
    output logic [ND-1:0]           rcpl_ready,
    input  link_cpl_t [ND-1:0]      rcpl,
    // telemetry
    output logic [NUM_CORES-1:0]    core_stall,
    output logic [63:0]             minstret [NUM_CORES]
);
    logic rst_sync_n;
    reset_sync u_rst (.clk(clk), .rst_n_in(rst_n), .rst_n_out(rst_sync_n));

    // ---------------- fabric masters: 0 CPU, 1..RZN_LANES RZN, then graph, link port ----------------
    logic [M-1:0]        m_req, m_we, m_line, m_gnt;
    logic [M-1:0][63:0]  m_addr, m_wdata, m_lmask, m_rdata;
    logic [M-1:0][7:0]   m_wmask;
    logic [M-1:0][511:0] m_wline, m_rline;
    logic                inval_valid;
    logic [63:0]         inval_addr;

    logic [NUM_CORES-1:0] msip, mtip, meip, p_meip, p_seip;
    logic [63:0]          mtime;
    logic [DECODE_WIDTH-1:0] commit_valid [NUM_CORES];
    cpu_cluster #(.NUM_CORES(NUM_CORES), .RAM_BASE(RAM_BASE), .RAM_BYTES(RAM_BYTES)) u_cpu (
        .clk(clk), .rst_n(rst_sync_n),
        .req_o(m_req[0]), .we_o(m_we[0]), .line_o(m_line[0]), .addr_o(m_addr[0]),
        .wdata_o(m_wdata[0]), .wmask_o(m_wmask[0]),
        .gnt_i(m_gnt[0]), .rdata_i(m_rdata[0]), .rline_i(m_rline[0]),
        .inval_valid_i(inval_valid), .inval_addr_i(inval_addr),
        .irq_msip_i(msip), .irq_mtip_i(mtip), .irq_meip_i(meip | p_meip), .irq_seip_i(p_seip),
        .mtime_i(mtime),
        .core_stall_o(core_stall), .commit_valid_o(commit_valid), .minstret_o(minstret)
    );
    assign m_wline[0] = '0;
    assign m_lmask[0] = '0;

    logic         p_acc, p_rsp_valid;             // the link port's split reads
    logic [5:0]   p_id, p_rsp_id;
    logic [511:0] p_rsp_line;
    logic        p_treq, p_twe;                  // a peer's access to the engines' registers
    logic [63:0] p_toff, p_twdata;
    logic [7:0]  p_twmask;
    logic        gm_req, gm_we, gm_ack;
    logic [63:0] gm_addr, gm_wdata, gm_rdata;
    logic [7:0]  gm_wmask;
    agi_ctrl #(.NUM_HARTS(NUM_CORES), .LANES(RZN_LANES), .MAXN(RZN_MAXN), .NB(RZN_NB), .VCAP(G_VCAP)) u_ctrl (
        .clk(clk), .rst_n(rst_sync_n),
        .gm_req(gm_req || p_treq), .gm_we(gm_req ? gm_we : p_twe), .gm_addr(gm_req ? gm_addr : 64'h2000_0000 + p_toff),
        .gm_wdata(gm_req ? gm_wdata : p_twdata), .gm_wmask(gm_req ? gm_wmask : p_twmask),
        .gm_ack(gm_ack), .gm_rdata(gm_rdata),
        .l_req(m_req[M-2:1]), .l_we(m_we[M-2:1]), .l_line(m_line[M-2:1]), .l_addr(m_addr[M-2:1]),
        .l_wdata(m_wdata[M-2:1]), .l_wmask(m_wmask[M-2:1]), .l_wline(m_wline[M-2:1]), .l_lmask(m_lmask[M-2:1]),
        .l_gnt(m_gnt[M-2:1]), .l_rdata(m_rdata[M-2:1]), .l_rline(m_rline[M-2:1]),
        .irq_meip(meip)
    );

    // ---------------- fabric ----------------
    logic [NCH-1:0]          f_valid, f_ready, f_we, f_rsp_valid;
    logic [NCH-1:0][CAW-1:0] f_addr;
    logic [NCH-1:0][511:0]   f_wdata, f_rsp_rdata;
    logic [NCH-1:0][63:0]    f_wmask;
    localparam int unsigned STW = TW + 1 + 6;
    logic [NCH-1:0]          f_rsp_ready;
    logic [NCH-1:0][STW-1:0] f_tag, f_rsp_tag, f_htag;
    logic        io_req, io_we, io_line, io_busy, io_ack;
    logic [63:0] io_addr, io_wdata, io_rdata;
    logic [7:0]  io_wmask;
    logic [511:0] io_rline;
    chip_fabric #(.M(M), .NCH(NCH), .CAW(CAW), .RAM_BASE(RAM_BASE), .RAM_BYTES(RAM_BYTES)) u_fabric (
        .clk(clk), .rst_n(rst_sync_n),
        .m_req(m_req), .m_we(m_we), .m_line(m_line), .m_addr(m_addr), .m_wdata(m_wdata), .m_wmask(m_wmask),
        .m_wline(m_wline), .m_lmask(m_lmask), .m_gnt(m_gnt), .m_rdata(m_rdata), .m_rline(m_rline),
        .inval_valid(inval_valid), .inval_addr(inval_addr), .hbm_rsp_ready(f_rsp_ready),
        .x_split(!m_we[M-1]), .x_id(p_id), .x_acc(p_acc), .x_rsp_valid(p_rsp_valid), .x_rsp_id(p_rsp_id),
        .x_rsp_line(p_rsp_line),
        .hbm_req_valid(f_valid), .hbm_req_ready(f_ready), .hbm_req_we(f_we), .hbm_req_addr(f_addr),
        .hbm_req_wdata(f_wdata), .hbm_req_wmask(f_wmask), .hbm_req_tag(f_tag),
        .hbm_rsp_valid(f_rsp_valid), .hbm_rsp_tag(f_rsp_tag), .hbm_rsp_rdata(f_rsp_rdata),
        .io_req(io_req), .io_we(io_we), .io_line(io_line), .io_addr(io_addr), .io_wdata(io_wdata),
        .io_wmask(io_wmask), .io_busy(io_busy), .io_ack(io_ack), .io_rdata(io_rdata), .io_rline(io_rline)
    );

    // ---------------- L3: one slice per pseudo-channel ----------------
    genvar c;
    generate
        for (c = 0; c < NCH; c++) begin : gen_l3
            l3_slice #(.SETS(L3_SETS), .WAYS(L3_WAYS), .CAW(CAW), .TW(STW)) u_l3 (
                .clk(clk), .rst_n(rst_sync_n),
                .in_valid(f_valid[c]), .in_ready(f_ready[c]), .in_we(f_we[c]), .in_addr(f_addr[c]),
                .in_wdata(f_wdata[c]), .in_wmask(f_wmask[c]), .in_tag(f_tag[c]), .in_amo(6'd0),
                .out_rsp_valid(f_rsp_valid[c]), .out_rsp_ready(f_rsp_ready[c]), .out_rsp_tag(f_rsp_tag[c]), .out_rsp_rdata(f_rsp_rdata[c]),
                .hbm_valid(hbm_req_valid[c]), .hbm_ready(hbm_req_ready[c]), .hbm_we(hbm_req_we[c]),
                .hbm_addr(hbm_req_addr[c]), .hbm_wdata(hbm_req_wdata[c]), .hbm_wmask(hbm_req_wmask[c]),
                .hbm_tag(f_htag[c]), .hbm_rsp_valid(hbm_rsp_valid[c]), .hbm_rsp_tag(STW'(hbm_rsp_tag[c])),
                .hbm_rsp_rdata(hbm_rsp_rdata[c])
            );
            assign hbm_req_tag[c] = f_htag[c][TW-1:0];      // a slice has one request in flight
            assign mon_wr[c]    = f_valid[c] && f_ready[c] && f_we[c];
            assign mon_addr[c]  = f_addr[c];
            assign mon_wdata[c] = f_wdata[c];
            assign mon_wmask[c] = f_wmask[c];
        end
    endgenerate

    // ---------------- devices ----------------
    logic        lk_req, lk_ack, link_irq;
    logic [63:0] lk_rdata;
    chip_periph #(.NUM_HARTS(NUM_CORES), .RAM_BASE(RAM_BASE), .GPU_REGS(64'h2000_0000), .GPU_WIN(64'h0),
                  .GPU_WIN_BYTES(64'h0)) u_periph (
        .clk(clk), .rst_n(rst_sync_n),
        .io_req(io_req), .io_we(io_we), .io_line(io_line), .io_addr(io_addr), .io_wdata(io_wdata),
        .io_wmask(io_wmask), .io_busy(io_busy), .io_ack(io_ack), .io_rdata(io_rdata), .io_rline(io_rline),
        .gm_req(gm_req), .gm_we(gm_we), .gm_addr(gm_addr), .gm_wdata(gm_wdata), .gm_wmask(gm_wmask),
        .gm_ack(gm_ack), .gm_rdata(gm_rdata),
        .lk_req(lk_req), .lk_ack(lk_ack), .lk_rdata(lk_rdata),
        .irq_msip(msip), .irq_mtip(mtip), .irq_meip(p_meip), .irq_seip(p_seip),
        .ext_irq_i(32'(link_irq) << 2), .mtime_o(mtime),
        .uart_tx_valid(uart_tx_valid), .uart_tx_data(uart_tx_data),
        .uart_rx_valid(uart_rx_valid), .uart_rx_ready(uart_rx_ready), .uart_rx_data(uart_rx_data),
        .exit_valid(exit_valid), .exit_code(exit_code)
    );

    // ---------------- links to the other dies ----------------
    logic p_hrdy;
    die_port #(.SELF(DIE_AGI), .MEM_BASE(RAM_BASE), .MEM_BYTES(RAM_BYTES), .REG_BYTES(64'h1000)) u_link (
        .clk(clk), .rst_n(rst_sync_n),
        .link_up(link_up),
        .treq_valid(treq_valid), .treq_ready(treq_ready), .treq(treq),
        .tcpl_valid(tcpl_valid), .tcpl_ready(tcpl_ready), .tcpl(tcpl),
        .rreq_valid(rreq_valid), .rreq_ready(rreq_ready), .rreq(rreq),
        .rcpl_valid(rcpl_valid), .rcpl_ready(rcpl_ready), .rcpl(rcpl),
        .s_req(lk_req), .s_we(io_we), .s_addr(io_addr), .s_wdata(io_wdata), .s_wmask(io_wmask),
        .s_ack(lk_ack), .s_rdata(lk_rdata),
        .m_req(m_req[M-1]), .m_we(m_we[M-1]), .m_addr(m_addr[M-1]), .m_wline(m_wline[M-1]), .m_lmask(m_lmask[M-1]),
        .m_id(p_id), .m_acc(p_acc || m_gnt[M-1]), .m_rsp_valid(p_rsp_valid), .m_rsp_id(p_rsp_id),
        .m_rsp_line(p_rsp_line),
        .t_req(p_treq), .t_we(p_twe), .t_off(p_toff), .t_wdata(p_twdata), .t_wmask(p_twmask),
        .t_ack(p_treq && !gm_req && gm_ack), .t_rdata(gm_rdata),
        .hdb_valid(1'b0), .hdb_ready(p_hrdy), .hdb_data(64'd0), .irq(link_irq)
    );
    assign m_line[M-1]  = 1'b1;
    assign m_wdata[M-1] = '0;
    assign m_wmask[M-1] = '0;

    wire unused_ok = &{1'b0, commit_valid[0], p_hrdy, m_rdata[M-1], m_rline[M-1], f_htag};
endmodule : agi_die
