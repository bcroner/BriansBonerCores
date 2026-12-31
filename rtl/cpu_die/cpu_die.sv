// BriansRISCV-256: the CPU die of a BriansBonerCores package.
//
//   Cores    NUM_CORES BriansRISCV tiles (10-wide out-of-order RV64GC core with M/S/U and Sv39,
//            32 KB L1I, 8 KB L1D), each with its own port to the crossbar
//   Coherence write-through L1Ds kept coherent by store broadcast: up to
//            SNOOP_K stores per cycle are accepted die-wide and every tile sees
//            each of them in the cycle it is accepted (cpu_xbar.sv)
//   L3       one write-back slice per HBM pseudo-channel (l3_slice.sv):
//            NCH x L3_SETS x L3_WAYS x 64 bytes; at full size
//            128 x 16384 x 16 x 64 B = 2 GiB
//   Memory   NCH pseudo-channel ports (64 GB: 4 x 16 GB HBM stacks, or LPDDR5X
//            on the low-power tier through the same ports)
//   Atomics  LR/SC reservations and AMOs at the crossbar and L3 slices
//   Devices  boot ROM, CLINT for every hart, PLIC (an M and an S context per
//            hart; source 2 is the link port, 3.. from ext_irq_i), UART, test status
//
//   Links    the package's other three dies (die_port.sv): doorbells, windows
//            onto their registers, and a DMA engine with its own crossbar port
//
// The PCIe x16 controllers and PHYs under the links and the PCIe x4 NVMe port
// are vendor IP (docs/PACKAGE.md); they are not in this RTL.
module cpu_die
    import riscv_mclass_pkg::*;
    import die_link_pkg::*;
#(
    parameter int unsigned NUM_CORES = 256,       // 1 or a power of 2, at most 256 (8-bit hart IDs)
    parameter int unsigned NCH       = 128,
    parameter int unsigned L3_SETS   = 16384,
    parameter int unsigned L3_WAYS   = 16,
    parameter int unsigned SNOOP_K   = 8,
    parameter logic [63:0] RAM_BASE  = 64'h8000_0000,
    parameter logic [63:0] RAM_BYTES = 64'h10_0000_0000,      // 64 GB
    localparam int unsigned M        = NUM_CORES + 1,          // crossbar masters: the tiles, then the link port
    localparam int unsigned TW       = $clog2(M),
    localparam int unsigned CAW      = $clog2(RAM_BYTES / 64'd64 / 64'(NCH))
)(
    input  logic                    clk,
    input  logic                    rst_n,
    // memory pseudo-channel ports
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
    // UART transmit, test status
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
    // more interrupts (PLIC sources 3..31; source 2 is the link port)
    input  logic [31:0]             ext_irq_i,
    // telemetry
    output logic [NUM_CORES-1:0]    core_stall,
    output logic [63:0]             minstret [NUM_CORES]
);
    logic rst_sync_n;
    reset_sync u_rst (.clk(clk), .rst_n_in(rst_n), .rst_n_out(rst_sync_n));

    // ---------------- tiles ----------------
    logic [M-1:0]                 t_req, t_we, t_line, t_gnt;
    logic [M-1:0][63:0]           t_addr, t_wdata, t_rdata;
    logic [M-1:0][7:0]            t_wmask;
    logic [M-1:0]                 t_atom;
    logic [M-1:0][4:0]            t_amo;
    logic                         inv_valid;
    logic [63:0]                  inv_addr;
    logic [NUM_CORES-1:0]         meip, seip;
    logic [63:0]                  mtime;
    logic [M-1:0][511:0]          t_rline;
    logic [SNOOP_K-1:0]           snp_valid;
    logic [SNOOP_K-1:0][63:0]     snp_addr, snp_wdata;
    logic [SNOOP_K-1:0][7:0]      snp_wmask;
    logic [NUM_CORES-1:0]         msip, mtip;
    logic [DECODE_WIDTH-1:0]      commit_valid [NUM_CORES];

    genvar c;
    generate
        for (c = 0; c < NUM_CORES; c++) begin : gen_tile
            riscv_soc_tile #(
                .RAM_BASE    (RAM_BASE),
                .RAM_BYTES   (RAM_BYTES),
                .SNOOP_K     (SNOOP_K)
            ) u_tile (
                .clk           (clk),
                .rst_n         (rst_sync_n),
                .hart_id_i      (8'(c)),
                .bus_req_o     (t_req[c]),
                .bus_we_o      (t_we[c]),
                .bus_line_o    (t_line[c]),
                .bus_addr_o    (t_addr[c]),
                .bus_wdata_o   (t_wdata[c]),
                .bus_wmask_o   (t_wmask[c]),
                .bus_atom_o    (t_atom[c]),
                .bus_amo_o     (t_amo[c]),
                .bus_gnt_i     (t_gnt[c]),
                .bus_rdata_i   (t_rdata[c]),
                .bus_rline_i   (t_rline[c]),
                .snoop_valid_i (snp_valid),
                .snoop_addr_i  (snp_addr),
                .snoop_wdata_i (snp_wdata),
                .snoop_wmask_i (snp_wmask),
                .inval_valid_i (inv_valid),
                .inval_addr_i  (inv_addr),
                .irq_msip_i    (msip[c]),
                .irq_mtip_i    (mtip[c]),
                .irq_meip_i    (meip[c]),
                .irq_seip_i    (seip[c]),
                .mtime_i       (mtime),
                .core_stall_o  (core_stall[c]),
                .commit_valid_o(commit_valid[c]),
                .minstret_o    (minstret[c])
            );
        end
    endgenerate

    // ---------------- crossbar ----------------
    logic [NCH-1:0]          s_valid, s_ready, s_we, s_rsp_valid;
    logic [NCH-1:0][CAW-1:0] s_addr;
    logic [NCH-1:0][511:0]   s_wdata, s_rsp_rdata;
    logic [NCH-1:0][63:0]    s_wmask;
    logic [NCH-1:0][TW-1:0]  s_tag, s_rsp_tag;
    logic [NCH-1:0][5:0]     s_amo;
    logic         io_req, io_we, io_line, io_busy, io_ack;
    logic [63:0]  io_addr, io_wdata, io_rdata;
    logic [7:0]   io_wmask;
    logic [511:0] io_rline;
    cpu_xbar #(.M(M), .NS(NCH), .K(SNOOP_K), .CAW(CAW), .RAM_BASE(RAM_BASE), .RAM_BYTES(RAM_BYTES)) u_xbar (
        .clk(clk), .rst_n(rst_sync_n),
        .m_req(t_req), .m_we(t_we), .m_line(t_line), .m_addr(t_addr), .m_wdata(t_wdata), .m_wmask(t_wmask),
        .m_atom(t_atom), .m_amo(t_amo), .inv_valid(inv_valid), .inv_addr(inv_addr), .s_amo(s_amo),
        .m_gnt(t_gnt), .m_rdata(t_rdata), .m_rline(t_rline),
        .snp_valid(snp_valid), .snp_addr(snp_addr), .snp_wdata(snp_wdata), .snp_wmask(snp_wmask),
        .s_valid(s_valid), .s_ready(s_ready), .s_we(s_we), .s_addr(s_addr), .s_wdata(s_wdata),
        .s_wmask(s_wmask), .s_tag(s_tag), .s_rsp_valid(s_rsp_valid), .s_rsp_tag(s_rsp_tag),
        .s_rsp_rdata(s_rsp_rdata),
        .io_req(io_req), .io_we(io_we), .io_line(io_line), .io_addr(io_addr), .io_wdata(io_wdata),
        .io_wmask(io_wmask), .io_busy(io_busy), .io_ack(io_ack), .io_rdata(io_rdata), .io_rline(io_rline)
    );

    // ---------------- L3: one slice per pseudo-channel ----------------
    generate
        for (c = 0; c < NCH; c++) begin : gen_l3
            l3_slice #(.SETS(L3_SETS), .WAYS(L3_WAYS), .CAW(CAW), .TW(TW)) u_l3 (
                .clk(clk), .rst_n(rst_sync_n),
                .in_valid(s_valid[c]), .in_ready(s_ready[c]), .in_we(s_we[c]), .in_addr(s_addr[c]),
                .in_wdata(s_wdata[c]), .in_wmask(s_wmask[c]), .in_tag(s_tag[c]), .in_amo(s_amo[c]),
                .out_rsp_valid(s_rsp_valid[c]), .out_rsp_tag(s_rsp_tag[c]), .out_rsp_rdata(s_rsp_rdata[c]),
                .hbm_valid(hbm_req_valid[c]), .hbm_ready(hbm_req_ready[c]), .hbm_we(hbm_req_we[c]),
                .hbm_addr(hbm_req_addr[c]), .hbm_wdata(hbm_req_wdata[c]), .hbm_wmask(hbm_req_wmask[c]),
                .hbm_tag(hbm_req_tag[c]), .hbm_rsp_valid(hbm_rsp_valid[c]), .hbm_rsp_tag(hbm_rsp_tag[c]),
                .hbm_rsp_rdata(hbm_rsp_rdata[c])
            );
            assign mon_wr[c]    = s_valid[c] && s_ready[c] && s_we[c];
            assign mon_addr[c]  = s_addr[c];
            assign mon_wdata[c] = s_wdata[c];
            assign mon_wmask[c] = s_wmask[c];
        end
    endgenerate

    // ---------------- devices ----------------
    logic        lk_req, lk_ack, link_irq;
    logic [63:0] lk_rdata;
    logic        gm_req, gm_we;
    logic [63:0] gm_addr, gm_wdata;
    logic [7:0]  gm_wmask;
    chip_periph #(.NUM_HARTS(NUM_CORES), .RAM_BASE(RAM_BASE), .GPU_REGS(64'h2000_0000), .GPU_WIN(64'h0),
                  .GPU_WIN_BYTES(64'h0)) u_periph (
        .clk(clk), .rst_n(rst_sync_n),
        .io_req(io_req), .io_we(io_we), .io_line(io_line), .io_addr(io_addr), .io_wdata(io_wdata),
        .io_wmask(io_wmask), .io_busy(io_busy), .io_ack(io_ack), .io_rdata(io_rdata), .io_rline(io_rline),
        .gm_req(gm_req), .gm_we(gm_we), .gm_addr(gm_addr), .gm_wdata(gm_wdata), .gm_wmask(gm_wmask),
        .gm_ack(gm_req), .gm_rdata(64'd0),        // nothing at 0x2000_0000 on this die
        .lk_req(lk_req), .lk_ack(lk_ack), .lk_rdata(lk_rdata),
        .irq_msip(msip), .irq_mtip(mtip), .irq_meip(meip), .irq_seip(seip),
        .ext_irq_i((ext_irq_i & ~32'd7) | (32'(link_irq) << 2)), .mtime_o(mtime),
        .uart_tx_valid(uart_tx_valid), .uart_tx_data(uart_tx_data),
        .uart_rx_valid(uart_rx_valid), .uart_rx_ready(uart_rx_ready), .uart_rx_data(uart_rx_data),
        .exit_valid(exit_valid), .exit_code(exit_code)
    );

    // ---------------- links to the other dies ----------------
    logic         p_req, p_we, p_gnt, p_treq, p_twe, p_hrdy;
    logic [63:0]  p_addr, p_lmask, p_toff, p_twdata;
    logic [511:0] p_wline;
    logic [7:0]   p_twmask;
    die_port #(.SELF(DIE_CPU), .MEM_BASE(RAM_BASE), .MEM_BYTES(RAM_BYTES), .REG_BYTES(64'h0)) u_link (
        .clk(clk), .rst_n(rst_sync_n),
        .link_up(link_up),
        .treq_valid(treq_valid), .treq_ready(treq_ready), .treq(treq),
        .tcpl_valid(tcpl_valid), .tcpl_ready(tcpl_ready), .tcpl(tcpl),
        .rreq_valid(rreq_valid), .rreq_ready(rreq_ready), .rreq(rreq),
        .rcpl_valid(rcpl_valid), .rcpl_ready(rcpl_ready), .rcpl(rcpl),
        .s_req(lk_req), .s_we(io_we), .s_addr(io_addr), .s_wdata(io_wdata), .s_wmask(io_wmask),
        .s_ack(lk_ack), .s_rdata(lk_rdata),
        .m_req(p_req), .m_we(p_we), .m_addr(p_addr), .m_wline(p_wline), .m_lmask(p_lmask),
        .m_gnt(p_gnt), .m_rline(t_rline[NUM_CORES]),
        .t_req(p_treq), .t_we(p_twe), .t_off(p_toff), .t_wdata(p_twdata), .t_wmask(p_twmask),
        .t_ack(p_treq), .t_rdata(64'd0),          // no accelerator registers on this die
        .hdb_valid(1'b0), .hdb_ready(p_hrdy), .hdb_data(64'd0), .irq(link_irq)
    );
    line_to_words u_l2w (
        .clk(clk), .rst_n(rst_sync_n),
        .i_req(p_req), .i_we(p_we), .i_addr(p_addr), .i_wline(p_wline), .i_lmask(p_lmask), .i_gnt(p_gnt),
        .o_req(t_req[NUM_CORES]), .o_we(t_we[NUM_CORES]), .o_line(t_line[NUM_CORES]), .o_addr(t_addr[NUM_CORES]),
        .o_wdata(t_wdata[NUM_CORES]), .o_wmask(t_wmask[NUM_CORES]), .o_gnt(t_gnt[NUM_CORES])
    );
    assign t_atom[NUM_CORES] = 1'b0;
    assign t_amo[NUM_CORES]  = '0;

    wire unused_ok = &{1'b0, commit_valid[0], p_twe, p_toff, p_twdata, p_twmask, p_hrdy, t_rdata[NUM_CORES], gm_we, gm_addr, gm_wdata, gm_wmask};
endmodule : cpu_die
