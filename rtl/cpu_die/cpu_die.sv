// BriansRISCV-256: the CPU die of a BriansBonerCores package.
//
//   Cores    NUM_CORES BriansRISCV tiles (10-wide out-of-order RV64GC core with M/S/U and Sv39,
//            32 KB L1I, 8 KB L1D, private 1 MiB L2 with 16 misses in flight:
//            l2_cache.sv), each with its own port to the crossbar
//   Coherence a directory at each L3 slice (coh_dir.sv) of the tiles that may
//            hold each line, and of its owner: a core writes a line it owns in
//            its own L2, and writes the line back when somebody else wants it
//            (cpu_xbar.sv, l2_cache.sv)
//   L3       one write-back slice per HBM pseudo-channel (l3_slice.sv):
//            NCH x L3_SETS x L3_WAYS x 64 bytes; at full size
//            128 x 16384 x 16 x 64 B = 2 GiB
//   Memory   NCH pseudo-channel ports (32 GB: 4 x 8 GB HBM stacks, or LPDDR5X
//            on the low-power tier through the same ports)
//   Atomics  LR/SC reservations and AMOs at the crossbar and L3 slices
//   Devices  boot ROM, CLINT for every hart, PLIC (an M and an S context per
//            hart; source 2 is the link port, 3 the NVMe port, 4.. from
//            ext_irq_i), UART, test status
//
//   Links    the package's other three dies (die_port.sv): doorbells, windows
//            onto their registers, and a DMA engine with its own crossbar port
//
//   Storage  a PCIe x4 root port for the NVMe drive (pcie_rc.sv), which shares
//            the link port's crossbar port. Its PHY is bought
//
// The die-to-die links' controllers (link_ctrl.sv) and the memory controllers
// (mem_ctrl.sv) are at the package level, bonercores_pkg.sv.
module cpu_die
    import riscv_mclass_pkg::*;
    import die_link_pkg::*;
#(
    parameter int unsigned NUM_CORES = 256,       // 1 or a power of 2, at most 256 (8-bit hart IDs)
    parameter int unsigned NCH       = 128,
    parameter int unsigned L3_SETS   = 16384,
    parameter int unsigned L3_WAYS   = 16,
    parameter int unsigned INV_K     = 2,         // invalidations a tile takes per cycle
    parameter int unsigned DIR_WAYS  = 8,         // directory of each slice (power of 2)
    parameter int unsigned DIR_SETS  = 0,         // 0: as many entries as the L2s have lines (at full size 4096 x 8)
    parameter int unsigned L2_SETS   = 2048,      // private L2 of each core; x L2_WAYS x 64 B = 1 MiB; 0: none
    parameter int unsigned L2_WAYS   = 8,
    parameter int unsigned L2_NMSHR  = 16,        // misses each core can have in flight
    parameter logic [63:0] RAM_BASE  = 64'h8000_0000,
    parameter logic [63:0] RAM_BYTES = 64'h8_0000_0000,       // 32 GB
    localparam int unsigned M        = NUM_CORES + 1,          // crossbar masters: the tiles, then the link port
    localparam int unsigned TW       = $clog2(M),
    localparam int unsigned CAW      = $clog2(RAM_BYTES / 64'd64 / 64'(NCH)),
    localparam int unsigned HELD     = (L2_SETS * L2_WAYS > 1024) ? L2_SETS * L2_WAYS : 1024,   // lines a core holds
    localparam int unsigned DSETS_A  = 1 << $clog2((NUM_CORES * HELD + NCH * DIR_WAYS - 1) / (NCH * DIR_WAYS)),
    localparam int unsigned DSETS    = (DIR_SETS != 0) ? DIR_SETS : (DSETS_A < 2) ? 2 : DSETS_A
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
    output logic [NCH-1:0][HTW-1:0] hbm_req_tag,
    input  logic [NCH-1:0]          hbm_rsp_valid,
    input  logic [NCH-1:0][HTW-1:0] hbm_rsp_tag,
    input  logic [NCH-1:0][511:0]   hbm_rsp_rdata,
    // write monitor (debug/trace): every write as it enters the L3
    output logic [NCH-1:0]          mon_wr,
    output logic [NCH-1:0][CAW-1:0] mon_addr,
    output logic [NCH-1:0][511:0]   mon_wdata,
    output logic [NCH-1:0][63:0]    mon_wmask,
    // and every store a core performs in a line it owns: it reaches the L3 only
    // when the line is written back
    // (two per core and cycle)
    output logic [NUM_CORES-1:0][1:0]       mon_st,
    output logic [NUM_CORES-1:0][1:0][63:0] mon_st_addr,
    output logic [NUM_CORES-1:0][1:0][63:0] mon_st_data,
    output logic [NUM_CORES-1:0][1:0][7:0]  mon_st_mask,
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
    // PCIe x4 PHY of the NVMe port (pcie_dl.sv); phy_up = 0 without a drive
    input  logic                    phy_up,
    input  logic                    phy_l0,
    output logic                    phy_recover,
    output logic [127:0]            phy_tx,
    input  logic                    phy_rx_valid,
    input  logic [127:0]            phy_rx,
    // more interrupts (PLIC sources 4..31; 2 is the link port, 3 the NVMe port)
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
    logic [NUM_CORES-1:0][INV_K-1:0]       inv_valid;
    logic [NUM_CORES-1:0][INV_K-1:0][63:0] inv_addr;
    logic [NUM_CORES-1:0]         meip, seip;
    logic [63:0]                  mtime;
    logic [M-1:0][511:0]          t_rline;
    logic [NUM_CORES-1:0]         msip, mtip;
    logic [DECODE_WIDTH-1:0]      commit_valid [NUM_CORES];

    logic [M-1:0]                 t_split, t_acc, t_rsp_valid, t_own, t_upg, t_keep, t_took, t_rgnt;
    logic [NUM_CORES-1:0][511:0]  t_wline;
    logic [NUM_CORES-1:0][INV_K-1:0] rc_valid;
    logic [M-1:0][BUS_IDB-1:0]    t_id, t_rsp_id;
    logic [M-1:0][511:0]          t_rsp_line;

    genvar c;
    generate
        for (c = 0; c < NUM_CORES; c++) begin : gen_tile
            riscv_soc_tile #(
                .RAM_BASE    (RAM_BASE),
                .RAM_BYTES   (RAM_BYTES),
                .INV_K       (INV_K),
                .DIR         (1'b1),
                .L2_SETS     (L2_SETS),
                .L2_WAYS     (L2_WAYS),
                .L2_NMSHR    (L2_NMSHR)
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
                .bus_split_o   (t_split[c]),
                .bus_id_o      (t_id[c]),
                .bus_acc_i     (t_acc[c]),
                .rsp_valid_i   (t_rsp_valid[c]),
                .rsp_id_i      (t_rsp_id[c]),
                .rsp_line_i    (t_rsp_line[c]),
                .bus_own_o     (t_own[c]),
                .bus_upg_o     (t_upg[c]),
                .bus_keep_o    (t_keep[c]),
                .bus_wline_o   (t_wline[c]),
                .bus_took_i    (t_took[c]),
                .bus_rgnt_i    (t_rgnt[c]),
                .rcl_valid_i   (rc_valid[c]),
                .snoop_valid_i (1'b0),
                .snoop_addr_i  (64'd0),
                .snoop_wdata_i (64'd0),
                .snoop_wmask_i (8'd0),
                .inval_valid_i (inv_valid[c]),
                .inval_addr_i  (inv_addr[c]),
                .irq_msip_i    (msip[c]),
                .irq_mtip_i    (mtip[c]),
                .irq_meip_i    (meip[c]),
                .irq_seip_i    (seip[c]),
                .mtime_i       (mtime),
                .core_stall_o  (core_stall[c]),
                .st_mon_valid_o(mon_st[c]),
                .st_mon_addr_o (mon_st_addr[c]),
                .st_mon_wdata_o(mon_st_data[c]),
                .st_mon_wmask_o(mon_st_mask[c]),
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
    localparam int unsigned STW = TW + 1 + BUS_IDB;
    logic [NCH-1:0]          s_rsp_ready;
    logic [NCH-1:0][STW-1:0] s_tag, s_rsp_tag;
    logic [NCH-1:0][5:0]     s_amo;
    logic         io_req, io_we, io_line, io_busy, io_ack;
    logic [63:0]  io_addr, io_wdata, io_rdata;
    logic [7:0]   io_wmask;
    logic [511:0] io_rline;
    cpu_xbar #(.M(M), .NS(NCH), .J(INV_K), .DIR_SETS(DSETS), .DIR_WAYS(DIR_WAYS), .CAW(CAW), .RAM_BASE(RAM_BASE), .RAM_BYTES(RAM_BYTES), .IDB(BUS_IDB)) u_xbar (
        .clk(clk), .rst_n(rst_sync_n),
        .m_req(t_req), .m_we(t_we), .m_line(t_line), .m_addr(t_addr), .m_wdata(t_wdata), .m_wmask(t_wmask),
        .m_atom(t_atom), .m_amo(t_amo), .t_inv_valid(inv_valid), .t_rc_valid(rc_valid), .t_inv_addr(inv_addr),
        .m_own(t_own), .m_upg(t_upg), .m_keep(t_keep), .m_wline(t_wline), .m_took(t_took), .m_rgnt(t_rgnt), .s_amo(s_amo),
        .m_gnt(t_gnt), .m_rdata(t_rdata), .m_rline(t_rline),
        .m_split(t_split), .m_id(t_id), .m_acc(t_acc), .m_rsp_valid(t_rsp_valid), .m_rsp_id(t_rsp_id),
        .m_rsp_line(t_rsp_line), .x_wline(p_wline), .x_lmask(p_lmask), .s_rsp_ready(s_rsp_ready),
        .s_valid(s_valid), .s_ready(s_ready), .s_we(s_we), .s_addr(s_addr), .s_wdata(s_wdata),
        .s_wmask(s_wmask), .s_tag(s_tag), .s_rsp_valid(s_rsp_valid), .s_rsp_tag(s_rsp_tag),
        .s_rsp_rdata(s_rsp_rdata),
        .io_req(io_req), .io_we(io_we), .io_line(io_line), .io_addr(io_addr), .io_wdata(io_wdata),
        .io_wmask(io_wmask), .io_busy(io_busy), .io_ack(io_ack), .io_rdata(io_rdata), .io_rline(io_rline)
    );

    // ---------------- L3: one slice per pseudo-channel ----------------
    generate
        for (c = 0; c < NCH; c++) begin : gen_l3
            l3_slice #(.SETS(L3_SETS), .WAYS(L3_WAYS), .CAW(CAW), .TW(STW), .NMSHR(1 << HTW)) u_l3 (
                .clk(clk), .rst_n(rst_sync_n),
                .in_valid(s_valid[c]), .in_ready(s_ready[c]), .in_we(s_we[c]), .in_addr(s_addr[c]),
                .in_wdata(s_wdata[c]), .in_wmask(s_wmask[c]), .in_tag(s_tag[c]), .in_amo(s_amo[c]),
                .out_rsp_valid(s_rsp_valid[c]), .out_rsp_ready(s_rsp_ready[c]), .out_rsp_tag(s_rsp_tag[c]), .out_rsp_rdata(s_rsp_rdata[c]),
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
    logic        gm_ack, nvme_irq;
    logic [63:0] gm_rdata;
    chip_periph #(.NUM_HARTS(NUM_CORES), .RAM_BASE(RAM_BASE), .GPU_REGS(64'h2000_0000), .GPU_WIN(64'h2000_0000),
                  .GPU_WIN_BYTES(64'h1000_0000)) u_periph (
        .clk(clk), .rst_n(rst_sync_n),
        .io_req(io_req), .io_we(io_we), .io_line(io_line), .io_addr(io_addr), .io_wdata(io_wdata),
        .io_wmask(io_wmask), .io_busy(io_busy), .io_ack(io_ack), .io_rdata(io_rdata), .io_rline(io_rline),
        .gm_req(gm_req), .gm_we(gm_we), .gm_addr(gm_addr), .gm_wdata(gm_wdata), .gm_wmask(gm_wmask),
        .gm_ack(gm_ack), .gm_rdata(gm_rdata),
        .lk_req(lk_req), .lk_ack(lk_ack), .lk_rdata(lk_rdata),
        .irq_msip(msip), .irq_mtip(mtip), .irq_meip(meip), .irq_seip(seip),
        .ext_irq_i((ext_irq_i & ~32'd15) | (32'(link_irq) << 2) | (32'(nvme_irq) << 3)), .mtime_o(mtime),
        .uart_tx_valid(uart_tx_valid), .uart_tx_data(uart_tx_data),
        .uart_rx_valid(uart_rx_valid), .uart_rx_ready(uart_rx_ready), .uart_rx_data(uart_rx_data),
        .exit_valid(exit_valid), .exit_code(exit_code)
    );

    // ---------------- links to the other dies ----------------
    logic         p_req, p_we, p_treq, p_twe, p_hrdy;
    logic [63:0]  p_addr, p_lmask, p_toff, p_twdata;
    logic [511:0] p_wline;
    logic [1:0]        a_req, a_we, a_acc, a_rsp_valid;     // 0: the link port, 1: the NVMe port
    logic [1:0][5:0]   a_id;
    logic [1:0][63:0]  a_addr, a_lmask;
    logic [1:0][511:0] a_wline;
    logic [3:0]        nvme_intx;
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
        .m_req(a_req[0]), .m_we(a_we[0]), .m_addr(a_addr[0]), .m_wline(a_wline[0]), .m_lmask(a_lmask[0]),
        .m_id(a_id[0]), .m_acc(a_acc[0]), .m_rsp_valid(a_rsp_valid[0]),
        .m_rsp_id(t_rsp_id[NUM_CORES][5:0]), .m_rsp_line(t_rsp_line[NUM_CORES]),
        .t_req(p_treq), .t_we(p_twe), .t_off(p_toff), .t_wdata(p_twdata), .t_wmask(p_twmask),
        .t_ack(p_treq), .t_rdata(64'd0),          // no accelerator registers on this die
        .hdb_valid(1'b0), .hdb_ready(p_hrdy), .hdb_data(64'd0), .irq(link_irq)
    );
    // ---------------- the NVMe drive's root port ----------------
    pcie_rc #(.RAM_BASE(RAM_BASE), .RAM_BYTES(RAM_BYTES)) u_nvme (
        .clk(clk), .rst_n(rst_sync_n),
        .s_req(gm_req), .s_we(gm_we), .s_off(gm_addr[27:0]), .s_wdata(gm_wdata), .s_wmask(gm_wmask),
        .s_ack(gm_ack), .s_rdata(gm_rdata), .irq(nvme_irq), .intx(nvme_intx),
        .m_req(a_req[1]), .m_we(a_we[1]), .m_id(a_id[1]), .m_addr(a_addr[1]), .m_wline(a_wline[1]),
        .m_lmask(a_lmask[1]), .m_acc(a_acc[1]), .m_rsp_valid(a_rsp_valid[1]),
        .m_rsp_id(t_rsp_id[NUM_CORES][5:0]), .m_rsp_line(t_rsp_line[NUM_CORES]),
        .phy_up(phy_up), .phy_l0(phy_l0), .phy_recover(phy_recover), .phy_tx(phy_tx),
        .phy_rx_valid(phy_rx_valid), .phy_rx(phy_rx)
    );
    line_arb u_arb (
        .clk(clk), .rst_n(rst_sync_n),
        .a_req(a_req), .a_we(a_we), .a_id(a_id), .a_addr(a_addr), .a_wline(a_wline), .a_lmask(a_lmask),
        .a_acc(a_acc), .a_rsp_valid(a_rsp_valid),
        .m_req(p_req), .m_we(p_we), .m_id(t_id[NUM_CORES]), .m_addr(p_addr), .m_wline(p_wline), .m_lmask(p_lmask),
        .m_acc(t_acc[NUM_CORES] || t_gnt[NUM_CORES]), .m_rsp_valid(t_rsp_valid[NUM_CORES]),
        .m_rsp_who(t_rsp_id[NUM_CORES][6])
    );
    // the two of them are the crossbar's last master, the one that writes whole lines
    assign t_req[NUM_CORES]   = p_req;
    assign t_we[NUM_CORES]    = p_we;
    assign t_line[NUM_CORES]  = 1'b1;
    assign t_addr[NUM_CORES]  = p_addr;
    assign t_wdata[NUM_CORES] = '0;
    assign t_wmask[NUM_CORES] = '0;
    assign t_split[NUM_CORES] = !p_we;
    assign t_atom[NUM_CORES] = 1'b0;
    assign {t_own[NUM_CORES], t_upg[NUM_CORES], t_keep[NUM_CORES]} = '0;
    assign t_amo[NUM_CORES]  = '0;

    wire unused_ok = &{1'b0, commit_valid[0], p_twe, p_toff, p_twdata, p_twmask, p_hrdy, t_rdata[NUM_CORES], t_rline[NUM_CORES], t_took[NUM_CORES], t_rgnt[NUM_CORES],
                       gm_addr[63:28], nvme_intx};
endmodule : cpu_die
