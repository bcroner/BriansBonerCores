// A BriansBonerCores package: four dies, one of each, every one linked to the
// other three.
//
//   0 CPU   BriansRISCV-256 (cpu_die.sv), the host: Linux boots here
//   1 AGI   BriansAGIOptimizer (agi_die.sv)
//   2 SC    Supercompute: getfactors worker lanes and the CDCL engine (sc_die.sv)
//   3 ARCH  BriansArch: a NAND compute tile and a gate group (arch_die.sv)
//
// Six full-duplex links (die_link.sv) join them. Every die has its own 32 GB of
// memory behind its own controllers (rtl/mem), and the CPU die a PCIe port for
// an NVMe drive (rtl/pcie). What leaves the package here goes to PHYs. One
// clock drives everything; on silicon each die has its own and the link
// controllers cross between them.
module bonercores_pkg
    import die_link_pkg::*;
    import mem_pkg::*;
#(
    parameter int unsigned CPU_CORES  = 256,
    parameter int unsigned CPU_NCH    = 128,
    parameter int unsigned CPU_SETS   = 16384,
    parameter int unsigned CPU_WAYS   = 16,
    parameter int unsigned CPU_INV_K  = 2,         // invalidations a CPU tile takes per cycle
    parameter int unsigned CPU_L2_SETS = 2048,
    parameter int unsigned CPU_L2_WAYS = 8,
    parameter int unsigned AGI_CORES  = 4,
    parameter int unsigned AGI_NCH    = 128,
    parameter int unsigned AGI_SETS   = 16384,
    parameter int unsigned AGI_WAYS   = 20,
    parameter int unsigned RZN_LANES  = 4,
    parameter int unsigned RZN_MAXN   = 1024,
    parameter int unsigned G_VCAP     = 65536,
    parameter int unsigned SC_LANES   = 16,          // of 16 workers
    parameter int unsigned SC_NCH     = 128,
    parameter int unsigned SC_SETS    = 4096,
    parameter int unsigned SC_WAYS    = 16,
    parameter int unsigned ARCH_ROWS  = 16,
    parameter int unsigned ARCH_COLS  = 16,
    parameter int unsigned ARCH_GROUP = 256,         // units of the gate group
    parameter int unsigned ARCH_NCH   = 128,
    parameter int unsigned ARCH_SETS  = 4096,
    parameter int unsigned ARCH_WAYS  = 16,
    parameter int unsigned LINK_LAT   = 8,
    parameter int unsigned MEM_QD     = 16,          // requests each memory controller can hold
    parameter logic [63:0] RAM_BYTES  = 64'h8_0000_0000,      // 32 GB on each die with memory
    localparam int unsigned CCAW = $clog2(RAM_BYTES / 64'd64 / 64'(CPU_NCH)),
    localparam int unsigned ACAW = $clog2(RAM_BYTES / 64'd64 / 64'(AGI_NCH)),
    localparam int unsigned SCAW = $clog2(RAM_BYTES / 64'd64 / 64'(SC_NCH)),
    localparam int unsigned NCAW = $clog2(RAM_BYTES / 64'd64 / 64'(ARCH_NCH))
)(
    input  logic                         clk,
    input  logic                         rst_n,
    // the memories' PHYs (mem_ctrl.sv): commands and write data out, read data in
    input  logic                         mem_phy_ready,
    output dram_cmd_t [CPU_NCH-1:0]        cpu_mem_cmd,
    input  logic [CPU_NCH-1:0]             cpu_mem_rd_valid,
    input  logic [CPU_NCH-1:0][255:0]      cpu_mem_rd_data,
    output dram_cmd_t [AGI_NCH-1:0]        agi_mem_cmd,
    input  logic [AGI_NCH-1:0]             agi_mem_rd_valid,
    input  logic [AGI_NCH-1:0][255:0]      agi_mem_rd_data,
    output dram_cmd_t [SC_NCH-1:0]         sc_mem_cmd,
    input  logic [SC_NCH-1:0]              sc_mem_rd_valid,
    input  logic [SC_NCH-1:0][255:0]       sc_mem_rd_data,
    output dram_cmd_t [ARCH_NCH-1:0]       arch_mem_cmd,
    input  logic [ARCH_NCH-1:0]            arch_mem_rd_valid,
    input  logic [ARCH_NCH-1:0][255:0]     arch_mem_rd_data,
    // the NVMe drive's PCIe x4 PHY (pcie_dl.sv)
    input  logic                         nvme_phy_up,
    input  logic                         nvme_phy_l0,
    output logic                         nvme_phy_recover,
    output logic [127:0]                 nvme_phy_tx,
    input  logic                         nvme_phy_rx_valid,
    input  logic [127:0]                 nvme_phy_rx,
    // consoles
    output logic                         cpu_tx_valid,
    output logic [7:0]                   cpu_tx_data,
    input  logic                         cpu_rx_valid,
    output logic                         cpu_rx_ready,
    input  logic [7:0]                   cpu_rx_data,
    output logic                         agi_tx_valid,
    output logic [7:0]                   agi_tx_data,
    // test status of the host die
    output logic                         exit_valid,
    output logic [63:0]                  exit_code,
    // telemetry
    output logic [63:0]                  cpu_minstret0,
    output logic [63:0]                  agi_minstret0
);
    // ---------------- memory controllers of the CPU die ----------------
    logic [CPU_NCH-1:0]            cpu_req_valid, cpu_req_ready, cpu_req_we, cpu_rsp_valid;
    logic [CPU_NCH-1:0][CCAW-1:0]  cpu_req_addr;
    logic [CPU_NCH-1:0][511:0]     cpu_req_wdata, cpu_rsp_rdata;
    logic [CPU_NCH-1:0][63:0]      cpu_req_wmask;
    logic [CPU_NCH-1:0][HTW-1:0]   cpu_req_tag, cpu_rsp_tag;
    mem_channels #(.NCH(CPU_NCH), .CAW(CCAW), .TW(HTW), .QD(MEM_QD)) u_cpu_mem (
        .clk(clk), .rst_n(rst_n), .phy_ready(mem_phy_ready),
        .req_valid(cpu_req_valid), .req_ready(cpu_req_ready), .req_we(cpu_req_we), .req_addr(cpu_req_addr),
        .req_wdata(cpu_req_wdata), .req_wmask(cpu_req_wmask), .req_tag(cpu_req_tag),
        .rsp_valid(cpu_rsp_valid), .rsp_tag(cpu_rsp_tag), .rsp_rdata(cpu_rsp_rdata),
        .cmd(cpu_mem_cmd), .rd_valid(cpu_mem_rd_valid), .rd_data(cpu_mem_rd_data)
    );

    // ---------------- memory controllers of the AGI die ----------------
    logic [AGI_NCH-1:0]            agi_req_valid, agi_req_ready, agi_req_we, agi_rsp_valid;
    logic [AGI_NCH-1:0][ACAW-1:0]  agi_req_addr;
    logic [AGI_NCH-1:0][511:0]     agi_req_wdata, agi_rsp_rdata;
    logic [AGI_NCH-1:0][63:0]      agi_req_wmask;
    logic [AGI_NCH-1:0][HTW-1:0]   agi_req_tag, agi_rsp_tag;
    mem_channels #(.NCH(AGI_NCH), .CAW(ACAW), .TW(HTW), .QD(MEM_QD)) u_agi_mem (
        .clk(clk), .rst_n(rst_n), .phy_ready(mem_phy_ready),
        .req_valid(agi_req_valid), .req_ready(agi_req_ready), .req_we(agi_req_we), .req_addr(agi_req_addr),
        .req_wdata(agi_req_wdata), .req_wmask(agi_req_wmask), .req_tag(agi_req_tag),
        .rsp_valid(agi_rsp_valid), .rsp_tag(agi_rsp_tag), .rsp_rdata(agi_rsp_rdata),
        .cmd(agi_mem_cmd), .rd_valid(agi_mem_rd_valid), .rd_data(agi_mem_rd_data)
    );

    // ---------------- memory controllers of the Supercompute die ----------------
    logic [SC_NCH-1:0]            sc_req_valid, sc_req_ready, sc_req_we, sc_rsp_valid;
    logic [SC_NCH-1:0][SCAW-1:0]  sc_req_addr;
    logic [SC_NCH-1:0][511:0]     sc_req_wdata, sc_rsp_rdata;
    logic [SC_NCH-1:0][63:0]      sc_req_wmask;
    logic [SC_NCH-1:0][HTW-1:0]   sc_req_tag, sc_rsp_tag;
    mem_channels #(.NCH(SC_NCH), .CAW(SCAW), .TW(HTW), .QD(MEM_QD)) u_sc_mem (
        .clk(clk), .rst_n(rst_n), .phy_ready(mem_phy_ready),
        .req_valid(sc_req_valid), .req_ready(sc_req_ready), .req_we(sc_req_we), .req_addr(sc_req_addr),
        .req_wdata(sc_req_wdata), .req_wmask(sc_req_wmask), .req_tag(sc_req_tag),
        .rsp_valid(sc_rsp_valid), .rsp_tag(sc_rsp_tag), .rsp_rdata(sc_rsp_rdata),
        .cmd(sc_mem_cmd), .rd_valid(sc_mem_rd_valid), .rd_data(sc_mem_rd_data)
    );

    // ---------------- memory controllers of the BriansArch die ----------------
    logic [ARCH_NCH-1:0]            arch_req_valid, arch_req_ready, arch_req_we, arch_rsp_valid;
    logic [ARCH_NCH-1:0][NCAW-1:0]  arch_req_addr;
    logic [ARCH_NCH-1:0][511:0]     arch_req_wdata, arch_rsp_rdata;
    logic [ARCH_NCH-1:0][63:0]      arch_req_wmask;
    logic [ARCH_NCH-1:0][HTW-1:0]   arch_req_tag, arch_rsp_tag;
    mem_channels #(.NCH(ARCH_NCH), .CAW(NCAW), .TW(HTW), .QD(MEM_QD)) u_arch_mem (
        .clk(clk), .rst_n(rst_n), .phy_ready(mem_phy_ready),
        .req_valid(arch_req_valid), .req_ready(arch_req_ready), .req_we(arch_req_we), .req_addr(arch_req_addr),
        .req_wdata(arch_req_wdata), .req_wmask(arch_req_wmask), .req_tag(arch_req_tag),
        .rsp_valid(arch_rsp_valid), .rsp_tag(arch_rsp_tag), .rsp_rdata(arch_rsp_rdata),
        .cmd(arch_mem_cmd), .rd_valid(arch_mem_rd_valid), .rd_data(arch_mem_rd_data)
    );

    // ---------------- links ----------------
    // [die][peer]
    logic      [ND-1:0][ND-1:0] up, tqv, tqr, tcv, tcr, rqv, rqr, rcv, rcr;
    link_req_t [ND-1:0]         tq;
    link_cpl_t [ND-1:0]         tc;
    link_req_t [ND-1:0][ND-1:0] rq;
    link_cpl_t [ND-1:0][ND-1:0] rc;
    logic [ND-1:0][ND-1:0][31:0] n_bad, n_rep;

    for (genvar a = 0; a < int'(ND); a++) begin : gen_a
        // no die is linked to itself
        assign up[a][a]  = 1'b0;
        for (genvar b = 0; b <= a; b++) begin : gen_low
            assign n_bad[a][b] = '0;
            assign n_rep[a][b] = '0;
        end
        assign tqr[a][a] = 1'b0;
        assign tcr[a][a] = 1'b0;
        assign rqv[a][a] = 1'b0;
        assign rcv[a][a] = 1'b0;
        assign rq[a][a]  = '0;
        assign rc[a][a]  = '0;
        for (genvar b = a + 1; b < int'(ND); b++) begin : gen_b
            die_link #(.LAT(LINK_LAT)) u_link (
                .clk(clk), .rst_n(rst_n), .cut(1'b0), .inj('0), .a_up(up[a][b]), .b_up(up[b][a]),
                .n_bad(n_bad[a][b]), .n_replay(n_rep[a][b]),
                .a_treq_valid(tqv[a][b]), .a_treq_ready(tqr[a][b]), .a_treq(tq[a]),
                .a_tcpl_valid(tcv[a][b]), .a_tcpl_ready(tcr[a][b]), .a_tcpl(tc[a]),
                .a_rreq_valid(rqv[a][b]), .a_rreq_ready(rqr[a][b]), .a_rreq(rq[a][b]),
                .a_rcpl_valid(rcv[a][b]), .a_rcpl_ready(rcr[a][b]), .a_rcpl(rc[a][b]),
                .b_treq_valid(tqv[b][a]), .b_treq_ready(tqr[b][a]), .b_treq(tq[b]),
                .b_tcpl_valid(tcv[b][a]), .b_tcpl_ready(tcr[b][a]), .b_tcpl(tc[b]),
                .b_rreq_valid(rqv[b][a]), .b_rreq_ready(rqr[b][a]), .b_rreq(rq[b][a]),
                .b_rcpl_valid(rcv[b][a]), .b_rcpl_ready(rcr[b][a]), .b_rcpl(rc[b][a])
            );
        end
    end

    logic [CPU_NCH-1:0]            c_mon_wr;
    logic [CPU_NCH-1:0][CCAW-1:0]  c_mon_addr;
    logic [CPU_NCH-1:0][511:0]     c_mon_wdata;
    logic [CPU_NCH-1:0][63:0]      c_mon_wmask;
    logic [CPU_CORES-1:0]          c_stall;
    logic [63:0]                   c_minstret [CPU_CORES];
    logic [CPU_CORES-1:0][1:0]          c_mon_st;
    logic [CPU_CORES-1:0][1:0][63:0]    c_mon_sta, c_mon_std;
    logic [CPU_CORES-1:0][1:0][7:0]     c_mon_stm;
    wire unused_mon_st = &{1'b0, c_mon_st, c_mon_sta, c_mon_std, c_mon_stm};
    cpu_die #(.NUM_CORES(CPU_CORES), .NCH(CPU_NCH), .L3_SETS(CPU_SETS), .L3_WAYS(CPU_WAYS), .INV_K(CPU_INV_K), .L2_SETS(CPU_L2_SETS),
              .L2_WAYS(CPU_L2_WAYS),
             .RAM_BYTES(RAM_BYTES)) u_cpu (
        .clk(clk), .rst_n(rst_n),
        .hbm_req_valid(cpu_req_valid), .hbm_req_ready(cpu_req_ready), .hbm_req_we(cpu_req_we),
        .hbm_req_addr(cpu_req_addr), .hbm_req_wdata(cpu_req_wdata), .hbm_req_wmask(cpu_req_wmask),
        .hbm_req_tag(cpu_req_tag), .hbm_rsp_valid(cpu_rsp_valid), .hbm_rsp_tag(cpu_rsp_tag), .hbm_rsp_rdata(cpu_rsp_rdata),
        .mon_wr(c_mon_wr), .mon_addr(c_mon_addr), .mon_wdata(c_mon_wdata), .mon_wmask(c_mon_wmask),
        .mon_st(c_mon_st), .mon_st_addr(c_mon_sta), .mon_st_data(c_mon_std), .mon_st_mask(c_mon_stm),
        .uart_tx_valid(cpu_tx_valid), .uart_tx_data(cpu_tx_data),
        .exit_valid(exit_valid), .exit_code(exit_code),
        .uart_rx_valid(cpu_rx_valid), .uart_rx_ready(cpu_rx_ready), .uart_rx_data(cpu_rx_data),
        .link_up(up[DIE_CPU]),
        .treq_valid(tqv[DIE_CPU]), .treq_ready(tqr[DIE_CPU]), .treq(tq[DIE_CPU]),
        .tcpl_valid(tcv[DIE_CPU]), .tcpl_ready(tcr[DIE_CPU]), .tcpl(tc[DIE_CPU]),
        .rreq_valid(rqv[DIE_CPU]), .rreq_ready(rqr[DIE_CPU]), .rreq(rq[DIE_CPU]),
        .rcpl_valid(rcv[DIE_CPU]), .rcpl_ready(rcr[DIE_CPU]), .rcpl(rc[DIE_CPU]),
        .phy_up(nvme_phy_up), .phy_l0(nvme_phy_l0), .phy_recover(nvme_phy_recover), .phy_tx(nvme_phy_tx),
        .phy_rx_valid(nvme_phy_rx_valid), .phy_rx(nvme_phy_rx),
        .ext_irq_i(32'd0), .core_stall(c_stall), .minstret(c_minstret)
    );
    assign cpu_minstret0 = c_minstret[0];

    logic [AGI_NCH-1:0]            a_mon_wr;
    logic [AGI_NCH-1:0][ACAW-1:0]  a_mon_addr;
    logic [AGI_NCH-1:0][511:0]     a_mon_wdata;
    logic [AGI_NCH-1:0][63:0]      a_mon_wmask;
    logic [AGI_CORES-1:0]          a_stall;
    logic [63:0]                   a_minstret [AGI_CORES];
    logic                          a_rx_ready, a_exit_valid;
    logic [63:0]                   a_exit_code;
    agi_die #(.NUM_CORES(AGI_CORES), .NCH(AGI_NCH), .L3_SETS(AGI_SETS), .L3_WAYS(AGI_WAYS), .RZN_LANES(RZN_LANES),
              .RZN_MAXN(RZN_MAXN), .G_VCAP(G_VCAP), .RAM_BYTES(RAM_BYTES)) u_agi (
        .clk(clk), .rst_n(rst_n),
        .hbm_req_valid(agi_req_valid), .hbm_req_ready(agi_req_ready), .hbm_req_we(agi_req_we),
        .hbm_req_addr(agi_req_addr), .hbm_req_wdata(agi_req_wdata), .hbm_req_wmask(agi_req_wmask),
        .hbm_req_tag(agi_req_tag), .hbm_rsp_valid(agi_rsp_valid), .hbm_rsp_tag(agi_rsp_tag), .hbm_rsp_rdata(agi_rsp_rdata),
        .mon_wr(a_mon_wr), .mon_addr(a_mon_addr), .mon_wdata(a_mon_wdata), .mon_wmask(a_mon_wmask),
        .uart_tx_valid(agi_tx_valid), .uart_tx_data(agi_tx_data),
        .exit_valid(a_exit_valid), .exit_code(a_exit_code),
        .uart_rx_valid(1'b0), .uart_rx_ready(a_rx_ready), .uart_rx_data(8'd0),
        .link_up(up[DIE_AGI]),
        .treq_valid(tqv[DIE_AGI]), .treq_ready(tqr[DIE_AGI]), .treq(tq[DIE_AGI]),
        .tcpl_valid(tcv[DIE_AGI]), .tcpl_ready(tcr[DIE_AGI]), .tcpl(tc[DIE_AGI]),
        .rreq_valid(rqv[DIE_AGI]), .rreq_ready(rqr[DIE_AGI]), .rreq(rq[DIE_AGI]),
        .rcpl_valid(rcv[DIE_AGI]), .rcpl_ready(rcr[DIE_AGI]), .rcpl(rc[DIE_AGI]),
        .core_stall(a_stall), .minstret(a_minstret)
    );
    assign agi_minstret0 = a_minstret[0];

    sc_die #(.NL(SC_LANES), .NCH(SC_NCH), .L3_SETS(SC_SETS), .L3_WAYS(SC_WAYS), .RAM_BYTES(RAM_BYTES)) u_sc (
        .clk(clk), .rst_n(rst_n), .link_up(up[DIE_SC]),
        .treq_valid(tqv[DIE_SC]), .treq_ready(tqr[DIE_SC]), .treq(tq[DIE_SC]),
        .tcpl_valid(tcv[DIE_SC]), .tcpl_ready(tcr[DIE_SC]), .tcpl(tc[DIE_SC]),
        .rreq_valid(rqv[DIE_SC]), .rreq_ready(rqr[DIE_SC]), .rreq(rq[DIE_SC]),
        .rcpl_valid(rcv[DIE_SC]), .rcpl_ready(rcr[DIE_SC]), .rcpl(rc[DIE_SC]),
        .hbm_req_valid(sc_req_valid), .hbm_req_ready(sc_req_ready), .hbm_req_we(sc_req_we),
        .hbm_req_addr(sc_req_addr), .hbm_req_wdata(sc_req_wdata), .hbm_req_wmask(sc_req_wmask), .hbm_req_tag(sc_req_tag),
        .hbm_rsp_valid(sc_rsp_valid), .hbm_rsp_tag(sc_rsp_tag), .hbm_rsp_rdata(sc_rsp_rdata)
    );

    arch_die #(.ROWS(ARCH_ROWS), .COLS(ARCH_COLS), .GROUP_UNITS(ARCH_GROUP), .NCH(ARCH_NCH), .L3_SETS(ARCH_SETS),
               .L3_WAYS(ARCH_WAYS), .RAM_BYTES(RAM_BYTES)) u_arch (
        .clk(clk), .rst_n(rst_n), .link_up(up[DIE_ARCH]),
        .treq_valid(tqv[DIE_ARCH]), .treq_ready(tqr[DIE_ARCH]), .treq(tq[DIE_ARCH]),
        .tcpl_valid(tcv[DIE_ARCH]), .tcpl_ready(tcr[DIE_ARCH]), .tcpl(tc[DIE_ARCH]),
        .rreq_valid(rqv[DIE_ARCH]), .rreq_ready(rqr[DIE_ARCH]), .rreq(rq[DIE_ARCH]),
        .rcpl_valid(rcv[DIE_ARCH]), .rcpl_ready(rcr[DIE_ARCH]), .rcpl(rc[DIE_ARCH]),
        .hbm_req_valid(arch_req_valid), .hbm_req_ready(arch_req_ready), .hbm_req_we(arch_req_we),
        .hbm_req_addr(arch_req_addr), .hbm_req_wdata(arch_req_wdata), .hbm_req_wmask(arch_req_wmask), .hbm_req_tag(arch_req_tag),
        .hbm_rsp_valid(arch_rsp_valid), .hbm_rsp_tag(arch_rsp_tag), .hbm_rsp_rdata(arch_rsp_rdata)
    );

    wire unused_ok = &{1'b0, n_bad, n_rep, c_mon_wr, c_mon_addr, c_mon_wdata, c_mon_wmask, c_stall, a_mon_wr, a_mon_addr,
                       a_mon_wdata, a_mon_wmask, a_stall, a_rx_ready, a_exit_valid, a_exit_code};
endmodule : bonercores_pkg
