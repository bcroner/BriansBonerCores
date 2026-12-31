// A BriansBonerCores package: four dies, one of each, every one linked to the
// other three.
//
//   0 CPU   BriansRISCV-256 (cpu_die.sv), the host: Linux boots here
//   1 AGI   BriansAGIOptimizer (agi_die.sv)
//   2 SC    Supercompute: the BonerCore 3SAT accelerator (sc_die.sv)
//   3 ARCH  BriansArch: a NAND compute tile (arch_die.sv)
//
// Six full-duplex links (die_link.sv) join them. The CPU and AGI dies bring
// their memory pseudo-channels out; the other two hold their working state on
// die. The x_* ports lead to the second package (pkg_gateway.sv); tie the
// inputs low without one. One clock drives everything here; on silicon each die has its own and
// the link controllers cross between them.
module bonercores_pkg
    import die_link_pkg::*;
#(
    parameter int unsigned CPU_CORES  = 256,
    parameter int unsigned CPU_NCH    = 128,
    parameter int unsigned CPU_SETS   = 16384,
    parameter int unsigned CPU_WAYS   = 16,
    parameter int unsigned CPU_SNOOP  = 8,
    parameter int unsigned AGI_CORES  = 4,
    parameter int unsigned AGI_NCH    = 128,
    parameter int unsigned AGI_SETS   = 16384,
    parameter int unsigned AGI_WAYS   = 20,
    parameter int unsigned RZN_LANES  = 4,
    parameter int unsigned RZN_MAXN   = 1024,
    parameter int unsigned G_VCAP     = 65536,
    parameter int unsigned ARCH_ROWS  = 16,
    parameter int unsigned ARCH_COLS  = 16,
    parameter int unsigned LINK_LAT   = 8,
    localparam int unsigned CTW  = $clog2(CPU_CORES + 1),
    localparam int unsigned ATW  = $clog2(RZN_LANES + 3),
    localparam int unsigned CCAW = $clog2(64'h8_0000_0000 / 64'd64 / 64'(CPU_NCH)),
    localparam int unsigned ACAW = $clog2(64'h8_0000_0000 / 64'd64 / 64'(AGI_NCH))
)(
    input  logic                         clk,
    input  logic                         rst_n,
    // CPU die memory
    output logic [CPU_NCH-1:0]           cpu_req_valid,
    input  logic [CPU_NCH-1:0]           cpu_req_ready,
    output logic [CPU_NCH-1:0]           cpu_req_we,
    output logic [CPU_NCH-1:0][CCAW-1:0] cpu_req_addr,
    output logic [CPU_NCH-1:0][511:0]    cpu_req_wdata,
    output logic [CPU_NCH-1:0][63:0]     cpu_req_wmask,
    output logic [CPU_NCH-1:0][CTW-1:0]  cpu_req_tag,
    input  logic [CPU_NCH-1:0]           cpu_rsp_valid,
    input  logic [CPU_NCH-1:0][CTW-1:0]  cpu_rsp_tag,
    input  logic [CPU_NCH-1:0][511:0]    cpu_rsp_rdata,
    // AGI die memory
    output logic [AGI_NCH-1:0]           agi_req_valid,
    input  logic [AGI_NCH-1:0]           agi_req_ready,
    output logic [AGI_NCH-1:0]           agi_req_we,
    output logic [AGI_NCH-1:0][ACAW-1:0] agi_req_addr,
    output logic [AGI_NCH-1:0][511:0]    agi_req_wdata,
    output logic [AGI_NCH-1:0][63:0]     agi_req_wmask,
    output logic [AGI_NCH-1:0][ATW-1:0]  agi_req_tag,
    input  logic [AGI_NCH-1:0]           agi_rsp_valid,
    input  logic [AGI_NCH-1:0][ATW-1:0]  agi_rsp_tag,
    input  logic [AGI_NCH-1:0][511:0]    agi_rsp_rdata,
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
    // package-to-package link, on the BriansArch die
    output logic                             x_tx_req_valid,
    output logic [pkg_link_pkg::REQ_W-1:0]   x_tx_req,
    input  logic                             x_rx_req_valid,
    input  logic [pkg_link_pkg::REQ_W-1:0]   x_rx_req,
    output logic                             x_tx_rsp_valid,
    output logic [pkg_link_pkg::RSP_W-1:0]   x_tx_rsp,
    input  logic                             x_rx_rsp_valid,
    input  logic [pkg_link_pkg::RSP_W-1:0]   x_rx_rsp,
    // telemetry
    output logic [63:0]                  cpu_minstret0,
    output logic [63:0]                  agi_minstret0
);
    // [die][peer]
    logic      [ND-1:0][ND-1:0] up, tqv, tqr, tcv, tcr, rqv, rqr, rcv, rcr;
    link_req_t [ND-1:0]         tq;
    link_cpl_t [ND-1:0]         tc;
    link_req_t [ND-1:0][ND-1:0] rq;
    link_cpl_t [ND-1:0][ND-1:0] rc;

    for (genvar a = 0; a < int'(ND); a++) begin : gen_a
        // no die is linked to itself
        assign up[a][a]  = 1'b0;
        assign tqr[a][a] = 1'b0;
        assign tcr[a][a] = 1'b0;
        assign rqv[a][a] = 1'b0;
        assign rcv[a][a] = 1'b0;
        assign rq[a][a]  = '0;
        assign rc[a][a]  = '0;
        for (genvar b = a + 1; b < int'(ND); b++) begin : gen_b
            assign up[a][b] = 1'b1;
            assign up[b][a] = 1'b1;
            die_link #(.LAT(LINK_LAT)) u_link (
                .clk(clk), .rst_n(rst_n),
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
    cpu_die #(.NUM_CORES(CPU_CORES), .NCH(CPU_NCH), .L3_SETS(CPU_SETS), .L3_WAYS(CPU_WAYS), .SNOOP_K(CPU_SNOOP)) u_cpu (
        .clk(clk), .rst_n(rst_n),
        .hbm_req_valid(cpu_req_valid), .hbm_req_ready(cpu_req_ready), .hbm_req_we(cpu_req_we),
        .hbm_req_addr(cpu_req_addr), .hbm_req_wdata(cpu_req_wdata), .hbm_req_wmask(cpu_req_wmask),
        .hbm_req_tag(cpu_req_tag), .hbm_rsp_valid(cpu_rsp_valid), .hbm_rsp_tag(cpu_rsp_tag), .hbm_rsp_rdata(cpu_rsp_rdata),
        .mon_wr(c_mon_wr), .mon_addr(c_mon_addr), .mon_wdata(c_mon_wdata), .mon_wmask(c_mon_wmask),
        .uart_tx_valid(cpu_tx_valid), .uart_tx_data(cpu_tx_data),
        .exit_valid(exit_valid), .exit_code(exit_code),
        .uart_rx_valid(cpu_rx_valid), .uart_rx_ready(cpu_rx_ready), .uart_rx_data(cpu_rx_data),
        .link_up(up[DIE_CPU]),
        .treq_valid(tqv[DIE_CPU]), .treq_ready(tqr[DIE_CPU]), .treq(tq[DIE_CPU]),
        .tcpl_valid(tcv[DIE_CPU]), .tcpl_ready(tcr[DIE_CPU]), .tcpl(tc[DIE_CPU]),
        .rreq_valid(rqv[DIE_CPU]), .rreq_ready(rqr[DIE_CPU]), .rreq(rq[DIE_CPU]),
        .rcpl_valid(rcv[DIE_CPU]), .rcpl_ready(rcr[DIE_CPU]), .rcpl(rc[DIE_CPU]),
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
              .RZN_MAXN(RZN_MAXN), .G_VCAP(G_VCAP)) u_agi (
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

    sc_die u_sc (
        .clk(clk), .rst_n(rst_n), .link_up(up[DIE_SC]),
        .treq_valid(tqv[DIE_SC]), .treq_ready(tqr[DIE_SC]), .treq(tq[DIE_SC]),
        .tcpl_valid(tcv[DIE_SC]), .tcpl_ready(tcr[DIE_SC]), .tcpl(tc[DIE_SC]),
        .rreq_valid(rqv[DIE_SC]), .rreq_ready(rqr[DIE_SC]), .rreq(rq[DIE_SC]),
        .rcpl_valid(rcv[DIE_SC]), .rcpl_ready(rcr[DIE_SC]), .rcpl(rc[DIE_SC])
    );

    // the BriansArch die behind the gateway to package 2
    logic      [ND-1:0] ga_tqv, ga_tqr, ga_tcv, ga_tcr, ga_rqv, ga_rqr;
    link_req_t          ga_tq;
    link_cpl_t          ga_tc;
    link_req_t [ND-1:0] ga_rq;
    logic      [ND-1:0] ga_rcr;
    pkg_gateway #(.SELF(DIE_ARCH)) u_gate (
        .clk(clk), .rst_n(gate_rst_n),
        .l_treq_valid(tqv[DIE_ARCH]), .l_treq_ready(tqr[DIE_ARCH]), .l_treq(tq[DIE_ARCH]),
        .l_tcpl_valid(tcv[DIE_ARCH]), .l_tcpl_ready(tcr[DIE_ARCH]), .l_tcpl(tc[DIE_ARCH]),
        .l_rreq_valid(rqv[DIE_ARCH]), .l_rreq_ready(rqr[DIE_ARCH]), .l_rreq(rq[DIE_ARCH]),
        .l_rcpl_valid(rcv[DIE_ARCH]), .l_rcpl_ready(rcr[DIE_ARCH]), .l_rcpl(rc[DIE_ARCH]),
        .d_treq_valid(ga_tqv), .d_treq_ready(ga_tqr), .d_treq(ga_tq),
        .d_tcpl_valid(ga_tcv), .d_tcpl_ready(ga_tcr), .d_tcpl(ga_tc),
        .d_rreq_valid(ga_rqv), .d_rreq_ready(ga_rqr), .d_rreq(ga_rq),
        .x_tx_req_valid(x_tx_req_valid), .x_tx_req(x_tx_req), .x_rx_req_valid(x_rx_req_valid), .x_rx_req(x_rx_req),
        .x_tx_rsp_valid(x_tx_rsp_valid), .x_tx_rsp(x_tx_rsp), .x_rx_rsp_valid(x_rx_rsp_valid), .x_rx_rsp(x_rx_rsp)
    );
    logic gate_rst_n;
    reset_sync u_gate_rst (.clk(clk), .rst_n_in(rst_n), .rst_n_out(gate_rst_n));
    arch_die #(.ROWS(ARCH_ROWS), .COLS(ARCH_COLS)) u_arch (
        .clk(clk), .rst_n(rst_n), .link_up(up[DIE_ARCH]),
        .treq_valid(ga_tqv), .treq_ready(ga_tqr), .treq(ga_tq),
        .tcpl_valid(ga_tcv), .tcpl_ready(ga_tcr), .tcpl(ga_tc),
        .rreq_valid(ga_rqv), .rreq_ready(ga_rqr), .rreq(ga_rq),
        .rcpl_valid('0), .rcpl_ready(ga_rcr), .rcpl('0)
    );

    wire unused_ok = &{1'b0, c_mon_wr, c_mon_addr, c_mon_wdata, c_mon_wmask, c_stall, a_mon_wr, a_mon_addr,
                       a_mon_wdata, a_mon_wmask, a_stall, a_rx_ready, a_exit_valid, a_exit_code, ga_rcr};
endmodule : bonercores_pkg
