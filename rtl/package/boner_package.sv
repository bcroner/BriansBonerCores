// One BriansBonerCores package: four dies, fully connected (docs/PACKAGE.md).
//
//   die 0  BriansRISCV-256   the CPU die, where Linux boots (rtl/cpu_die/)
//   die 1  BriansAGIOptimizer                              (rtl/agi/)
//   die 2  BriansSupercompute  bcroner/BriansSupercompute, a die_stub here
//   die 3  BriansArch          bcroner/BriansArch,         a die_stub here
//
// Six links join them, one per pair, each a die_link: every die has a link to
// each of the other three. A die's own three link ends are numbered by the
// other die's number, skipping itself, so die d's link i reaches
// die (i < d ? i : i + 1):
//
//      die 0 link 0 -- die 1 link 0      die 1 link 2 -- die 3 link 1
//      die 0 link 1 -- die 2 link 0      die 2 link 2 -- die 3 link 2
//      die 0 link 2 -- die 3 link 0      die 1 link 1 -- die 2 link 1
//
// Each die has its own memory (die_port writes an arriving line into it) and
// its own doorbell interrupt, so a die sends work by writing a payload into
// the far die's memory and then ringing it. Memory is not shared: an address
// in a flit is an address in the receiving die's own memory.
//
// The HBM pseudo-channel ports of the two real dies come out of the package,
// since the memory controllers and their stacks are outside the die RTL.
module boner_package
    import riscv_mclass_pkg::*;
#(
    parameter int unsigned CPU_CORES = 256,
    parameter int unsigned AGI_CORES = 4,
    parameter int unsigned NCH       = 128,
    parameter int unsigned CPU_L3_SETS = 16384,
    parameter int unsigned CPU_L3_WAYS = 16,
    parameter int unsigned AGI_L3_SETS = 16384,
    parameter int unsigned AGI_L3_WAYS = 20,
    parameter int unsigned SNOOP_K   = 8,
    parameter int unsigned RZN_MAXN  = 1024,
    parameter int unsigned G_VCAP    = 65536,
    parameter int unsigned LINK_WIDTH = 16,
    parameter int unsigned LINK_LAT   = 8,
    parameter int unsigned LINK_CREDITS = 8,
    parameter int unsigned STUB_LINES = 256,
    parameter logic [63:0] RAM_BASE  = 64'h8000_0000,
    parameter logic [63:0] RAM_BYTES = 64'h10_0000_0000,
    localparam int unsigned CPU_TW   = $clog2(CPU_CORES + 1),
    localparam int unsigned AGI_TW   = $clog2(1 + 4 + 1 + 1),
    localparam int unsigned CAW      = $clog2(RAM_BYTES / 64'd64 / 64'(NCH))
)(
    input  logic                    clk,
    input  logic                    rst_n,

    // die 0 (CPU) memory pseudo-channels
    output logic [NCH-1:0]          c_hbm_req_valid,
    input  logic [NCH-1:0]          c_hbm_req_ready,
    output logic [NCH-1:0]          c_hbm_req_we,
    output logic [NCH-1:0][CAW-1:0] c_hbm_req_addr,
    output logic [NCH-1:0][511:0]   c_hbm_req_wdata,
    output logic [NCH-1:0][63:0]    c_hbm_req_wmask,
    output logic [NCH-1:0][CPU_TW-1:0] c_hbm_req_tag,
    input  logic [NCH-1:0]          c_hbm_rsp_valid,
    input  logic [NCH-1:0][CPU_TW-1:0] c_hbm_rsp_tag,
    input  logic [NCH-1:0][511:0]   c_hbm_rsp_rdata,
    output logic [NCH-1:0]          c_mon_wr,
    output logic [NCH-1:0][CAW-1:0] c_mon_addr,
    output logic [NCH-1:0][511:0]   c_mon_wdata,
    output logic [NCH-1:0][63:0]    c_mon_wmask,
    output logic                    c_uart_tx_valid,
    output logic [7:0]              c_uart_tx_data,
    output logic                    c_exit_valid,
    output logic [63:0]             c_exit_code,

    // die 1 (AGI) memory pseudo-channels
    output logic [NCH-1:0]          a_hbm_req_valid,
    input  logic [NCH-1:0]          a_hbm_req_ready,
    output logic [NCH-1:0]          a_hbm_req_we,
    output logic [NCH-1:0][CAW-1:0] a_hbm_req_addr,
    output logic [NCH-1:0][511:0]   a_hbm_req_wdata,
    output logic [NCH-1:0][63:0]    a_hbm_req_wmask,
    output logic [NCH-1:0][AGI_TW-1:0] a_hbm_req_tag,
    input  logic [NCH-1:0]          a_hbm_rsp_valid,
    input  logic [NCH-1:0][AGI_TW-1:0] a_hbm_rsp_tag,
    input  logic [NCH-1:0][511:0]   a_hbm_rsp_rdata,
    output logic [NCH-1:0]          a_mon_wr,
    output logic [NCH-1:0][CAW-1:0] a_mon_addr,
    output logic [NCH-1:0][511:0]   a_mon_wdata,
    output logic [NCH-1:0][63:0]    a_mon_wmask,
    output logic                    a_uart_tx_valid,
    output logic [7:0]              a_uart_tx_data,
    output logic                    a_exit_valid,
    output logic [63:0]             a_exit_code,

    // the two dies that live in their own repositories, as stubs
    output logic [63:0]             s_doorbells   [2],
    output logic [63:0]             s_writes      [2],

    // link telemetry: flits each way on each of the six links
    output logic [63:0]             link_flits [6][2],

    // telemetry from the real dies
    output logic [CPU_CORES-1:0]    c_core_stall,
    output logic [63:0]             c_minstret [CPU_CORES],
    output logic [AGI_CORES-1:0]    a_core_stall,
    output logic [63:0]             a_minstret [AGI_CORES]
);
    localparam int unsigned ND    = 4;
    localparam int unsigned NLINK = 3;

    // every die's three link ends
    logic [ND-1:0][NLINK-1:0]        tx_valid, tx_ready, tx_doorbell;
    logic [ND-1:0][NLINK-1:0][63:0]  tx_addr, tx_mask;
    logic [ND-1:0][NLINK-1:0][511:0] tx_data;
    logic [ND-1:0][NLINK-1:0]        rx_valid, rx_ready, rx_doorbell;
    logic [ND-1:0][NLINK-1:0][63:0]  rx_addr, rx_mask;
    logic [ND-1:0][NLINK-1:0][511:0] rx_data;

    // ---------------- the six links ----------------
    // link k joins dies (A[k], B[k]); on die A it is end a_end[k], on die B
    // end b_end[k] (die d's end i reaches die i < d ? i : i + 1)
    localparam int unsigned LA [6] = '{0, 0, 0, 1, 1, 2};
    localparam int unsigned LB [6] = '{1, 2, 3, 2, 3, 3};
    localparam int unsigned EA [6] = '{0, 1, 2, 1, 2, 2};   // end on die LA
    localparam int unsigned EB [6] = '{0, 0, 0, 1, 1, 2};   // end on die LB

    logic link_rst_n;
    reset_sync u_link_rst (.clk(clk), .rst_n_in(rst_n), .rst_n_out(link_rst_n));

    genvar k;
    generate
        for (k = 0; k < 6; k++) begin : gen_link
            die_link #(.WIDTH(LINK_WIDTH), .LAT(LINK_LAT), .CREDITS(LINK_CREDITS)) u_link (
                .clk(clk), .rst_n(link_rst_n),
                .a_tx_valid   (tx_valid   [LA[k]][EA[k]]),
                .a_tx_ready   (tx_ready   [LA[k]][EA[k]]),
                .a_tx_doorbell(tx_doorbell[LA[k]][EA[k]]),
                .a_tx_addr    (tx_addr    [LA[k]][EA[k]]),
                .a_tx_data    (tx_data    [LA[k]][EA[k]]),
                .a_tx_mask    (tx_mask    [LA[k]][EA[k]]),
                .a_rx_valid   (rx_valid   [LA[k]][EA[k]]),
                .a_rx_ready   (rx_ready   [LA[k]][EA[k]]),
                .a_rx_doorbell(rx_doorbell[LA[k]][EA[k]]),
                .a_rx_addr    (rx_addr    [LA[k]][EA[k]]),
                .a_rx_data    (rx_data    [LA[k]][EA[k]]),
                .a_rx_mask    (rx_mask    [LA[k]][EA[k]]),
                .b_tx_valid   (tx_valid   [LB[k]][EB[k]]),
                .b_tx_ready   (tx_ready   [LB[k]][EB[k]]),
                .b_tx_doorbell(tx_doorbell[LB[k]][EB[k]]),
                .b_tx_addr    (tx_addr    [LB[k]][EB[k]]),
                .b_tx_data    (tx_data    [LB[k]][EB[k]]),
                .b_tx_mask    (tx_mask    [LB[k]][EB[k]]),
                .b_rx_valid   (rx_valid   [LB[k]][EB[k]]),
                .b_rx_ready   (rx_ready   [LB[k]][EB[k]]),
                .b_rx_doorbell(rx_doorbell[LB[k]][EB[k]]),
                .b_rx_addr    (rx_addr    [LB[k]][EB[k]]),
                .b_rx_data    (rx_data    [LB[k]][EB[k]]),
                .b_rx_mask    (rx_mask    [LB[k]][EB[k]]),
                .a_to_b_flits (link_flits[k][0]),
                .b_to_a_flits (link_flits[k][1])
            );
        end
    endgenerate

    // ---------------- die 0: the CPU die ----------------
    cpu_die #(.NUM_CORES(CPU_CORES), .NCH(NCH), .L3_SETS(CPU_L3_SETS), .L3_WAYS(CPU_L3_WAYS),
              .SNOOP_K(SNOOP_K), .RAM_BASE(RAM_BASE), .RAM_BYTES(RAM_BYTES), .NLINK(NLINK)) u_cpu (
        .clk(clk), .rst_n(rst_n),
        .hbm_req_valid(c_hbm_req_valid), .hbm_req_ready(c_hbm_req_ready), .hbm_req_we(c_hbm_req_we),
        .hbm_req_addr(c_hbm_req_addr), .hbm_req_wdata(c_hbm_req_wdata), .hbm_req_wmask(c_hbm_req_wmask),
        .hbm_req_tag(c_hbm_req_tag), .hbm_rsp_valid(c_hbm_rsp_valid), .hbm_rsp_tag(c_hbm_rsp_tag),
        .hbm_rsp_rdata(c_hbm_rsp_rdata),
        .mon_wr(c_mon_wr), .mon_addr(c_mon_addr), .mon_wdata(c_mon_wdata), .mon_wmask(c_mon_wmask),
        .uart_tx_valid(c_uart_tx_valid), .uart_tx_data(c_uart_tx_data),
        .exit_valid(c_exit_valid), .exit_code(c_exit_code),
        .ext_irq_i(32'd0),
        .lk_tx_valid(tx_valid[0]), .lk_tx_ready(tx_ready[0]), .lk_tx_doorbell(tx_doorbell[0]),
        .lk_tx_addr(tx_addr[0]), .lk_tx_data(tx_data[0]), .lk_tx_mask(tx_mask[0]),
        .lk_rx_valid(rx_valid[0]), .lk_rx_ready(rx_ready[0]), .lk_rx_doorbell(rx_doorbell[0]),
        .lk_rx_addr(rx_addr[0]), .lk_rx_data(rx_data[0]), .lk_rx_mask(rx_mask[0]),
        .core_stall(c_core_stall), .minstret(c_minstret)
    );

    // ---------------- die 1: the AGI die ----------------
    agi_die #(.NUM_CORES(AGI_CORES), .NCH(NCH), .L3_SETS(AGI_L3_SETS), .L3_WAYS(AGI_L3_WAYS),
              .RZN_MAXN(RZN_MAXN), .G_VCAP(G_VCAP), .RAM_BASE(RAM_BASE), .RAM_BYTES(RAM_BYTES),
              .NLINK(NLINK)) u_agi (
        .clk(clk), .rst_n(rst_n),
        .hbm_req_valid(a_hbm_req_valid), .hbm_req_ready(a_hbm_req_ready), .hbm_req_we(a_hbm_req_we),
        .hbm_req_addr(a_hbm_req_addr), .hbm_req_wdata(a_hbm_req_wdata), .hbm_req_wmask(a_hbm_req_wmask),
        .hbm_req_tag(a_hbm_req_tag), .hbm_rsp_valid(a_hbm_rsp_valid), .hbm_rsp_tag(a_hbm_rsp_tag),
        .hbm_rsp_rdata(a_hbm_rsp_rdata),
        .mon_wr(a_mon_wr), .mon_addr(a_mon_addr), .mon_wdata(a_mon_wdata), .mon_wmask(a_mon_wmask),
        .uart_tx_valid(a_uart_tx_valid), .uart_tx_data(a_uart_tx_data),
        .exit_valid(a_exit_valid), .exit_code(a_exit_code),
        .lk_tx_valid(tx_valid[1]), .lk_tx_ready(tx_ready[1]), .lk_tx_doorbell(tx_doorbell[1]),
        .lk_tx_addr(tx_addr[1]), .lk_tx_data(tx_data[1]), .lk_tx_mask(tx_mask[1]),
        .lk_rx_valid(rx_valid[1]), .lk_rx_ready(rx_ready[1]), .lk_rx_doorbell(rx_doorbell[1]),
        .lk_rx_addr(rx_addr[1]), .lk_rx_data(rx_data[1]), .lk_rx_mask(rx_mask[1]),
        .core_stall(a_core_stall), .minstret(a_minstret)
    );

    // ---------------- dies 2 and 3: stubs ----------------
    genvar d;
    generate
        for (d = 0; d < 2; d++) begin : gen_stub
            die_stub #(.NLINK(NLINK), .LINES(STUB_LINES), .RAM_BASE(RAM_BASE)) u_stub (
                .clk(clk), .rst_n(link_rst_n),
                .lk_tx_valid(tx_valid[d+2]), .lk_tx_ready(tx_ready[d+2]),
                .lk_tx_doorbell(tx_doorbell[d+2]), .lk_tx_addr(tx_addr[d+2]),
                .lk_tx_data(tx_data[d+2]), .lk_tx_mask(tx_mask[d+2]),
                .lk_rx_valid(rx_valid[d+2]), .lk_rx_ready(rx_ready[d+2]),
                .lk_rx_doorbell(rx_doorbell[d+2]), .lk_rx_addr(rx_addr[d+2]),
                .lk_rx_data(rx_data[d+2]), .lk_rx_mask(rx_mask[d+2]),
                .doorbells(s_doorbells[d]), .writes(s_writes[d])
            );
        end
    endgenerate
endmodule : boner_package
