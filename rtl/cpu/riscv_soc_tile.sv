// One CPU tile: a BriansRISCV M-Class core (with its Sv39 TLB, page-table
// walker and PMP), its L1 instruction cache and its L1 data cache, sharing
// one bus port.
//
// Bus protocol (tile -> cluster or crossbar): a requester holds bus_req_o and
// its fields steady until bus_gnt_i; read data (bus_rdata_i for a word,
// bus_rline_i for a 64-byte line) is valid in the bus_gnt_i cycle. Memory may
// take any number of cycles. bus_atom_o marks an atomic (bus_amo_o: its
// funct5; the answer is the old value or the SC result). The data cache (which
// also serves the page-table walker) and the instruction cache take turns; the one granted the bus keeps
// it until its transaction completes.
module riscv_soc_tile
    import riscv_mclass_pkg::*;
#(
    parameter logic [63:0] RAM_BASE     = 64'h8000_0000,
    parameter logic [63:0] RAM_BYTES    = 64'h0080_0000,
    parameter int unsigned ILINES       = 512,
    parameter int unsigned DLINES       = 128,
    parameter int unsigned SNOOP_K      = 1,    // store snoops per cycle
    parameter int unsigned INV_K        = 1,    // line invalidations per cycle
    parameter bit          DIR          = 1'b0, // coherence by directory (cpu_xbar.sv): nobody sends this tile
                                                // stores; it merges its own, and drops the lines it is told to
    parameter bit          EXT_A        = 1'b1, // the bus performs atomics
    parameter int unsigned L2_SETS      = 0,    // private L2; 0: none, the L1s share the bus port
    parameter int unsigned L2_WAYS      = 8,
    parameter int unsigned L2_NMSHR     = 16
)(
    input  logic                    clk,
    input  logic                    rst_n,
    input  logic [7:0]              hart_id_i,     // an input, so that all tiles are one module
    // Bus port
    output logic                    bus_req_o,
    output logic                    bus_we_o,
    output logic                    bus_line_o,
    output logic [63:0]             bus_addr_o,
    output logic [63:0]             bus_wdata_o,
    output logic [7:0]              bus_wmask_o,
    output logic                    bus_atom_o,
    output logic [4:0]              bus_amo_o,
    input  logic                    bus_gnt_i,
    input  logic [63:0]             bus_rdata_i,
    input  logic [511:0]            bus_rline_i,
    // Split line reads (tiles with an L2): accepted by acc, answered by id in any order
    output logic                    bus_split_o,
    output logic [BUS_IDB-1:0]      bus_id_o,
    input  logic                    bus_acc_i,
    input  logic                    rsp_valid_i,
    input  logic [BUS_IDB-1:0]      rsp_id_i,
    input  logic [511:0]            rsp_line_i,
    // Line ownership (tiles with an L2 under a directory: cpu_xbar.sv)
    output logic                    bus_own_o,     // with a split read: become the line's owner
    output logic                    bus_upg_o,     // become the owner of a line that is here
    output logic                    bus_keep_o,    // with a line write: keep a copy
    output logic [511:0]            bus_wline_o,
    input  logic                    bus_took_i,
    input  logic                    bus_rgnt_i,
    input  logic [INV_K-1:0]        rcl_valid_i,   // with inval_addr_i: write the line back if it is owned
    // Store snoop broadcast and line invalidation
    input  logic [SNOOP_K-1:0]       snoop_valid_i,
    input  logic [SNOOP_K-1:0][63:0] snoop_addr_i,
    input  logic [SNOOP_K-1:0][63:0] snoop_wdata_i,
    input  logic [SNOOP_K-1:0][7:0]  snoop_wmask_i,
    input  logic [INV_K-1:0]         inval_valid_i,
    input  logic [INV_K-1:0][63:0]   inval_addr_i,
    // Interrupts and time
    input  logic                    irq_msip_i,
    input  logic                    irq_mtip_i,
    input  logic                    irq_meip_i,
    input  logic                    irq_seip_i,
    input  logic [63:0]             mtime_i,
    // Telemetry
    output logic                    core_stall_o,
    // a store as it is performed in this tile's own caches (with a directory)
    output logic [1:0]              st_mon_valid_o,
    output logic [1:0][63:0]        st_mon_addr_o,
    output logic [1:0][63:0]        st_mon_wdata_o,
    output logic [1:0][7:0]         st_mon_wmask_o,
    output logic [DECODE_WIDTH-1:0] commit_valid_o,
    output logic [63:0]             minstret_o
);
    logic [XLEN-1:0] imem_addr, imem2_addr;
    logic [31:0]     imem_rdata [DECODE_WIDTH+1];
    logic [31:0]     imem2_rdata;
    logic            imem_ready, imem_en, imem2_req, imem2_ready;
    logic [$clog2(DECODE_WIDTH+2)-1:0] imem_words;
    logic            dreq, dwe, damo, dready, dheld, l2_held;
    // the stores this tile's caches see: the die's, or with a directory its own
    localparam int unsigned SK = DIR ? 2 : SNOOP_K;
    logic                s2_req, s2_gnt;
    logic [63:0]         s2_addr, s2_wdata;
    logic [7:0]          s2_wmask;
    logic [SK-1:0]       sn_valid;
    logic [SK-1:0][63:0] sn_addr, sn_wdata;
    logic [SK-1:0][7:0]  sn_wmask;
    generate
        if (DIR) begin : gen_own
            // performed when granted: by the L2, in a line the core owns, or by the crossbar
            assign sn_valid[0] = (L2_SETS != 0) ? d_req && d_we && d_gnt : bus_req_o && bus_we_o && bus_gnt_i;
            assign sn_addr[0]  = (L2_SETS != 0) ? d_addr  : bus_addr_o;
            assign sn_wdata[0] = (L2_SETS != 0) ? d_wdata : bus_wdata_o;
            assign sn_wmask[0] = (L2_SETS != 0) ? d_wmask : bus_wmask_o;
            // and the second store of the cycle
            assign sn_valid[1] = s2_req && s2_gnt;
            assign sn_addr[1]  = s2_addr;
            assign sn_wdata[1] = s2_wdata;
            assign sn_wmask[1] = s2_wmask;
            wire unused_sn = &{1'b0, snoop_valid_i, snoop_addr_i, snoop_wdata_i, snoop_wmask_i};
        end else begin : gen_all
            assign sn_valid = snoop_valid_i;
            assign sn_addr  = snoop_addr_i;
            assign sn_wdata = snoop_wdata_i;
            assign sn_wmask = snoop_wmask_i;
        end
    endgenerate
    logic [4:0]      damo_op;
    logic [XLEN-1:0] daddr, dwdata, drdata;
    logic [1:0]      dsize;
    logic [7:0]      dwmask;
    logic            branch_flush;
    logic [XLEN-1:0] recover_pc;
    // loads that run out of order
    logic [1:0][63:0]  l1_pa, l1_data, ans_addr;
    logic [1:0]        l1_hit, ans_v, ans_ok;
    logic              e_req, e_take, e_nack, o_req;
    logic [63:0]       o_addr;
    // lines to drop: the directory's, and one the L2 has just given up
    logic [INV_K:0]        iv_valid;
    logic [INV_K:0][63:0]  iv_addr;
    logic                  gone_valid;
    logic [63:0]           gone_addr;
    assign iv_valid = {gone_valid, inval_valid_i};
    assign iv_addr  = {gone_addr, inval_addr_i};
    logic [63:0]       e_addr, e_nack_addr;
    logic [1:0][511:0] ans_line;

    riscv_mclass_top #(.RAM_BASE(RAM_BASE), .RAM_BYTES(RAM_BYTES), .EXT_A(EXT_A), .OOO_LOADS(L2_SETS != 0),
                       .SNOOP_K(SK), .INV_K(INV_K + 1)) u_core (
        .clk           (clk),
        .rst_n         (rst_n),
        .hart_id_i     (64'(hart_id_i)),
        .imem_addr_o   (imem_addr),
        .imem_en_o     (imem_en),
        .imem_rdata_i  (imem_rdata),
        .imem_ready_i  (imem_ready),
        .imem_words_i  (imem_words),
        .imem2_addr_o  (imem2_addr),
        .imem2_rdata_i (imem2_rdata),
        .imem2_req_o   (imem2_req),
        .imem2_ready_i (imem2_ready),
        .dreq_o        (dreq),
        .dwe_o         (dwe),
        .daddr_o       (daddr),
        .dsize_o       (dsize),
        .dwdata_o      (dwdata),
        .dwmask_o      (dwmask),
        .damo_o        (damo),
        .damo_f5_o     (damo_op),
        .dready_i      (dready),
        .dheld_i       (dheld || l2_held),            // the line a store is written to is here
        .sb2_req_o     (s2_req),
        .sb2_addr_o    (s2_addr),
        .sb2_data_o    (s2_wdata),
        .sb2_mask_o    (s2_wmask),
        .sb2_gnt_i     (s2_gnt),
        .own_req_o     (o_req),
        .own_addr_o    (o_addr),
        .drdata_i      (drdata),
        .l1_pa_o       (l1_pa),
        .l1_hit_i      (l1_hit),
        .l1_data_i     (l1_data),
        .e_req_o       (e_req),
        .e_addr_o      (e_addr),
        .e_take_i      (e_take),
        .e_nack_i      (e_nack),
        .e_nack_addr_i (e_nack_addr),
        .ans_v_i       (ans_v),
        .ans_ok_i      (ans_ok),
        .ans_addr_i    (ans_addr),
        .ans_line_i    (ans_line),
        .snoop_valid_i (sn_valid),
        .snoop_addr_i  (sn_addr),
        .snoop_wmask_i (sn_wmask),
        .inval_valid_i (iv_valid),
        .inval_addr_i  (iv_addr),
        .irq_msip_i    (irq_msip_i),
        .irq_mtip_i    (irq_mtip_i),
        .irq_meip_i    (irq_meip_i),
        .irq_seip_i    (irq_seip_i),
        .mtime_i       (mtime_i),
        .core_stall_o  (core_stall_o),
        .commit_valid_o(commit_valid_o),
        .branch_flush_o(branch_flush),
        .recover_pc_o  (recover_pc),
        .minstret_o    (minstret_o)
    );

    logic [511:0] i_rline, d_rline;
    logic [63:0]  d_rdata;
    logic        i_req, i_gnt;
    logic [63:0] i_addr;
    l1i_cache #(.LINES(ILINES), .SNOOP_K(SK), .INV_K(INV_K + 1)) u_l1i (
        .clk          (clk),
        .rst_n        (rst_n),
        .fetch_addr_i (imem_addr),
        .fetch_en_i   (imem_en),
        .rdata_o      (imem_rdata),
        .ready_o      (imem_ready),
        .count_o      (imem_words),
        .fetch2_addr_i(imem2_addr),
        .fetch2_en_i  (imem2_req),
        .rdata2_o     (imem2_rdata),
        .ready2_o     (imem2_ready),
        .bus_req_o    (i_req),
        .bus_addr_o   (i_addr),
        .bus_gnt_i    (i_gnt),
        .bus_rline_i  (i_rline),
        .snoop_valid_i(sn_valid),
        .snoop_addr_i (sn_addr),
        .inval_valid_i(iv_valid),
        .inval_addr_i (iv_addr),
        .flush_i      (branch_flush)
    );

    logic        d_req, d_we, d_line, d_gnt, d_atom;
    logic [4:0]  d_amo;
    logic [63:0] d_addr, d_wdata;
    logic [7:0]  d_wmask;
    l1d_cache #(.LINES(DLINES), .RAM_BASE(RAM_BASE), .RAM_BYTES(RAM_BYTES), .SNOOP_K(SK), .INV_K(INV_K + 1)) u_l1d (
        .clk          (clk),
        .rst_n        (rst_n),
        .req_i        (dreq),
        .we_i         (dwe),
        .addr_i       (daddr),
        .size_i       (dsize),
        .wdata_i      (dwdata),
        .wmask_i      (dwmask),
        .atom_i       (damo),
        .amo_i        (damo_op),
        .ready_o      (dready),
        .rdata_o      (drdata),
        .held_o       (dheld),
        .l_pa_i       (l1_pa),
        .l_hit_o      (l1_hit),
        .l_data_o     (l1_data),
        .f_valid_i    (ans_v & ans_ok),
        .f_addr_i     (ans_addr),
        .f_line_i     (ans_line),
        .bus_req_o    (d_req),
        .bus_we_o     (d_we),
        .bus_line_o   (d_line),
        .bus_addr_o   (d_addr),
        .bus_wdata_o  (d_wdata),
        .bus_wmask_o  (d_wmask),
        .bus_atom_o   (d_atom),
        .bus_amo_o    (d_amo),
        .bus_gnt_i    (d_gnt),
        .bus_rdata_i  (d_rdata),
        .bus_rline_i  (d_rline),
        .snoop_valid_i(sn_valid),
        .snoop_addr_i (sn_addr),
        .snoop_wdata_i(sn_wdata),
        .snoop_wmask_i(sn_wmask),
        .inval_valid_i(iv_valid),
        .inval_addr_i (iv_addr)
    );

    generate
    if (L2_SETS != 0) begin : gen_l2
        logic ord_d, put;
        l2_cache #(.SETS(L2_SETS), .WAYS(L2_WAYS), .NMSHR(L2_NMSHR), .INV_K(INV_K), .IDB(BUS_IDB),
                   .RAM_BASE(RAM_BASE), .RAM_BYTES(RAM_BYTES)) u_l2 (
            .clk(clk), .rst_n(rst_n),
            .d_req(d_req), .d_we(d_we), .d_line(d_line), .d_addr(d_addr), .d_wdata(d_wdata), .d_wmask(d_wmask),
            .s2_req(s2_req), .s2_addr(s2_addr), .s2_wdata(s2_wdata), .s2_wmask(s2_wmask), .s2_gnt(s2_gnt),
            .d_atom(d_atom), .d_gnt(d_gnt), .d_held(l2_held), .d_rdata(d_rdata), .d_rline(d_rline),
            .i_req(i_req), .i_addr(i_addr), .i_gnt(i_gnt), .i_rline(i_rline),
            .e_req(e_req), .e_addr(e_addr), .e_take(e_take), .e_nack(e_nack), .e_nack_addr(e_nack_addr),
            .e_v(ans_v), .e_ok(ans_ok), .e_v_addr(ans_addr), .e_line(ans_line),
            .o_req(o_req), .o_addr(o_addr),
            .bus_req(bus_req_o), .bus_ord_d(ord_d), .bus_split(bus_split_o), .bus_own(bus_own_o), .bus_upg(bus_upg_o),
            .bus_put(put), .bus_keep(bus_keep_o), .bus_wline(bus_wline_o), .bus_id(bus_id_o),
            .bus_line(bus_line_o), .bus_addr(bus_addr_o), .bus_acc(bus_acc_i), .bus_took(bus_took_i), .bus_gnt(bus_gnt_i), .bus_rgnt(bus_rgnt_i),
            .bus_rdata(bus_rdata_i), .bus_rline(bus_rline_i),
            .rsp_valid(rsp_valid_i), .rsp_id(rsp_id_i), .rsp_line(rsp_line_i),
            .inval_valid_i(inval_valid_i), .rcl_valid_i(rcl_valid_i), .inval_addr_i(inval_addr_i),
            .gone_valid(gone_valid), .gone_addr(gone_addr)
        );
        assign bus_we_o    = (ord_d && d_we) || put;
        assign bus_wdata_o = d_wdata;
        assign bus_wmask_o = ord_d ? d_wmask : 8'h00;
        assign bus_atom_o  = ord_d && d_atom;
        assign bus_amo_o   = d_amo;
    end else begin : gen_arb
        // ---------------- bus arbiter ----------------
        // The owner keeps the bus until its grant. A free bus goes to the data
        // cache unless the instruction cache was refused last time.
        logic busy, last_i, own_i, pick_i;
        always_comb begin
            pick_i      = busy ? own_i : (i_req && (!d_req || !last_i));
            bus_req_o   = pick_i ? i_req  : d_req;
            bus_we_o    = !pick_i && d_we;
            bus_line_o  = pick_i || d_line;
            bus_addr_o  = pick_i ? i_addr : d_addr;
            bus_wdata_o = d_wdata;
            bus_wmask_o = pick_i ? 8'h00  : d_wmask;
            bus_atom_o  = !pick_i && d_atom;
            bus_amo_o   = d_amo;
        end
        assign i_gnt = pick_i && bus_gnt_i;
        assign d_gnt = !pick_i && bus_gnt_i;
        always_ff @(posedge clk or negedge rst_n) begin
            if (!rst_n) begin
                busy   <= 1'b0;
                own_i  <= 1'b0;
                last_i <= 1'b0;
            end else if (bus_req_o && bus_gnt_i) begin
                busy   <= 1'b0;
                last_i <= pick_i;
            end else if (bus_req_o) begin
                busy  <= 1'b1;
                own_i <= pick_i;
            end
        end
        assign i_rline     = bus_rline_i;
        assign d_rline     = bus_rline_i;
        assign d_rdata     = bus_rdata_i;
        assign bus_split_o = 1'b0;
        assign bus_id_o    = '0;
        assign {bus_own_o, bus_upg_o, bus_keep_o, gone_valid, l2_held, s2_gnt} = '0;
        assign bus_wline_o = '0;
        assign gone_addr   = '0;
        assign {e_take, e_nack, ans_v, ans_ok} = '0;
        assign e_nack_addr = '0;
        assign ans_addr    = '0;
        assign ans_line    = '0;
        wire unused_l2 = &{1'b0, s2_req, s2_addr, s2_wdata, s2_wmask, o_req, o_addr, bus_took_i, bus_rgnt_i, rcl_valid_i, e_req, e_addr, bus_acc_i, rsp_valid_i, rsp_id_i, rsp_line_i};
    end
    endgenerate

    generate
        if (DIR) begin : gen_mon
            assign st_mon_valid_o = sn_valid[1:0];
            assign st_mon_addr_o  = sn_addr[1:0];
            assign st_mon_wdata_o = sn_wdata[1:0];
            assign st_mon_wmask_o = sn_wmask[1:0];
        end else begin : gen_nomon
            assign {st_mon_valid_o, st_mon_addr_o, st_mon_wdata_o, st_mon_wmask_o} = '0;
        end
    endgenerate

    // Telemetry only
    wire unused_ok = &{1'b0, recover_pc};

endmodule : riscv_soc_tile
