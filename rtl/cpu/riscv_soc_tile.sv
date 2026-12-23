// One CPU tile: a BriansRISCV M-Class core, its Sv39 MMU (ITLB, DTLB and a
// page-table walker), its L1 instruction cache and its L1 data cache, sharing
// one bus port.
//
// Bus protocol (tile -> cluster or crossbar): a requester holds bus_req_o and
// its fields steady until bus_gnt_i; read data (bus_rdata_i for a word,
// bus_rline_i for a 64-byte line) is valid in the bus_gnt_i cycle. Memory may
// take any number of cycles. bus_atom_o marks an atomic (bus_amo_o: its
// funct5; the answer is the old value or the SC result). The walker, the data
// cache and the instruction cache take turns; the one granted the bus keeps
// it until its transaction completes.
module riscv_soc_tile
    import riscv_mclass_pkg::*;
#(
    parameter logic [7:0]  CORE_HART_ID = 8'd0,
    parameter logic [63:0] RAM_BASE     = 64'h8000_0000,
    parameter logic [63:0] RAM_BYTES    = 64'h0080_0000,
    parameter int unsigned ILINES       = 512,
    parameter int unsigned DLINES       = 128,
    parameter int unsigned SNOOP_K      = 1,    // store snoops per cycle
    parameter bit          EXT_A        = 1'b1  // the bus performs atomics
)(
    input  logic                    clk,
    input  logic                    rst_n,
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
    // Store snoop broadcast and line invalidation
    input  logic [SNOOP_K-1:0]       snoop_valid_i,
    input  logic [SNOOP_K-1:0][63:0] snoop_addr_i,
    input  logic [SNOOP_K-1:0][63:0] snoop_wdata_i,
    input  logic [SNOOP_K-1:0][7:0]  snoop_wmask_i,
    input  logic                    inval_valid_i,
    input  logic [63:0]             inval_addr_i,
    // Interrupts and time
    input  logic                    irq_msip_i,
    input  logic                    irq_mtip_i,
    input  logic                    irq_meip_i,
    input  logic                    irq_seip_i,
    input  logic [63:0]             mtime_i,
    // Telemetry
    output logic                    core_stall_o,
    output logic [DECODE_WIDTH-1:0] commit_valid_o,
    output logic [63:0]             minstret_o
);
    logic [XLEN-1:0] imem_addr;
    logic [31:0]     imem_rdata [DECODE_WIDTH];
    logic            imem_ready, imem_fault, l1i_ready;
    logic [$clog2(DECODE_WIDTH+1)-1:0] imem_count;
    logic            dreq, dwe, damo, dready, dfault;
    logic [4:0]      damo_op;
    logic [XLEN-1:0] daddr, dwdata, drdata;
    logic [1:0]      dsize;
    logic            branch_flush, flush, sfence, sum, mxr;
    logic [1:0]      priv, dpriv;
    logic [63:0]     satp;
    logic [XLEN-1:0] recover_pc;

    riscv_mclass_top #(.EXT_A(EXT_A)) u_core (
        .clk           (clk),
        .rst_n         (rst_n),
        .hart_id_i     (64'(CORE_HART_ID)),
        .imem_addr_o   (imem_addr),
        .imem_rdata_i  (imem_rdata),
        .imem_ready_i  (imem_ready),
        .imem_count_i  (imem_count),
        .imem_fault_i  (imem_fault),
        .dreq_o        (dreq),
        .dwe_o         (dwe),
        .damo_o        (damo),
        .damo_op_o     (damo_op),
        .daddr_o       (daddr),
        .dsize_o       (dsize),
        .dwdata_o      (dwdata),
        .dready_i      (dready),
        .drdata_i      (drdata),
        .dfault_i      (dfault),
        .priv_o        (priv),
        .dpriv_o       (dpriv),
        .satp_o        (satp),
        .sum_o         (sum),
        .mxr_o         (mxr),
        .sfence_o      (sfence),
        .flush_o       (flush),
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

    // ---------------- MMU ----------------
    logic [63:0] i_pa, d_pa, w_addr;
    logic        i_ok, d_ok, w_req, w_gnt;
    mmu u_mmu (
        .clk       (clk),
        .rst_n     (rst_n),
        .priv_i    (priv),
        .dpriv_i   (dpriv),
        .satp_i    (satp),
        .sum_i     (sum),
        .mxr_i     (mxr),
        .sfence_i  (sfence),
        .flush_i   (flush),
        .i_va_i    (imem_addr),
        .i_pa_o    (i_pa),
        .i_ok_o    (i_ok),
        .i_fault_o (imem_fault),
        .d_req_i   (dreq),
        .d_write_i (dwe || (damo && damo_op != 5'b00010)),
        .d_va_i    (daddr),
        .d_pa_o    (d_pa),
        .d_ok_o    (d_ok),
        .d_fault_o (dfault),
        .w_req_o   (w_req),
        .w_addr_o  (w_addr),
        .w_gnt_i   (w_gnt),
        .w_rdata_i (bus_rdata_i)
    );
    assign imem_ready = imem_fault || (i_ok && l1i_ready);

    logic        i_req, i_gnt;
    logic [63:0] i_addr;
    l1i_cache #(.LINES(ILINES), .SNOOP_K(SNOOP_K)) u_l1i (
        .clk          (clk),
        .rst_n        (rst_n),
        .fetch_addr_i (i_pa),
        .fetch_en_i   (i_ok),
        .rdata_o      (imem_rdata),
        .ready_o      (l1i_ready),
        .count_o      (imem_count),
        .bus_req_o    (i_req),
        .bus_addr_o   (i_addr),
        .bus_gnt_i    (i_gnt),
        .bus_rline_i  (bus_rline_i),
        .snoop_valid_i(snoop_valid_i),
        .snoop_addr_i (snoop_addr_i),
        .inval_valid_i(inval_valid_i),
        .inval_addr_i (inval_addr_i)
    );

    logic        d_req, d_we, d_line, d_gnt, d_atom, l1d_ready;
    logic [4:0]  d_amo;
    logic [63:0] d_addr, d_wdata;
    logic [7:0]  d_wmask;
    l1d_cache #(.LINES(DLINES), .RAM_BASE(RAM_BASE), .RAM_BYTES(RAM_BYTES), .SNOOP_K(SNOOP_K)) u_l1d (
        .clk          (clk),
        .rst_n        (rst_n),
        .req_i        (dreq && d_ok && !dfault),
        .we_i         (dwe),
        .addr_i       (d_pa),
        .size_i       (dsize),
        .wdata_i      (dwdata),
        .atom_i       (damo),
        .amo_i        (damo_op),
        .ready_o      (l1d_ready),
        .rdata_o      (drdata),
        .bus_req_o    (d_req),
        .bus_we_o     (d_we),
        .bus_line_o   (d_line),
        .bus_addr_o   (d_addr),
        .bus_wdata_o  (d_wdata),
        .bus_wmask_o  (d_wmask),
        .bus_atom_o   (d_atom),
        .bus_amo_o    (d_amo),
        .bus_gnt_i    (d_gnt),
        .bus_rdata_i  (bus_rdata_i),
        .bus_rline_i  (bus_rline_i),
        .snoop_valid_i(snoop_valid_i),
        .snoop_addr_i (snoop_addr_i),
        .snoop_wdata_i(snoop_wdata_i),
        .snoop_wmask_i(snoop_wmask_i),
        .inval_valid_i(inval_valid_i),
        .inval_addr_i (inval_addr_i)
    );
    assign dready = d_ok && !dfault && l1d_ready;

    // ---------------- bus arbiter ----------------
    // The owner keeps the bus until its grant. A free bus goes to the walker
    // first, then the data cache unless the instruction cache was refused
    // last time.
    typedef enum logic [1:0] { O_I, O_D, O_W } own_e;
    logic busy, last_i;
    own_e own, pick;
    always_comb begin
        if (busy)            pick = own;
        else if (w_req)      pick = O_W;
        else if (i_req && (!d_req || !last_i)) pick = O_I;
        else                 pick = O_D;
        bus_wdata_o = d_wdata;
        bus_atom_o  = 1'b0;
        bus_amo_o   = d_amo;
        case (pick)
            O_I: begin
                bus_req_o   = i_req;
                bus_we_o    = 1'b0;
                bus_line_o  = 1'b1;
                bus_addr_o  = i_addr;
                bus_wmask_o = 8'h00;
            end
            O_W: begin
                bus_req_o   = w_req;
                bus_we_o    = 1'b0;
                bus_line_o  = 1'b0;
                bus_addr_o  = w_addr;
                bus_wmask_o = 8'h00;
            end
            default: begin
                bus_req_o   = d_req;
                bus_we_o    = d_we;
                bus_line_o  = d_line;
                bus_addr_o  = d_addr;
                bus_wmask_o = d_wmask;
                bus_atom_o  = d_atom;
            end
        endcase
    end
    assign i_gnt = pick == O_I && bus_gnt_i;
    assign d_gnt = pick == O_D && bus_gnt_i;
    assign w_gnt = pick == O_W && bus_gnt_i;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            busy   <= 1'b0;
            own    <= O_D;
            last_i <= 1'b0;
        end else if (bus_req_o && bus_gnt_i) begin
            busy   <= 1'b0;
            if (pick != O_W) last_i <= pick == O_I;
        end else if (bus_req_o) begin
            busy <= 1'b1;
            own  <= pick;
        end
    end

    // Telemetry only
    wire unused_ok = &{1'b0, branch_flush, recover_pc};

endmodule : riscv_soc_tile
