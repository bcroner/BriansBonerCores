// BriansChip CPU cluster: NUM_CORES BriansRISCV tiles (core + L1I + L1D), one
// port to the chip fabric.
//
// The tiles take turns on the port (round robin; the granted tile keeps it
// until its transaction completes). Every write the port completes is
// broadcast to all tiles as a store snoop (write-update in the L1Ds,
// invalidate in the L1Is), which keeps the write-through L1Ds coherent. Lines
// written by other bus masters (DMA) arrive as line invalidations. The
// cluster port has no atomics, so its cores are built without the A
// extension (EXT_A = 0).
module cpu_cluster
    import riscv_mclass_pkg::*;
#(
    parameter int unsigned NUM_CORES = 4,
    parameter logic [63:0] RAM_BASE  = 64'h8000_0000,
    parameter logic [63:0] RAM_BYTES = 64'h8_0000_0000
)(
    input  logic                    clk,
    input  logic                    rst_n,
    // Port to the chip fabric (same protocol as the tile bus)
    output logic                    req_o,
    output logic                    we_o,
    output logic                    line_o,
    output logic [63:0]             addr_o,
    output logic [63:0]             wdata_o,
    output logic [7:0]              wmask_o,
    input  logic                    gnt_i,
    input  logic [63:0]             rdata_i,
    input  logic [511:0]            rline_i,
    // Lines written by other masters
    input  logic                    inval_valid_i,
    input  logic [63:0]             inval_addr_i,
    // Interrupts, one per hart
    input  logic [NUM_CORES-1:0]    irq_msip_i,
    input  logic [NUM_CORES-1:0]    irq_mtip_i,
    input  logic [NUM_CORES-1:0]    irq_meip_i,
    input  logic [NUM_CORES-1:0]    irq_seip_i,
    input  logic [63:0]             mtime_i,
    // Telemetry
    output logic [NUM_CORES-1:0]    core_stall_o,
    output logic [DECODE_WIDTH-1:0] commit_valid_o [NUM_CORES],
    output logic [63:0]             minstret_o     [NUM_CORES]
);
    localparam int unsigned CB = (NUM_CORES > 1) ? $clog2(NUM_CORES) : 1;

    logic [NUM_CORES-1:0] t_req, t_we, t_line, t_gnt;
    logic [63:0]          t_addr  [NUM_CORES];
    logic [63:0]          t_wdata [NUM_CORES];
    logic [7:0]           t_wmask [NUM_CORES];
    logic                 snoop_valid;
    logic [NUM_CORES-1:0] t_atom;            // always 0: EXT_A = 0
    logic [4:0]           t_amo   [NUM_CORES];

    /* verilator lint_off UNUSEDSIGNAL */    // no split reads: these tiles have no L2
    logic [NUM_CORES-1:0] t_split;
    logic [BUS_IDB-1:0]   t_id    [NUM_CORES];
    /* verilator lint_on UNUSEDSIGNAL */

    genvar c;
    generate
        for (c = 0; c < NUM_CORES; c++) begin : gen_tile
            riscv_soc_tile #(
                .RAM_BASE    (RAM_BASE),
                .RAM_BYTES   (RAM_BYTES),
                .EXT_A       (1'b0)
            ) u_tile (
                .clk           (clk),
                .rst_n         (rst_n),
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
                .bus_rdata_i   (rdata_i),
                .bus_rline_i   (rline_i),
                .bus_split_o   (t_split[c]),
                .bus_id_o      (t_id[c]),
                .bus_acc_i     (1'b0),
                .rsp_valid_i   (1'b0),
                .rsp_id_i      ('0),
                .rsp_line_i    ('0),
                /* verilator lint_off PINCONNECTEMPTY */   // no line ownership on this bus
                .bus_own_o     (),
                .bus_upg_o     (),
                .bus_keep_o    (),
                .bus_wline_o   (),
                .st_mon_valid_o(),
                .st_mon_addr_o (),
                .st_mon_wdata_o(),
                .st_mon_wmask_o(),
                /* verilator lint_on PINCONNECTEMPTY */
                .bus_took_i    (1'b0),
                .bus_rgnt_i    (1'b0),
                .rcl_valid_i   (1'b0),
                .snoop_valid_i (snoop_valid),
                .snoop_addr_i  (addr_o),
                .snoop_wdata_i (wdata_o),
                .snoop_wmask_i (wmask_o),
                .inval_valid_i (inval_valid_i),
                .inval_addr_i  (inval_addr_i),
                .irq_msip_i    (irq_msip_i[c]),
                .irq_mtip_i    (irq_mtip_i[c]),
                .irq_meip_i    (irq_meip_i[c]),
                .irq_seip_i    (irq_seip_i[c]),
                .mtime_i       (mtime_i),
                .core_stall_o  (core_stall_o[c]),
                .commit_valid_o(commit_valid_o[c]),
                .minstret_o    (minstret_o[c])
            );
        end
    endgenerate

    // round-robin arbiter; the granted tile keeps the port until its grant
    logic [CB-1:0] rr, owner, g;
    logic          busy, any;
    logic          f_any;
    logic [CB-1:0] f_g;
    always_comb begin
        f_any = 1'b0;
        f_g   = rr;
        for (int i = NUM_CORES - 1; i >= 0; i--)
            if (t_req[CB'((32'(rr) + 32'(i)) % NUM_CORES)]) begin
                f_any = 1'b1;
                f_g   = CB'((32'(rr) + 32'(i)) % NUM_CORES);
            end
    end
    assign any  = busy || f_any;
    assign g    = busy ? owner : f_g;
    assign req_o   = any && t_req[g];
    assign we_o    = t_we[g];
    assign line_o  = t_line[g];
    assign addr_o  = t_addr[g];
    assign wdata_o = t_wdata[g];
    assign wmask_o = t_wmask[g];
    assign snoop_valid = req_o && gnt_i && we_o;
    always_comb begin
        t_gnt    = '0;
        t_gnt[g] = req_o && gnt_i;
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rr    <= '0;
            owner <= '0;
            busy  <= 1'b0;
        end else if (req_o && gnt_i) begin
            busy <= 1'b0;
            rr   <= CB'((int'(g) + 1) % NUM_CORES);
        end else if (req_o) begin
            busy  <= 1'b1;
            owner <= g;
        end
    end
    wire unused_ok = &{1'b0, t_atom, t_amo[0]};
endmodule : cpu_cluster
