// Per-core L1 data cache: direct-mapped, 64-byte lines, write-through with no
// write-allocate. Coherence is kept by write-update snooping: every store
// performed on the bus (by any core; up to SNOOP_K per cycle) is broadcast and merged into any
// L1 line holding that address, in the same cycle memory is written. Addresses
// outside RAM (MMIO) bypass the cache. On the CPU die, which keeps a directory
// (cpu_xbar.sv), the only store broadcast here is the core's own; a line that
// somebody else writes is invalidated.
//
// BriansChip: memory answers after many cycles (HBM), so each bus transaction
// is latched here and requested until bus_gnt_i, even if the core withdraws
// its request (a squashed load). A refill that a store snoop or a line
// invalidation touches while it is in flight is not installed (its data may
// be older than that write), but the load that asked for it still takes its
// doubleword from the refill: the load was performed at the L3 when the read
// was accepted, before that write. (Otherwise a stream of writes to a line,
// such as other cores spinning on an AMO, could starve a load from it.)
//
// Loads that run out of order (load_unit.sv) have two lookup ports of their own.
// They do not wait here for a miss: the unit gets the line from the L2, and it is
// installed through the fill ports.
//
// Atomics (LR, SC, AMOs) bypass the cache: they go to the bus as one
// transaction with their funct5 (bus_atom_o / bus_amo_o) and are performed at
// memory; the answer is the old value (LR, AMO) or the SC result.
// Some fields of the shared uop/ROB structs are unused in this module.
/* verilator lint_off UNUSEDSIGNAL */
module l1d_cache
    import riscv_mclass_pkg::*;
#(
    parameter int unsigned     LINES     = 128,
    parameter logic [63:0]     RAM_BASE  = 64'h8000_0000,
    parameter logic [63:0]     RAM_BYTES = 64'h0080_0000,
    parameter int unsigned     SNOOP_K   = 1,     // store snoops per cycle
    parameter int unsigned     INV_K     = 1      // line invalidations per cycle
)(
    input  logic          clk,
    input  logic          rst_n,

    // Core side
    input  logic          req_i,
    input  logic          we_i,
    input  logic [63:0]   addr_i,
    input  logic [1:0]    size_i,
    input  logic [63:0]   wdata_i,
    input  logic [7:0]    wmask_i,      // not 0: a write of these bytes, already in their lanes (addr_i: a doubleword)
    input  logic          atom_i,       // LR / SC / AMO (we_i is 0)
    input  logic [4:0]    amo_i,        // its funct5
    output logic          ready_o,
    output logic [63:0]   rdata_o,      // aligned doubleword containing addr_i
    output logic          held_o,       // the line of addr_i is here

    // Lookups for loads that run out of order, answered in the same cycle
    input  logic [1:0][63:0]  l_pa_i,
    output logic [1:0]        l_hit_o,
    output logic [1:0][63:0]  l_data_o,      // aligned doubleword
    // Lines for them; valid only if they are what memory holds in this cycle
    input  logic [1:0]        f_valid_i,
    input  logic [1:0][63:0]  f_addr_i,
    input  logic [1:0][511:0] f_line_i,

    // Cluster bus
    output logic          bus_req_o,
    output logic          bus_we_o,
    output logic          bus_line_o,   // read a whole 64-byte line
    output logic [63:0]   bus_addr_o,
    output logic [63:0]   bus_wdata_o,  // byte lanes already positioned
    output logic [7:0]    bus_wmask_o,
    output logic          bus_atom_o,
    output logic [4:0]    bus_amo_o,
    input  logic          bus_gnt_i,
    input  logic [63:0]   bus_rdata_i,
    input  logic [511:0]  bus_rline_i,

    // Store snoop broadcast: up to SNOOP_K stores per cycle, to distinct lines
    input  logic [SNOOP_K-1:0]       snoop_valid_i,
    input  logic [SNOOP_K-1:0][63:0] snoop_addr_i,
    input  logic [SNOOP_K-1:0][63:0] snoop_wdata_i,
    input  logic [SNOOP_K-1:0][7:0]  snoop_wmask_i,

    // Line invalidations (somebody else wrote the line, or the directory lost track of it)
    input  logic [INV_K-1:0]         inval_valid_i,
    input  logic [INV_K-1:0][63:0]   inval_addr_i
);

    localparam int unsigned IB = $clog2(LINES);
    localparam int unsigned TB = 64 - 6 - IB;

    logic [LINES-1:0] valid;
    logic [TB-1:0] tag   [LINES];
    logic [511:0]  data  [LINES];

    wire [IB-1:0] idx       = addr_i[6 +: IB];
    wire [TB-1:0] atag      = addr_i[63 -: TB];
    wire          cacheable = (addr_i >= RAM_BASE) && (addr_i < RAM_BASE + RAM_BYTES);
    wire          hit       = cacheable && valid[idx] && tag[idx] == atag && !atom_i;
    assign held_o = valid[idx] && tag[idx] == atag;

    logic [7:0] mask;
    always_comb begin
        case (size_i)
            2'd0:    mask = 8'h01;
            2'd1:    mask = 8'h03;
            2'd2:    mask = 8'h0F;
            default: mask = 8'hFF;
        endcase
        mask = wmask_i != '0 ? wmask_i : mask << addr_i[2:0];
    end

    // the transaction the core asks for this cycle
    logic        n_req, n_we, n_line, n_atom;
    logic [63:0] n_addr, n_wdata;
    logic [7:0]  n_wmask;
    always_comb begin
        n_req   = 1'b0;
        n_we    = we_i;
        n_line  = 1'b0;
        n_addr  = {addr_i[63:3], 3'b000};
        n_wdata = wdata_i << {addr_i[2:0], 3'b000};
        n_wmask = mask;
        n_atom  = atom_i;
        if (req_i) begin
            if (we_i || atom_i) n_req = 1'b1;
            else if (!hit && cacheable) begin
                n_req  = 1'b1;
                n_line = 1'b1;
                n_addr = {addr_i[63:6], 6'd0};
            end else if (!hit) n_req = 1'b1;     // uncached MMIO read
        end
    end

    // the transaction in flight (latched until granted)
    logic        pend, p_we, p_line, p_poison, p_atom;
    logic [4:0]  p_amo;
    logic [63:0] p_addr, p_wdata;
    logic [7:0]  p_wmask;
    wire         cur_we   = pend ? p_we   : n_we;
    wire         cur_line = pend ? p_line : n_line;
    wire         cur_atom = pend ? p_atom : n_atom;
    wire  [4:0]  cur_amo  = pend ? p_amo  : amo_i;
    wire  [63:0] cur_addr = pend ? p_addr : n_addr;
    // the core's request is the one being answered
    wire         same     = req_i && n_req && n_we == cur_we && n_line == cur_line && n_addr == cur_addr &&
                            n_atom == cur_atom && (!n_atom || amo_i == cur_amo) &&
                            (!(n_we || n_atom) ||
                             (n_wdata == (pend ? p_wdata : n_wdata) && n_wmask == (pend ? p_wmask : n_wmask)));

    always_comb begin
        bus_req_o   = pend || n_req;
        bus_we_o    = cur_we;
        bus_line_o  = cur_line;
        bus_addr_o  = cur_addr;
        bus_wdata_o = pend ? p_wdata : n_wdata;
        bus_wmask_o = pend ? p_wmask : n_wmask;
        bus_atom_o  = cur_atom;
        bus_amo_o   = cur_amo;
        rdata_o     = data[idx][addr_i[5:3]*64 +: 64];
        ready_o     = 1'b0;
        if (req_i) begin
            if (!we_i && !atom_i && hit) ready_o = 1'b1;
            else if (bus_gnt_i && same && !cur_line) begin
                ready_o = 1'b1;
                if (!we_i) rdata_o = bus_rdata_i;
            end else if (bus_gnt_i && same && cur_line) begin
                ready_o = 1'b1;                                    // answer from the refill
                rdata_o = bus_rline_i[addr_i[5:3]*64 +: 64];
            end
        end
    end

    always_comb
        for (int n = 0; n < 2; n++) begin
            logic [IB-1:0] li;
            li          = l_pa_i[n][6 +: IB];
            l_hit_o[n]  = valid[li] && tag[li] == l_pa_i[n][63 -: TB];
            l_data_o[n] = data[li][l_pa_i[n][5:3]*64 +: 64];
        end

    wire [IB-1:0] ci = cur_addr[6 +: IB];
    wire [TB-1:0] ct = cur_addr[63 -: TB];
    // a write elsewhere touches the line being refilled
    logic touch;
    always_comb begin
        touch = 1'b0;
        for (int k = 0; k < int'(INV_K); k++)
            if (inval_valid_i[k] && inval_addr_i[k][63:6] == cur_addr[63:6]) touch = 1'b1;
        for (int k = 0; k < int'(SNOOP_K); k++)
            if (snoop_valid_i[k] && snoop_addr_i[k][63:6] == cur_addr[63:6]) touch = 1'b1;
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            valid    <= '0;
            pend     <= 1'b0;
            p_poison <= 1'b0;
            p_atom   <= 1'b0;
            p_amo    <= '0;
            p_we     <= 1'b0;
            p_line   <= 1'b0;
            p_addr   <= '0;
            p_wdata  <= '0;
            p_wmask  <= '0;
        end else begin
            for (int k = 0; k < int'(SNOOP_K); k++)
                if (snoop_valid_i[k]) begin
                    logic [IB-1:0] si;
                    si = snoop_addr_i[k][6 +: IB];
                    if (valid[si] && tag[si] == snoop_addr_i[k][63 -: TB])
                        for (int b = 0; b < 8; b++)
                            if (snoop_wmask_i[k][b])
                                data[si][snoop_addr_i[k][5:3]*64 + b*8 +: 8] <= snoop_wdata_i[k][b*8 +: 8];
                end
            for (int k = 0; k < int'(INV_K); k++)
                if (inval_valid_i[k] && valid[inval_addr_i[k][6 +: IB]] && tag[inval_addr_i[k][6 +: IB]] == inval_addr_i[k][63 -: TB])
                    valid[inval_addr_i[k][6 +: IB]] <= 1'b0;
            if (bus_req_o && bus_gnt_i) begin
                pend     <= 1'b0;
                p_poison <= 1'b0;
                if (cur_line && !cur_we && !(pend && p_poison) && !touch) begin
                    valid[ci] <= 1'b1;
                    tag[ci]   <= ct;
                    data[ci]  <= bus_rline_i;
                end
            end else if (bus_req_o) begin
                if (!pend) begin
                    pend    <= 1'b1;
                    p_we    <= n_we;
                    p_line  <= n_line;
                    p_addr  <= n_addr;
                    p_wdata <= n_wdata;
                    p_wmask <= n_wmask;
                    p_atom  <= n_atom;
                    p_amo   <= amo_i;
                end
                if (touch) p_poison <= 1'b1;
            end
            // a new line comes last: it wins over a store to the line it replaces
            for (int n = 0; n < 2; n++)
                if (f_valid_i[n]) begin
                    valid[f_addr_i[n][6 +: IB]] <= 1'b1;
                    tag[f_addr_i[n][6 +: IB]]   <= f_addr_i[n][63 -: TB];
                    data[f_addr_i[n][6 +: IB]]  <= f_line_i[n];
                end
        end
    end

endmodule : l1d_cache
/* verilator lint_on UNUSEDSIGNAL */
