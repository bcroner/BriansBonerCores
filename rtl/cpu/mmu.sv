// Sv39 memory management unit of a BriansRISCV tile.
//
// Translates instruction fetches (ITLB) and data accesses (DTLB) when satp
// selects Sv39 and the effective privilege is below M. Both TLBs are fully
// associative, hold 4 KB, 2 MB and 1 GB pages, and are filled by one shared
// hardware page-table walker that reads PTEs through the tile's bus (8-byte
// uncached reads, so it always sees the stores the cores have made). Data
// misses walk before fetch misses (the data access is at the ROB head).
//
// Permissions are checked on every access from the cached PTE bits and the
// current privilege, SUM and MXR, so changing those needs no TLB flush.
// A and D are not updated by hardware (Svade): an access to a page whose A
// bit is clear, or a store to a page whose D bit is clear, is a page fault,
// and the OS sets the bit. SFENCE.VMA flushes both TLBs (no ASIDs).
//
// A walk that faults is remembered for its page until the pipeline flushes,
// so a stalled requester sees the fault without walking again.
module mmu #(
    parameter int unsigned ITLB = 16,
    parameter int unsigned DTLB = 16
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic [1:0]  priv_i,      // fetch privilege
    input  logic [1:0]  dpriv_i,     // data privilege (MPRV applied)
    input  logic [63:0] satp_i,
    input  logic        sum_i,
    input  logic        mxr_i,
    input  logic        sfence_i,
    input  logic        flush_i,     // pipeline flush
    // instruction side
    input  logic [63:0] i_va_i,
    output logic [63:0] i_pa_o,
    output logic        i_ok_o,      // i_pa_o is valid and allowed
    output logic        i_fault_o,
    // data side
    input  logic        d_req_i,
    input  logic        d_write_i,   // store, SC or AMO
    input  logic [63:0] d_va_i,
    output logic [63:0] d_pa_o,
    output logic        d_ok_o,
    output logic        d_fault_o,
    // page-table walker bus: 8-byte reads, held until granted
    output logic        w_req_o,
    output logic [63:0] w_addr_o,
    input  logic        w_gnt_i,
    input  logic [63:0] w_rdata_i
);
    typedef struct packed {
        logic        v;
        logic [26:0] vpn;
        logic [1:0]  lvl;     // 0: 4 KB, 1: 2 MB, 2: 1 GB
        logic [43:0] ppn;
        logic        r, w, x, u, a, d;
    } tlbe_t;

    localparam logic [1:0] PRV_U = 2'd0, PRV_M = 2'd3;

    wire sv39 = satp_i[63:60] == 4'd8;

    /* verilator lint_off UNUSEDSIGNAL */   // each helper uses part of an entry / address
    function automatic logic vmatch(input tlbe_t e, input logic [26:0] vpn);
        case (e.lvl)
            2'd2:    return e.v && e.vpn[26:18] == vpn[26:18];
            2'd1:    return e.v && e.vpn[26:9]  == vpn[26:9];
            default: return e.v && e.vpn        == vpn;
        endcase
    endfunction

    function automatic logic [63:0] pa_of(input tlbe_t e, input logic [63:0] va);
        case (e.lvl)
            2'd2:    return {8'd0, e.ppn[43:18], va[29:0]};
            2'd1:    return {8'd0, e.ppn[43:9],  va[20:0]};
            default: return {8'd0, e.ppn,        va[11:0]};
        endcase
    endfunction

    function automatic logic canonical(input logic [63:0] va);
        return va[63:39] == {25{va[38]}};
    endfunction
    /* verilator lint_on UNUSEDSIGNAL */

    tlbe_t itlb [ITLB];
    tlbe_t dtlb [DTLB];
    logic [$clog2(ITLB)-1:0] irr;
    logic [$clog2(DTLB)-1:0] drr;

    // remembered walk faults
    logic        if_v, df_v;
    logic [26:0] if_vpn, df_vpn;

    // ---------------- instruction side ----------------
    wire         i_tr   = sv39 && priv_i != PRV_M;
    wire  [26:0] i_vpn  = i_va_i[38:12];
    logic        i_hit, i_miss;
    tlbe_t       i_e;
    always_comb begin
        i_hit = 1'b0;
        i_e   = '0;
        for (int k = 0; k < int'(ITLB); k++)
            if (vmatch(itlb[k], i_vpn)) begin i_hit = 1'b1; i_e = itlb[k]; end
        i_pa_o    = i_va_i;
        i_ok_o    = 1'b1;
        i_fault_o = 1'b0;
        i_miss    = 1'b0;
        if (i_tr) begin
            i_ok_o = 1'b0;
            if (!canonical(i_va_i) || (if_v && if_vpn == i_vpn)) i_fault_o = 1'b1;
            else if (i_hit) begin
                if (i_e.x && i_e.a && (priv_i == PRV_U ? i_e.u : !i_e.u)) begin
                    i_ok_o = 1'b1;
                    i_pa_o = pa_of(i_e, i_va_i);
                end else i_fault_o = 1'b1;
            end else i_miss = 1'b1;
        end
    end

    // ---------------- data side ----------------
    wire         d_tr   = sv39 && dpriv_i != PRV_M;
    wire  [26:0] d_vpn  = d_va_i[38:12];
    logic        d_hit, d_miss;
    tlbe_t       d_e;
    always_comb begin
        d_hit = 1'b0;
        d_e   = '0;
        for (int k = 0; k < int'(DTLB); k++)
            if (vmatch(dtlb[k], d_vpn)) begin d_hit = 1'b1; d_e = dtlb[k]; end
        d_pa_o    = d_va_i;
        d_ok_o    = 1'b1;
        d_fault_o = 1'b0;
        d_miss    = 1'b0;
        if (d_tr && d_req_i) begin
            d_ok_o = 1'b0;
            if (!canonical(d_va_i) || (df_v && df_vpn == d_vpn)) d_fault_o = 1'b1;
            else if (d_hit) begin
                if ((d_write_i ? (d_e.w && d_e.d) : (d_e.r || (mxr_i && d_e.x))) && d_e.a &&
                    (dpriv_i == PRV_U ? d_e.u : (!d_e.u || sum_i))) begin
                    d_ok_o = 1'b1;
                    d_pa_o = pa_of(d_e, d_va_i);
                end else d_fault_o = 1'b1;
            end else d_miss = 1'b1;
        end
    end

    // ---------------- page-table walker ----------------
    typedef enum logic [1:0] { W_IDLE, W_REQ } wst_e;
    wst_e        wst;
    logic        w_for_d;     // walking for the data side
    logic        w_kill;      // an SFENCE.VMA came during the walk: discard it
    logic [26:0] w_vpn;
    logic [1:0]  w_lvl;
    logic [55:0] w_base;      // page-table page

    logic [8:0] w_idx;
    always_comb
        case (w_lvl)
            2'd2:    w_idx = w_vpn[26:18];
            2'd1:    w_idx = w_vpn[17:9];
            default: w_idx = w_vpn[8:0];
        endcase
    assign w_req_o  = wst == W_REQ;
    assign w_addr_o = {8'd0, w_base + {44'd0, w_idx, 3'b000}};

    wire [63:0] pte   = w_rdata_i;
    wire        p_v   = pte[0], p_r = pte[1], p_w = pte[2], p_x = pte[3];
    wire [43:0] p_ppn = pte[53:10];
    wire        p_bad = !p_v || (!p_r && p_w) || pte[63:54] != 10'd0;
    wire        p_leaf = p_r || p_x;
    wire        p_misal = (w_lvl == 2'd2 && p_ppn[17:0] != 18'd0) || (w_lvl == 2'd1 && p_ppn[8:0] != 9'd0);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wst     <= W_IDLE;
            w_for_d <= 1'b0;
            w_kill  <= 1'b0;
            w_vpn   <= '0;
            w_lvl   <= '0;
            w_base  <= '0;
            irr     <= '0;
            drr     <= '0;
            if_v    <= 1'b0;
            df_v    <= 1'b0;
            if_vpn  <= '0;
            df_vpn  <= '0;
            for (int k = 0; k < int'(ITLB); k++) itlb[k] <= '0;
            for (int k = 0; k < int'(DTLB); k++) dtlb[k] <= '0;
        end else begin
            if (flush_i || sfence_i) begin
                if_v <= 1'b0;
                df_v <= 1'b0;
            end
            if (sfence_i) begin
                for (int k = 0; k < int'(ITLB); k++) itlb[k].v <= 1'b0;
                for (int k = 0; k < int'(DTLB); k++) dtlb[k].v <= 1'b0;
                if (wst != W_IDLE) w_kill <= 1'b1;
            end
            case (wst)
                W_IDLE: if (!sfence_i && (d_miss || i_miss)) begin
                    w_for_d <= d_miss;
                    w_vpn   <= d_miss ? d_vpn : i_vpn;
                    w_lvl   <= 2'd2;
                    w_base  <= {satp_i[43:0], 12'd0};
                    w_kill  <= 1'b0;
                    wst     <= W_REQ;
                end
                W_REQ: if (w_gnt_i) begin
                    if (p_bad || (p_leaf && p_misal) || (!p_leaf && w_lvl == 2'd0)) begin
                        // page fault
                        wst <= W_IDLE;
                        if (!w_kill && !sfence_i) begin
                            if (w_for_d) begin df_v <= 1'b1; df_vpn <= w_vpn; end
                            else         begin if_v <= 1'b1; if_vpn <= w_vpn; end
                        end
                    end else if (p_leaf) begin
                        tlbe_t n;
                        n.v   = 1'b1;
                        n.vpn = w_vpn;
                        n.lvl = w_lvl;
                        n.ppn = p_ppn;
                        n.r   = pte[1]; n.w = pte[2]; n.x = pte[3]; n.u = pte[4]; n.a = pte[6]; n.d = pte[7];
                        wst <= W_IDLE;
                        if (!w_kill && !sfence_i) begin
                            if (w_for_d) begin dtlb[drr] <= n; drr <= drr + 1'b1; end
                            else         begin itlb[irr] <= n; irr <= irr + 1'b1; end
                        end
                    end else begin
                        w_base <= {p_ppn, 12'd0};
                        w_lvl  <= w_lvl - 2'd1;
                    end
                end
                default: wst <= W_IDLE;
            endcase
        end
    end

    wire unused_ok = &{1'b0, satp_i[59:44], pte[9:8], pte[5]};
endmodule : mmu
