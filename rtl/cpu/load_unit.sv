// Out-of-order loads.
//
// A load is performed as soon as its address is known, up to two per cycle,
// and its value goes to the instructions that wait for it, long before the
// load retires. Stores, atomics and device accesses are still performed in
// program order at the ROB head. Two things can go wrong with a load that is
// done early, and both look the same here: somebody writes its bytes before
// it retires.
//   * an older store of this core, whose address was not known in time
//   * another core or a DMA engine; the load would then seem to have been
//     performed before older loads that saw later writes
// Every write that is performed anywhere on the die passes on the snoop lanes
// (the core's own too), so each finished load is compared with them until it
// retires. If its bytes were written it is stale: the ROB performs it again
// at the head, and if the value is another one, everything younger starts over.
// So each load has, when it retires, the value it would have got there: the
// order of memory accesses is the one of a core that does them one by one, and
// fences need nothing extra.
//
// The rest is about being right the first time:
//   store queue    every store and atomic between dispatch and retirement, in
//                  program order. A load waits while an older one with a known
//                  address overlaps it
//   wait table     loads (by pc) that were wrong before also wait for older
//                  stores whose address is not known. Cleared now and then
// There is no store-to-load forwarding: a load that needs a store's data reads
// it after the store has been performed.
//
// A load the unit cannot do (not in RAM, misaligned, a page or PMP fault, no
// free entry) is left to the ROB head, and so is one that reaches the head
// before it is done. Losing an entry is therefore never wrong, only slower.
//
// Path of a load: address (ALU pipe) - translate, look at the store queue -
// L1D - registers. On an L1D miss its line is asked for in the L2, once for
// all loads that want it.
/* verilator lint_off UNUSEDSIGNAL */      // fields of uops, address bits
module load_unit
    import riscv_mclass_pkg::*;
#(
    parameter logic [63:0] RAM_BASE  = 64'h8000_0000,
    parameter logic [63:0] RAM_BYTES = 64'h0080_0000,
    parameter int unsigned SNOOP_K   = 1,
    parameter int unsigned WAIT_N    = 1024               // entries of the wait table
)(
    input  logic                     clk,
    input  logic                     rst_n,
    input  logic                     flush_i,
    // dispatch, in program order
    input  logic [DECODE_WIDTH-1:0]  disp_valid_i,
    input  decoded_uop_t             disp_uop_i  [DECODE_WIDTH],
    input  logic [ROB_IDX_BITS-1:0]  disp_rob_i  [DECODE_WIDTH],
    output logic                     sq_ok_o,             // room for a whole dispatch group
    // addresses, from the ALU pipes
    input  logic [NUM_ALU-1:0]       agu_valid_i,
    input  decoded_uop_t             agu_uop_i   [NUM_ALU],
    input  logic [ROB_IDX_BITS-1:0]  agu_rob_i   [NUM_ALU],
    input  logic [PHYS_REG_BITS-1:0] agu_prd_i   [NUM_ALU],
    input  alu_wb_t                  agu_wb_i    [NUM_ALU],
    output logic [NUM_ALU-1:0]       agu_lost_o,          // a load that found no entry
    // loads that are done: to the registers and the ROB
    output logic [1:0]               ld_v_o,
    output logic [1:0]               ld_wr_o,             // writes an integer register
    output logic [1:0][ROB_IDX_BITS-1:0]  ld_rob_o,
    output logic [1:0][LQ_BITS-1:0]       ld_lq_o,
    output logic [1:0][PHYS_REG_BITS-1:0] ld_prd_o,
    output logic [1:0][XLEN-1:0]          ld_data_o,
    output logic [LQ_ENTRIES-1:0]           stale_o,
    output logic [LQ_ENTRIES-1:0][XLEN-1:0] value_o,
    // retirement
    input  logic                     hd_take_i,           // the ROB performs the load at its head itself
    input  logic [ROB_IDX_BITS-1:0]  hd_rob_i,
    input  logic [LQ_ENTRIES-1:0]    free_i,              // these retired
    input  logic                     st_pop_i,            // the oldest store or atomic retired
    input  logic                     wrong_i,             // a load had to be corrected
    input  logic [XLEN-1:0]          wrong_pc_i,
    // translation and protection
    input  logic                     xl_i,
    input  logic [1:0]               ep_i,
    input  logic                     sum_i,
    input  logic                     mxr_i,
    input  logic                     tlb_fill_i,
    output logic [1:0]               tlb_req_o,
    output logic [1:0][63:0]         tlb_va_o,
    input  logic [1:0]               tlb_hit_i,
    input  logic [1:0][43:0]         tlb_ppn_i,
    input  logic [1:0][7:0]          tlb_perm_i,
    input  logic [127:0]             pmp_cfg_i,
    input  logic [16*54-1:0]         pmp_addr_i,
    // L1D lookups, answered in the same cycle
    output logic [1:0][63:0]         l1_pa_o,
    input  logic [1:0]               l1_hit_i,
    input  logic [1:0][63:0]         l1_data_i,
    // lines from the L2: ask (held until taken); answers by address: 0 an L2 hit,
    // 1 from the crossbar. An answer that is not ok may be old: ask again
    output logic                     e_req_o,
    output logic [63:0]              e_addr_o,
    input  logic                     e_take_i,
    input  logic                     e_nack_i,
    input  logic [63:0]              e_nack_addr_i,
    input  logic [1:0]               ans_v_i,
    input  logic [1:0]               ans_ok_i,
    input  logic [1:0][63:0]         ans_addr_i,
    input  logic [1:0][511:0]        ans_line_i,
    // every write performed on the die
    input  logic [SNOOP_K-1:0]       snoop_valid_i,
    input  logic [SNOOP_K-1:0][63:0] snoop_addr_i,
    input  logic [SNOOP_K-1:0][7:0]  snoop_wmask_i,
    input  logic                     inval_valid_i,
    input  logic [63:0]              inval_addr_i
);
    localparam int unsigned SQB = $clog2(SQ_ENTRIES);

    function automatic logic is_st(input decoded_uop_t u);        // writes memory
        return u.cls == C_STORE || (u.cls == C_AMO && u.inst[31:27] != AMO_LR);
    endfunction
    function automatic logic [7:0] bytes(input logic [1:0] size, input logic [2:0] a);
        case (size)
            2'd0:    return 8'h01 << a;
            2'd1:    return 8'h03 << a;
            2'd2:    return 8'h0F << a;
            default: return 8'hFF;
        endcase
    endfunction
    function automatic logic [XLEN-1:0] value(input logic [2:0] f3, input logic [2:0] a, input logic [63:0] dw);
        logic [XLEN-1:0] raw;
        raw = dw >> {a, 3'b000};
        case (f3)
            3'b000:  return {{56{raw[7]}},  raw[7:0]};
            3'b001:  return {{48{raw[15]}}, raw[15:0]};
            3'b010:  return {{32{raw[31]}}, raw[31:0]};
            3'b100:  return {56'd0, raw[7:0]};
            3'b101:  return {48'd0, raw[15:0]};
            3'b110:  return {32'd0, raw[31:0]};
            default: return raw;
        endcase
    endfunction

    // ================ store queue ================
    logic [SQB:0]                 sq_h, sq_t;             // one bit more than an index
    logic [SQ_ENTRIES-1:0]        sq_known, sq_amo;
    logic [SQ_ENTRIES-1:0][60:0]  sq_dw;                  // virtual doubleword address
    logic [SQ_ENTRIES-1:0][7:0]   sq_mask;
    logic [SQB:0]                 mark [ROB_ENTRIES];     // the queue's tail when the uop was dispatched:
    logic [SQB:0]                 mark_n [DECODE_WIDTH];  // for a store, its own entry
    logic [SQB:0]                 sq_tn;
    wire  [SQB:0]                 sq_n = sq_t - sq_h;
    assign sq_ok_o = 32'(sq_n) + DECODE_WIDTH <= SQ_ENTRIES;
    always_comb begin
        sq_tn = sq_t;
        for (int i = 0; i < int'(DECODE_WIDTH); i++) begin
            mark_n[i] = sq_tn;
            if (disp_valid_i[i] && is_st(disp_uop_i[i])) sq_tn = sq_tn + 1'b1;
        end
    end
    logic st_agu;                                         // some store's address became known
    always_comb begin
        st_agu = 1'b0;
        for (int p = 0; p < int'(NUM_ALU); p++) if (agu_valid_i[p] && is_st(agu_uop_i[p])) st_agu = 1'b1;
    end
    always_ff @(posedge clk) begin
        for (int i = 0; i < int'(DECODE_WIDTH); i++)
            if (disp_valid_i[i]) mark[disp_rob_i[i]] <= mark_n[i];
        for (int p = 0; p < int'(NUM_ALU); p++)
            if (agu_valid_i[p] && is_st(agu_uop_i[p])) begin
                sq_dw[SQB'(mark[agu_rob_i[p]])]   <= agu_wb_i[p].result[63:3];
                sq_mask[SQB'(mark[agu_rob_i[p]])] <= bytes(agu_uop_i[p].funct3[1:0], agu_wb_i[p].result[2:0]);
                sq_amo[SQB'(mark[agu_rob_i[p]])]  <= agu_uop_i[p].cls == C_AMO;
            end
    end
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)       begin sq_h <= '0; sq_t <= '0; sq_known <= '0; end
        else if (flush_i) begin sq_h <= '0; sq_t <= '0; sq_known <= '0; end
        else begin
            sq_t <= sq_tn;
            if (st_pop_i) begin
                sq_h <= sq_h + 1'b1;
                sq_known[sq_h[SQB-1:0]] <= 1'b0;
            end
            for (int p = 0; p < int'(NUM_ALU); p++)
                if (agu_valid_i[p] && is_st(agu_uop_i[p])) sq_known[SQB'(mark[agu_rob_i[p]])] <= 1'b1;
        end

    // ================ wait table ================
    localparam int unsigned WTB = $clog2(WAIT_N);
    logic [WAIT_N-1:0] wait_t;
    logic [17:0]       wait_age;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) begin wait_t <= '0; wait_age <= '0; end
        else begin
            wait_age <= wait_age + 18'd1;
            if (&wait_age) wait_t <= '0;
            if (wrong_i)   wait_t[wrong_pc_i[1 +: WTB]] <= 1'b1;
        end

    // ================ load queue ================
    typedef enum logic [2:0] {
        L_NEW,                                            // address known: translate, check older stores
        L_READ,                                           // look in the L1D
        L_MISS,                                           // the line must be asked for
        L_SENT,                                           // it was
        L_GOT,                                            // value here, not handed out yet
        L_DONE                                            // handed out; watched until it retires
    } lst_e;
    logic [LQ_ENTRIES-1:0] lv, blk, lfp, lrd, lwait;      // in use; waits for a store or the TLB; FP; writes rd; in the wait table
    lst_e [LQ_ENTRIES-1:0] ls;
    logic [63:0]           la    [LQ_ENTRIES];            // virtual, then physical address
    logic [2:0]            lf3   [LQ_ENTRIES];
    logic [ROB_IDX_BITS-1:0]  lrob [LQ_ENTRIES];
    logic [PHYS_REG_BITS-1:0] lprd [LQ_ENTRIES];
    logic [SQB:0]          lmark [LQ_ENTRIES];

    // ---------------- new loads ----------------
    logic [NUM_ALU-1:0]              put;
    logic [NUM_ALU-1:0][LQ_BITS-1:0] put_i;
    always_comb begin
        logic [LQ_ENTRIES-1:0] used;
        used       = lv;
        put        = '0;
        put_i      = '0;
        agu_lost_o = '0;
        for (int p = 0; p < int'(NUM_ALU); p++)
            if (agu_valid_i[p] && agu_uop_i[p].cls == C_LOAD &&
                (agu_wb_i[p].result[2:0] & ((3'd1 << agu_uop_i[p].funct3[1:0]) - 3'd1)) == '0) begin
                for (int e = int'(LQ_ENTRIES) - 1; e >= 0; e--)
                    if (!used[e]) begin put[p] = 1'b1; put_i[p] = LQ_BITS'(e); end
                if (put[p]) used[put_i[p]] = 1'b1;
                else        agu_lost_o[p]  = 1'b1;
            end
    end

    // ---------------- step 1: two loads are translated and compared with older stores ----------------
    logic [1:0]              t_v, t_ok, t_blk;
    logic [1:0][LQ_BITS-1:0] t_i;
    logic [1:0][63:0]        t_pa;
    logic [1:0]              t_pmp;
    always_comb begin
        t_v = '0;
        t_i = '0;
        for (int e = int'(LQ_ENTRIES) - 1; e >= 0; e--)
            if (lv[e] && ls[e] == L_NEW && !blk[e]) begin
                t_v[1] = t_v[0]; t_i[1] = t_i[0];
                t_v[0] = 1'b1;   t_i[0] = LQ_BITS'(e);
            end
        for (int n = 0; n < 2; n++) tlb_va_o[n] = la[t_i[n]];
        tlb_req_o = xl_i ? t_v : '0;
    end
    always_comb
        for (int n = 0; n < 2; n++) t_pa[n] = xl_i ? {8'd0, tlb_ppn_i[n], la[t_i[n]][11:0]} : la[t_i[n]];
    for (genvar n = 0; n < 2; n++) begin : gen_pmp
        pmp_check u_pmp (
            .cfg_i(pmp_cfg_i), .addr_i(pmp_addr_i), .pa_i(t_pa[n]), .len_i(13'd1 << lf3[t_i[n]][1:0]),
            .priv_i(ep_i), .acc_i(ACC_LOAD), .ok_o(t_pmp[n])
        );
    end
    always_comb
        for (int n = 0; n < 2; n++) begin
            logic [63:0]  va;
            logic [7:0]   m;
            logic [SQB:0] older;
            va       = la[t_i[n]];
            m        = bytes(lf3[t_i[n]][1:0], va[2:0]);
            older    = lmark[t_i[n]] - sq_h;
            t_blk[n] = xl_i && va[63:39] == {25{va[38]}} && !tlb_hit_i[n];
            if (t_v[n] && older != '0) for (int k = 0; k < int'(SQ_ENTRIES); k++)
                if ({1'b0, SQB'(k) - sq_h[SQB-1:0]} < older) begin
                    if (!sq_known[k])   begin if (lwait[t_i[n]]) t_blk[n] = 1'b1; end
                    else if (sq_amo[k]) begin if (sq_dw[k][60:3] == va[63:6]) t_blk[n] = 1'b1; end
                    else if (sq_dw[k] == va[63:3] && (sq_mask[k] & m) != '0) t_blk[n] = 1'b1;
                end
            t_ok[n] = t_pmp[n] && t_pa[n] >= RAM_BASE && t_pa[n] < RAM_BASE + RAM_BYTES &&
                      (!xl_i || (va[63:39] == {25{va[38]}} && pte_allows(tlb_perm_i[n], ACC_LOAD, ep_i, sum_i, mxr_i)));
        end

    // ---------------- step 2: two loads get their value, from the L1D or a line that came ----------------
    logic [1:0]              a_v;
    logic [1:0][LQ_BITS-1:0] a_i;
    logic [LQ_ENTRIES-1:0]   killed;                      // the ROB head takes this load over
    always_comb begin
        killed = '0;
        if (hd_take_i)
            for (int e = 0; e < int'(LQ_ENTRIES); e++) killed[e] = lv[e] && lrob[e] == hd_rob_i;
        a_v = '0;
        a_i = '0;
        for (int e = int'(LQ_ENTRIES) - 1; e >= 0; e--)
            if (lv[e] && !killed[e] && (ls[e] == L_READ || ls[e] == L_GOT)) begin
                a_v[1] = a_v[0]; a_i[1] = a_i[0];
                a_v[0] = 1'b1;   a_i[0] = LQ_BITS'(e);
            end
        for (int n = 0; n < 2; n++) l1_pa_o[n] = la[a_i[n]];
    end
    always_comb
        for (int n = 0; n < 2; n++) begin
            logic got;
            got          = ls[a_i[n]] == L_GOT;
            ld_v_o[n]    = a_v[n] && (got || l1_hit_i[n]);
            ld_wr_o[n]   = ld_v_o[n] && lrd[a_i[n]];
            ld_rob_o[n]  = lrob[a_i[n]];
            ld_lq_o[n]   = a_i[n];
            ld_prd_o[n]  = lprd[a_i[n]];
            ld_data_o[n] = got ? value_o[a_i[n]] : value(lf3[a_i[n]], la[a_i[n]][2:0], l1_data_i[n]);
        end

    // ---------------- lines ----------------
    always_comb begin
        e_req_o  = 1'b0;
        e_addr_o = RAM_BASE;
        for (int e = int'(LQ_ENTRIES) - 1; e >= 0; e--)
            if (lv[e] && ls[e] == L_MISS) begin e_req_o = 1'b1; e_addr_o = {la[e][63:6], 6'd0}; end
    end

    // ---------------- writes that hit a load's bytes ----------------
    logic [LQ_ENTRIES-1:0] struck;
    always_comb begin
        struck = '0;
        if (inval_valid_i)
            for (int e = 0; e < int'(LQ_ENTRIES); e++)
                if (inval_addr_i[63:6] == la[e][63:6]) struck[e] = 1'b1;
        for (int k = 0; k < int'(SNOOP_K); k++)
            if (snoop_valid_i[k])
                for (int e = 0; e < int'(LQ_ENTRIES); e++)
                    if (snoop_addr_i[k][63:3] == la[e][63:3] &&
                        (snoop_wmask_i[k] & bytes(lf3[e][1:0], la[e][2:0])) != '0) struck[e] = 1'b1;
    end

    // ---------------- state ----------------
    always_ff @(posedge clk) begin
        for (int p = 0; p < int'(NUM_ALU); p++)
            if (put[p]) begin
                la[put_i[p]]    <= agu_wb_i[p].result;
                lf3[put_i[p]]   <= agu_uop_i[p].funct3;
                lrob[put_i[p]]  <= agu_rob_i[p];
                lprd[put_i[p]]  <= agu_prd_i[p];
                lfp[put_i[p]]   <= agu_uop_i[p].is_fp;
                lrd[put_i[p]]   <= agu_uop_i[p].uses_rd && !agu_uop_i[p].is_fp;
                lwait[put_i[p]] <= wait_t[agu_uop_i[p].pc[1 +: WTB]];
                lmark[put_i[p]] <= mark[agu_rob_i[p]];
            end
        for (int n = 0; n < 2; n++)
            if (t_v[n] && t_ok[n] && !t_blk[n]) la[t_i[n]] <= t_pa[n];
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            lv <= '0; blk <= '0; stale_o <= '0; value_o <= '0;
            ls <= '0;
        end else begin
            if (st_pop_i || st_agu || tlb_fill_i) blk <= '0;
            for (int n = 0; n < 2; n++)
                if (t_v[n]) begin
                    if (t_blk[n])      blk[t_i[n]] <= !(st_pop_i || st_agu || tlb_fill_i);
                    else if (t_ok[n])  ls[t_i[n]]  <= L_READ;
                end
            if (e_take_i)
                for (int e = 0; e < int'(LQ_ENTRIES); e++)
                    if (lv[e] && ls[e] == L_MISS && la[e][63:6] == e_addr_o[63:6]) ls[e] <= L_SENT;
            if (e_nack_i)
                for (int e = 0; e < int'(LQ_ENTRIES); e++)
                    if (lv[e] && ls[e] == L_SENT && la[e][63:6] == e_nack_addr_i[63:6]) ls[e] <= L_MISS;
            for (int a = 0; a < 2; a++)
                if (ans_v_i[a])
                    for (int e = 0; e < int'(LQ_ENTRIES); e++)
                        if (lv[e] && (ls[e] == L_MISS || ls[e] == L_SENT) && la[e][63:6] == ans_addr_i[a][63:6]) begin
                            // an ok line is what memory holds in this cycle
                            ls[e] <= ans_ok_i[a] ? L_GOT : L_MISS;
                            if (ans_ok_i[a])
                                value_o[e] <= value(lf3[e], la[e][2:0], ans_line_i[a][64 * 32'(la[e][5:3]) +: 64]);
                        end
            if (struck != '0)
                for (int e = 0; e < int'(LQ_ENTRIES); e++)
                    if (lv[e] && struck[e]) begin
                        if (ls[e] == L_GOT)  ls[e]      <= L_READ;          // not used yet: read again
                        if (ls[e] == L_DONE) stale_o[e] <= 1'b1;
                    end
            for (int n = 0; n < 2; n++)
                if (ld_v_o[n]) begin
                    ls[a_i[n]]      <= L_DONE;
                    value_o[a_i[n]] <= ld_data_o[n];
                    stale_o[a_i[n]] <= struck[a_i[n]];
                end else if (a_v[n]) ls[a_i[n]] <= L_MISS;
            lv <= lv & ~killed & ~free_i;
            for (int n = 0; n < 2; n++)
                if (t_v[n] && !t_blk[n] && !t_ok[n]) lv[t_i[n]] <= 1'b0;      // the ROB head's business
            for (int p = 0; p < int'(NUM_ALU); p++)
                if (put[p]) begin
                    lv[put_i[p]]  <= 1'b1;
                    blk[put_i[p]] <= 1'b0;
                    ls[put_i[p]]  <= L_NEW;
                end
            if (flush_i) begin lv <= '0; blk <= '0; end
        end
    end
endmodule : load_unit
/* verilator lint_on UNUSEDSIGNAL */
