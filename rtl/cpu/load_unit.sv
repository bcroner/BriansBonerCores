// Out-of-order loads, store-to-load forwarding and the store buffer.
//
// LOADS. A load is performed as soon as its address is known, up to two per
// cycle, and its value goes to the instructions that wait for it, long before
// the load retires. Two things can go wrong:
//   * somebody else (a core, an atomic, a DMA engine) writes its bytes before it
//     retires; the load would then seem to have been performed before older
//     loads that saw later writes. The directory (cpu_xbar.sv) tells this core
//     to drop a line it may hold when somebody else writes it, and finished
//     loads are compared with those lines until they retire
//   * an older store of this core turns out to write its bytes, when that
//     store's address becomes known. Finished loads are compared with it then
// Either way the load is stale: the ROB performs it again at the head, and if
// the value is another one, everything younger starts over.
//
// STORES are translated and checked when their address is known, up to two per
// cycle. They retire in groups, without waiting for memory, and keep their place
// in the store queue until they are performed: the retired part of the queue is
// the store buffer. It is emptied in program order, one write per cycle;
// neighbours that write the same doubleword go as one.
//
// FORWARDING. A load looks at all older stores in the queue, retired or not. If
// the youngest that overlaps it has all its bytes, they are taken from there; if
// it has only some, the load waits until it has been performed.
//
// Memory order as others see it: loads in order, stores in order, and only a load
// may pass an older store (to other bytes) that waits in the buffer. That is total
// store order, stricter than RVWMO asks for. FENCE with W before and R after,
// atomics, device accesses, page-table walks, FENCE.I and SFENCE.VMA wait until
// the buffer is empty.
//
// The wait table is about being right the first time: a load (by pc) that once
// went ahead of a store it needed waits for the store that is as many stores
// back as that one was. Cleared now and then.
//
// A load the unit cannot do (not in RAM, misaligned, a page or PMP fault) is
// left to the ROB head, and so is one that reaches the head, with the store
// buffer empty, before it is done. Losing an entry is never wrong, only slower.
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
    parameter int unsigned INV_K     = 1,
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
    input  logic                     st_pop_i,            // the ROB performed the oldest store or atomic itself
    // stores that retire into the buffer
    output logic [DECODE_WIDTH-1:0]  st_rdy_o,            // the k-th oldest store not retired may
    input  logic [$clog2(DECODE_WIDTH+1)-1:0] st_ret_i,   // so many do
    input  logic [$clog2(DECODE_WIDTH+1)-1:0] ld_ret_i,   // loads that retire
    input  logic                     st_fp_i,             // one of them, st_fp_k_i, gets its data now
    input  logic [$clog2(DECODE_WIDTH+1)-1:0] st_fp_k_i,
    input  logic [63:0]              st_fp_data_i,
    output logic                     sb_empty_o,          // every store that retired was performed
    // and are performed from there, in order
    output logic                     sb_req_o,
    output logic [63:0]              sb_addr_o,           // a doubleword
    output logic [63:0]              sb_data_o,
    output logic [7:0]               sb_mask_o,
    input  logic                     sb_gnt_i,
    // the write after it, into a line the L2 holds as its owner; only granted with sb_gnt_i
    output logic                     sb2_req_o,
    output logic [63:0]              sb2_addr_o,
    output logic [63:0]              sb2_data_o,
    output logic [7:0]               sb2_mask_o,
    input  logic                     sb2_gnt_i,
    // a line that a store will write: its address has just become known
    output logic                     own_req_o,
    output logic [63:0]              own_addr_o,
    // translation and protection
    input  logic                     xl_i,
    input  logic [1:0]               ep_i,
    input  logic                     sum_i,
    input  logic                     mxr_i,
    input  logic                     tlb_fill_i,
    output logic [3:0]               tlb_req_o,           // 0, 1: loads; 2, 3: stores
    output logic [3:0][63:0]         tlb_va_o,
    input  logic [3:0]               tlb_hit_i,
    input  logic [3:0][43:0]         tlb_ppn_i,
    input  logic [3:0][7:0]          tlb_perm_i,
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
    // this core's own stores as they are performed; lines that somebody else writes
    input  logic [SNOOP_K-1:0]       snoop_valid_i,
    input  logic [SNOOP_K-1:0][63:0] snoop_addr_i,
    input  logic [SNOOP_K-1:0][7:0]  snoop_wmask_i,
    input  logic [INV_K-1:0]         inval_valid_i,
    input  logic [INV_K-1:0][63:0]   inval_addr_i,
    input  logic                     sb_held_i            // the L1D holds the line the store buffer writes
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

    // ================ store queue and store buffer ================
    // One ring. From the oldest entry on:
    //   sq_h .. sq_c   retired, to be performed: the store buffer
    //   sq_c .. sq_t   dispatched, not retired; a flush drops these
    // Atomics and device stores are performed by the ROB, when the buffer is empty,
    // and only pass through.
    logic [SQB:0]                 sq_h, sq_c, sq_t;       // one bit more than an index
    logic [SQ_ENTRIES-1:0]        sq_known, sq_amo;       // address known; an atomic
    logic [SQ_ENTRIES-1:0]        sq_mis;                 // misaligned: a trap at the head
    logic [SQ_ENTRIES-1:0]        sq_pv, sq_rdy, sq_dv;   // physical address known, loads told, data here
    logic [SQ_ENTRIES-1:0]        sq_blk;                 // waits for the TLB
    logic [SQ_ENTRIES-1:0][63:0]  sq_va;
    logic [SQ_ENTRIES-1:0][60:0]  sq_pa;                  // doubleword
    logic [SQ_ENTRIES-1:0][7:0]   sq_mask;
    logic [63:0]                  sq_data [SQ_ENTRIES];   // in its byte lanes
    logic [1:0]                   sq_size [SQ_ENTRIES];
    logic [SQB:0]                 mark [ROB_ENTRIES];     // the queue's tail when the uop was dispatched:
    logic [SQB:0]                 mark_n [DECODE_WIDTH];  // for a store, its own entry
    logic [SQB:0]                 sq_tn, sq_cn, sq_hn;
    wire  [SQB:0]                 sq_n = sq_t - sq_h;
    wire  [SQB:0]                 sq_w = sq_t - sq_c;
    // Loads between dispatch and retirement: no more than there are entries, so that
    // none has to be done at the ROB head, where it would wait for the store buffer.
    logic [LQ_BITS:0]             lds, lds_n;
    always_comb begin
        lds_n = lds - (LQ_BITS+1)'(ld_ret_i);
        for (int i = 0; i < int'(DECODE_WIDTH); i++)
            if (disp_valid_i[i] && disp_uop_i[i].cls == C_LOAD) lds_n = lds_n + 1'b1;
    end
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)       lds <= '0;
        else if (flush_i) lds <= '0;
        else              lds <= lds_n;
    assign sq_ok_o    = 32'(sq_n) + DECODE_WIDTH <= SQ_ENTRIES && 32'(lds) + DECODE_WIDTH <= LQ_ENTRIES;
    assign sb_empty_o = sq_h == sq_c;
    always_comb begin
        sq_tn = sq_t;
        for (int i = 0; i < int'(DECODE_WIDTH); i++) begin
            mark_n[i] = sq_tn;
            if (disp_valid_i[i] && is_st(disp_uop_i[i])) sq_tn = sq_tn + 1'b1;
        end
    end

    // ---------------- the address of a store, before it retires: two per cycle ----------------
    logic [1:0]           p_v, p_ok, p_pmp;
    logic [1:0][SQB-1:0]  p_i;
    logic [1:0][63:0]     p_pa;
    always_comb begin
        logic [SQB-1:0] k;
        k   = '0;
        p_v = '0;
        p_i = '0;
        if ((sq_known & ~(sq_amo | sq_mis | sq_pv | sq_blk)) != '0)
            for (int j = int'(SQ_ENTRIES) - 1; j >= 0; j--) begin
                k = sq_c[SQB-1:0] + SQB'(j);
                if (sq_known[k] && !sq_amo[k] && !sq_mis[k] && !sq_pv[k] && !sq_blk[k]) begin
                    p_v[1] = p_v[0]; p_i[1] = p_i[0];
                    p_v[0] = 1'b1;   p_i[0] = k;
                end
            end
    end
    always_comb
        for (int n = 0; n < 2; n++) p_pa[n] = xl_i ? {8'd0, tlb_ppn_i[2 + n], sq_va[p_i[n]][11:0]} : sq_va[p_i[n]];
    always_comb
        for (int n = 0; n < 2; n++) begin
            logic [63:0] va;
            va      = sq_va[p_i[n]];
            // not ok: a page or access fault, a TLB miss or a device. The ROB head deals
            // with it; whatever it does that could make the store ok fills the TLB
            p_ok[n] = p_v[n] && p_pmp[n] && p_pa[n] >= RAM_BASE && p_pa[n] < RAM_BASE + RAM_BYTES &&
                      (!xl_i || (va[63:39] == {25{va[38]}} && tlb_hit_i[2 + n] &&
                                 pte_allows(tlb_perm_i[2 + n], ACC_STORE, ep_i, sum_i, mxr_i)));
        end
    for (genvar n = 0; n < 2; n++) begin : gen_st_pmp
        pmp_check u_pmp (
            .cfg_i(pmp_cfg_i), .addr_i(pmp_addr_i), .pa_i(p_pa[n]), .len_i(13'd1 << sq_size[p_i[n]]),
            .priv_i(ep_i), .acc_i(ACC_STORE), .ok_o(p_pmp[n])
        );
    end
    assign own_req_o  = p_ok != '0;
    assign own_addr_o = p_ok[0] ? p_pa[0] : p_pa[1];
    // One cycle later the younger loads that went ahead are compared with it
    // ("told" below); only then may the store retire.
    logic [1:0]           told_v;
    logic [1:0][SQB-1:0]  told_i;
    always_comb
        for (int k = 0; k < int'(DECODE_WIDTH); k++)
            st_rdy_o[k] = 32'(k) < 32'(sq_w) && sq_rdy[sq_c[SQB-1:0] + SQB'(k)];

    // ---------------- performing them ----------------
    // Neighbours in the queue that write the same doubleword go together (up to
    // COMB): nobody can tell, and the order of stores stays what it was.
    localparam int unsigned COMB = 8;
    // Two writes are out per cycle, A (sb_*) and the one after it, B (sb2_*), which
    // is only performed together with A.
    logic [3:0]  d_n, d2_n;                               // entries in A and in B
    wire         g_a = sb_req_o && sb_gnt_i;
    wire         g_b = sb2_req_o && sb2_gnt_i;
    wire  [SQB:0]   c_h = sq_h + (g_a ? (SQB+1)'(d_n) : '0) + (g_b ? (SQB+1)'(d2_n) : '0);
    // what stays out: A and B, or B, which becomes A
    wire         k_ab = sb_req_o && !g_a;
    wire         k_b  = g_a && sb2_req_o && !g_b;
    wire  [SQB:0]   c_f = c_h + (k_ab ? (SQB+1)'(d_n) + (sb2_req_o ? (SQB+1)'(d2_n) : '0) : k_b ? (SQB+1)'(d2_n) : '0);
    // the next two writes from the queue
    logic [1:0][3:0]  c_n;
    logic [1:0][63:0] c_data;
    logic [1:0][60:0] c_pa;
    logic [1:0][7:0]  c_mask;
    always_comb begin
        logic           go;
        logic [SQB:0]   p, w;
        logic [SQB-1:0] k;
        p = c_f;
        for (int g = 0; g < 2; g++) begin
            w         = sq_c - p;
            c_n[g]    = '0;
            c_data[g] = '0;
            c_mask[g] = '0;
            c_pa[g]   = sq_pa[p[SQB-1:0]];
            go        = 1'b1;
            for (int j = 0; j < int'(COMB); j++) begin
                k = p[SQB-1:0] + SQB'(j);
                if (32'(j) >= 32'(w) || sq_pa[k] != c_pa[g]) go = 1'b0;
                if (go) begin
                    c_n[g] = c_n[g] + 1'b1;
                    for (int b = 0; b < 8; b++)
                        if (sq_mask[k][b]) begin c_data[g][b*8 +: 8] = sq_data[k][b*8 +: 8]; c_mask[g][b] = 1'b1; end
                end
            end
            p = p + (SQB+1)'(c_n[g]);
        end
    end
    always_comb begin
        sq_hn = c_h  + (SQB+1)'(st_pop_i);
        sq_cn = sq_c + (SQB+1)'(st_ret_i) + (SQB+1)'(st_pop_i);
    end
    wire sq_move = st_pop_i || g_a;                       // entries left the queue

    always_ff @(posedge clk) begin
        for (int i = 0; i < int'(DECODE_WIDTH); i++)
            if (disp_valid_i[i]) mark[disp_rob_i[i]] <= mark_n[i];
        for (int p = 0; p < int'(NUM_ALU); p++)
            if (agu_valid_i[p] && is_st(agu_uop_i[p])) begin
                logic [SQB-1:0] k;
                k = SQB'(mark[agu_rob_i[p]]);
                sq_va[k]   <= agu_wb_i[p].result;
                sq_mask[k] <= bytes(agu_uop_i[p].funct3[1:0], agu_wb_i[p].result[2:0]);
                sq_size[k] <= agu_uop_i[p].funct3[1:0];
                sq_data[k] <= agu_wb_i[p].data << {agu_wb_i[p].result[2:0], 3'b000};
                sq_amo[k]  <= agu_uop_i[p].cls == C_AMO;
                sq_mis[k]  <= (agu_wb_i[p].result[2:0] & ((3'd1 << agu_uop_i[p].funct3[1:0]) - 3'd1)) != '0;
            end
        for (int n = 0; n < 2; n++) if (p_ok[n]) sq_pa[p_i[n]] <= p_pa[n][63:3];
        if (st_fp_i) begin
            logic [SQB-1:0] k;
            k = sq_c[SQB-1:0] + SQB'(st_fp_k_i);
            sq_data[k] <= st_fp_data_i << {sq_va[k][2:0], 3'b000};
        end
        if (k_b) begin
            sb_addr_o <= sb2_addr_o;
            sb_data_o <= sb2_data_o;
            sb_mask_o <= sb2_mask_o;
            d_n       <= d2_n;
        end else if (!k_ab) begin
            sb_addr_o <= {c_pa[0], 3'd0};
            sb_data_o <= c_data[0];
            sb_mask_o <= c_mask[0];
            d_n       <= c_n[0];
        end
        if (!(k_ab && sb2_req_o)) begin
            sb2_addr_o <= {c_pa[k_ab || k_b ? 0 : 1], 3'd0};
            sb2_data_o <= c_data[k_ab || k_b ? 0 : 1];
            sb2_mask_o <= c_mask[k_ab || k_b ? 0 : 1];
            d2_n       <= c_n[k_ab || k_b ? 0 : 1];
        end
    end
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) begin
            sq_h <= '0; sq_c <= '0; sq_t <= '0; sb_req_o <= 1'b0; sb2_req_o <= 1'b0; told_v <= '0; told_i <= '0;
            sq_known <= '0; sq_pv <= '0; sq_rdy <= '0; sq_dv <= '0; sq_blk <= '0;
        end else begin
            sq_h <= sq_hn;
            sq_c <= sq_cn;
            sq_t <= flush_i ? sq_cn : sq_tn;
            if (k_b) sb_req_o <= 1'b1;
            else if (!k_ab) sb_req_o <= c_n[0] != '0;
            if (!(k_ab && sb2_req_o)) sb2_req_o <= c_n[k_ab || k_b ? 0 : 1] != '0;
            if (tlb_fill_i) sq_blk <= '0;
            for (int p = 0; p < int'(NUM_ALU); p++)
                if (agu_valid_i[p] && is_st(agu_uop_i[p])) begin
                    sq_known[SQB'(mark[agu_rob_i[p]])] <= 1'b1;
                    sq_dv[SQB'(mark[agu_rob_i[p]])]    <= !agu_uop_i[p].is_fp;   // FP data: at retirement
                end
            for (int n = 0; n < 2; n++)
                if (p_v[n]) begin
                    if (p_ok[n])          sq_pv[p_i[n]]  <= 1'b1;
                    else if (!tlb_fill_i) sq_blk[p_i[n]] <= 1'b1;
                end
            told_v <= flush_i ? '0 : p_ok;
            told_i <= p_i;
            for (int n = 0; n < 2; n++) if (told_v[n]) sq_rdy[told_i[n]] <= 1'b1;
            if (st_fp_i) sq_dv[sq_c[SQB-1:0] + SQB'(st_fp_k_i)] <= 1'b1;
            // entries outside sq_h .. sq_t hold nothing
            if (sq_move || flush_i) begin
                logic [SQB:0] keep;
                keep = flush_i ? sq_cn - sq_hn : sq_t - sq_hn;
                for (int k = 0; k < int'(SQ_ENTRIES); k++)
                    if ({1'b0, SQB'(k) - sq_hn[SQB-1:0]} >= keep) begin
                        sq_known[k] <= 1'b0; sq_pv[k] <= 1'b0; sq_rdy[k] <= 1'b0; sq_dv[k] <= 1'b0; sq_blk[k] <= 1'b0;
                    end
            end
        end

    // ================ wait table ================
    localparam int unsigned WTB = $clog2(WAIT_N);
    // per entry: valid, and how many stores back the one is that a load once missed
    logic [WAIT_N-1:0] wait_t;
    logic [SQB:0]      wait_d [WAIT_N];
    logic [17:0]       wait_age;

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
    logic [LQ_ENTRIES-1:0] lxl, lfw;                      // la is physical; the value came from store lfi
    logic [SQB:0]          lfi   [LQ_ENTRIES];
    logic [WTB-1:0]        lpc   [LQ_ENTRIES];
    logic [LQ_ENTRIES-1:0] missed;                        // handed out a value before an older store it needed was known:
    logic [LQ_ENTRIES-1:0][SQB:0] ldist;                  // that many stores back
    logic [SQB-1:0]        lwi   [LQ_ENTRIES];            // blk: the store it waits for, if not for the TLB
    logic [SQB-1:0]        lwd   [LQ_ENTRIES];            // lwait: the store the wait table says it needs
    logic [LQ_ENTRIES-1:0] ltl;                           // blk: waits for the TLB
    lst_e [LQ_ENTRIES-1:0] ls;
    logic [63:0]           la    [LQ_ENTRIES];            // virtual, then physical address
    logic [2:0]            lf3   [LQ_ENTRIES];
    logic [ROB_IDX_BITS-1:0]  lrob [LQ_ENTRIES];
    logic [PHYS_REG_BITS-1:0] lprd [LQ_ENTRIES];
    logic [SQB:0]          lmark [LQ_ENTRIES];

    wire                   learn = (free_i & missed) != '0;
    logic [LQ_BITS-1:0]    learn_i;
    logic [LQ_ENTRIES-1:0] early;                         // went ahead of an older store that turns out to overlap
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) begin wait_t <= '0; wait_age <= '0; end
        else begin
            wait_age <= wait_age + 18'd1;
            if (&wait_age) wait_t <= '0;
            // learned when the load retires: what happens on a wrong path says nothing
            if (learn) wait_t[lpc[learn_i]] <= 1'b1;
        end

    always_comb begin                                     // one per cycle is plenty
        learn_i = '0;
        for (int e = 0; e < int'(LQ_ENTRIES); e++) if (free_i[e] && missed[e]) learn_i = LQ_BITS'(e);
    end
    always_ff @(posedge clk) if (learn) wait_d[lpc[learn_i]] <= ldist[learn_i];

    // ---------------- new loads ----------------
    logic [NUM_ALU-1:0]              put;
    logic [NUM_ALU-1:0][LQ_BITS-1:0] put_i;
    always_comb begin
        logic [LQ_ENTRIES-1:0] used;
        used       = lv;
        put        = '0;
        put_i      = '0;
        for (int p = 0; p < int'(NUM_ALU); p++)
            if (agu_valid_i[p] && agu_uop_i[p].cls == C_LOAD &&
                (agu_wb_i[p].result[2:0] & ((3'd1 << agu_uop_i[p].funct3[1:0]) - 3'd1)) == '0) begin
                for (int e = int'(LQ_ENTRIES) - 1; e >= 0; e--)
                    if (!used[e]) begin put[p] = 1'b1; put_i[p] = LQ_BITS'(e); end
                if (put[p]) used[put_i[p]] = 1'b1;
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
        for (int n = 0; n < 2; n++) begin
            tlb_va_o[n]      = la[t_i[n]];
            tlb_va_o[2 + n]  = sq_va[p_i[n]];
            tlb_req_o[n]     = xl_i && t_v[n] && !lxl[t_i[n]];
            tlb_req_o[2 + n] = xl_i && p_v[n];
        end
    end
    logic [1:0] t_xl;                                     // to be translated
    always_comb
        for (int n = 0; n < 2; n++) begin
            t_xl[n] = xl_i && !lxl[t_i[n]];
            t_pa[n] = t_xl[n] ? {8'd0, tlb_ppn_i[n], la[t_i[n]][11:0]} : la[t_i[n]];
        end
    for (genvar n = 0; n < 2; n++) begin : gen_pmp
        pmp_check u_pmp (
            .cfg_i(pmp_cfg_i), .addr_i(pmp_addr_i), .pa_i(t_pa[n]), .len_i(13'd1 << lf3[t_i[n]][1:0]),
            .priv_i(ep_i), .acc_i(ACC_LOAD), .ok_o(t_pmp[n])
        );
    end
    // The youngest older store with bytes the load wants has them all: take them from
    // there. It has only some, or not yet: wait. A store that is not translated yet has
    // the load's bytes if the virtual addresses are equal; if only the page offsets
    // are, it might: wait.
    logic [1:0]              t_fw, t_tl;
    logic [1:0][SQB-1:0]     t_wi;
    logic [1:0][SQB:0]       t_fi;
    logic [1:0][63:0]        t_fd;
    always_comb
        for (int n = 0; n < 2; n++) begin
            logic [63:0]    va;
            logic [7:0]     m;
            logic [SQB:0]   older;
            logic [SQB-1:0] k;
            logic           part;
            va      = la[t_i[n]];
            m       = bytes(lf3[t_i[n]][1:0], va[2:0]);
            older   = lmark[t_i[n]] - sq_h;
            part    = 1'b0;
            k       = '0;
            t_fw[n] = 1'b0;
            t_fi[n] = '0;
            t_tl[n]  = t_xl[n] && va[63:39] == {25{va[38]}} && !tlb_hit_i[n];
            t_blk[n] = t_tl[n];
            t_wi[n]  = '0;
            if (t_v[n] && older != '0) for (int j = 0; j < int'(SQ_ENTRIES); j++)      // oldest first
                if (32'(j) < 32'(older)) begin
                    k = sq_h[SQB-1:0] + SQB'(j);
                    if (!sq_known[k])   begin if (lwait[t_i[n]] && lwd[t_i[n]] == k) begin t_blk[n] = 1'b1; t_wi[n] = k; end end
                    else if (sq_amo[k]) begin if (sq_va[k][11:6] == va[11:6]) begin t_blk[n] = 1'b1; t_wi[n] = k; end end
                    else if (sq_va[k][11:3] == va[11:3] && (sq_mask[k] & m) != '0) begin
                      if (!sq_pv[k] && (sq_va[k][63:12] != va[63:12] || t_xl[n] != xl_i)) begin t_blk[n] = 1'b1; t_wi[n] = k; end
                      else if (!sq_pv[k] || sq_pa[k][60:9] == t_pa[n][63:12]) begin
                        t_fw[n] = sq_dv[k] && (sq_mask[k] & m) == m;
                        part    = !t_fw[n];
                        t_fi[n] = sq_h + (SQB+1)'(j);
                      end
                    end
                end
            if (part) begin t_blk[n] = 1'b1; t_wi[n] = t_fi[n][SQB-1:0]; end
            // not from a store that is written in this cycle to a line that is not here
            // (see "struck"): read it from memory in the next one
            if (t_fw[n] && sb_req_o && sb_gnt_i && !sb_held_i && (SQB+1)'(t_fi[n] - sq_h) < (SQB+1)'(d_n)) begin
                t_blk[n] = 1'b1;
                t_wi[n]  = t_fi[n][SQB-1:0];
            end
            t_fd[n] = sq_data[t_fi[n][SQB-1:0]];
            t_ok[n] = t_pmp[n] && t_pa[n] >= RAM_BASE && t_pa[n] < RAM_BASE + RAM_BYTES &&
                      (!t_xl[n] || (va[63:39] == {25{va[38]}} && pte_allows(tlb_perm_i[n], ACC_LOAD, ep_i, sum_i, mxr_i)));
        end
    // the stores about which something changes in this cycle: loads that wait for one look again
    logic [SQ_ENTRIES-1:0] st_ev;
    always_comb begin
        st_ev = '0;
        for (int p = 0; p < int'(NUM_ALU); p++)
            if (agu_valid_i[p] && is_st(agu_uop_i[p])) st_ev[SQB'(mark[agu_rob_i[p]])] = 1'b1;
        for (int n = 0; n < 2; n++) if (p_ok[n]) st_ev[p_i[n]] = 1'b1;
        if (st_fp_i) st_ev[sq_c[SQB-1:0] + SQB'(st_fp_k_i)] = 1'b1;
        if (sq_move)
            for (int j = 0; j <= 2 * int'(COMB); j++)
                if (32'(j) < 32'((SQB+1)'(sq_hn - sq_h))) st_ev[sq_h[SQB-1:0] + SQB'(j)] = 1'b1;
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
    // Not the buffer's own: a load that wanted that store's data has it, or has that
    // of a younger one, and a load that missed it was caught by "early".
    logic [LQ_ENTRIES-1:0] struck;
    always_comb begin
        struck = '0;
        for (int k = 0; k < int'(INV_K); k++)
            if (inval_valid_i[k])
                for (int e = 0; e < int'(LQ_ENTRIES); e++)
                    if (inval_addr_i[k][63:6] == la[e][63:6]) struck[e] = 1'b1;
        // A load that has its bytes from a store was not read from a line, and
        // nobody tells this core about a line it does not hold. Once the store is
        // written, such a load can only stay if the line is here.
        if (sb_req_o && sb_gnt_i && !sb_held_i)
            for (int e = 0; e < int'(LQ_ENTRIES); e++)
                if (lfw[e] && (SQB+1)'(lfi[e] - sq_h) < (SQB+1)'(d_n)) struck[e] = 1'b1;
        for (int k = 0; k < int'(SNOOP_K); k++)
            if (snoop_valid_i[k] && !(g_a && snoop_addr_i[k][63:3] == sb_addr_o[63:3]) &&
                                    !(g_b && snoop_addr_i[k][63:3] == sb2_addr_o[63:3]))
                for (int e = 0; e < int'(LQ_ENTRIES); e++)
                    if (snoop_addr_i[k][63:3] == la[e][63:3] &&
                        (snoop_wmask_i[k] & bytes(lf3[e][1:0], la[e][2:0])) != '0) struck[e] = 1'b1;
    end
    // A store's address became known: the younger loads that are past it and wanted
    // its bytes. One that has them from this store, or from a later one, does not care.
    always_comb begin
        early = '0;
        for (int n = 0; n < 2; n++) begin
            logic [SQB-1:0] pos;                          // the store's place, from the oldest entry
            pos = told_i[n] - sq_h[SQB-1:0];
            if (told_v[n])
                for (int e = 0; e < int'(LQ_ENTRIES); e++) begin
                    if (lv[e] && lxl[e] && ls[e] != L_NEW && sq_pa[told_i[n]] == la[e][63:3] &&
                        (sq_mask[told_i[n]] & bytes(lf3[e][1:0], la[e][2:0])) != '0 &&
                        {1'b0, pos} < lmark[e] - sq_h &&
                        !(lfw[e] && (SQB+1)'(lfi[e] - sq_h) < (SQB+1)'(SQ_ENTRIES) &&
                          {1'b0, pos} <= lfi[e] - sq_h)) early[e] = 1'b1;
                end
        end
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
                lpc[put_i[p]]   <= agu_uop_i[p].pc[1 +: WTB];
                lwd[put_i[p]]   <= SQB'(mark[agu_rob_i[p]] - wait_d[agu_uop_i[p].pc[1 +: WTB]]);
            end
        for (int n = 0; n < 2; n++) if (t_v[n]) begin lwi[t_i[n]] <= t_wi[n]; ltl[t_i[n]] <= t_tl[n]; end
        for (int n = 0; n < 2; n++)
            if (told_v[n])
                for (int e = 0; e < int'(LQ_ENTRIES); e++)
                    if (early[e]) ldist[e] <= lmark[e] - sq_h - {1'b0, told_i[n] - sq_h[SQB-1:0]};
        for (int n = 0; n < 2; n++)
            if (t_v[n] && t_ok[n] && !t_blk[n]) begin
                la[t_i[n]]  <= t_pa[n];
                lfi[t_i[n]] <= t_fi[n];
            end
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            lv <= '0; blk <= '0; stale_o <= '0; value_o <= '0; lxl <= '0; lfw <= '0; missed <= '0;
            ls <= '0;
        end else begin
            for (int e = 0; e < int'(LQ_ENTRIES); e++)
                if (ltl[e] ? tlb_fill_i : st_ev[lwi[e]]) blk[e] <= 1'b0;
            for (int n = 0; n < 2; n++)
                if (t_v[n]) begin
                    if (t_blk[n])      blk[t_i[n]] <= !(t_tl[n] ? tlb_fill_i : st_ev[t_wi[n]]);
                    else if (t_ok[n]) begin
                        ls[t_i[n]]  <= t_fw[n] ? L_GOT : L_READ;
                        lxl[t_i[n]] <= 1'b1;
                        lfw[t_i[n]] <= t_fw[n];
                        if (t_fw[n]) value_o[t_i[n]] <= value(lf3[t_i[n]], la[t_i[n]][2:0], t_fd[n]);
                    end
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
                        if (ls[e] == L_GOT)  ls[e]      <= L_NEW;           // not used yet: start over
                        if (ls[e] == L_DONE) stale_o[e] <= 1'b1;
                    end
            for (int n = 0; n < 2; n++)
                if (ld_v_o[n]) begin
                    ls[a_i[n]]      <= L_DONE;
                    value_o[a_i[n]] <= ld_data_o[n];
                    stale_o[a_i[n]] <= struck[a_i[n]];
                end else if (a_v[n]) ls[a_i[n]] <= L_MISS;
            if (early != '0)
                for (int e = 0; e < int'(LQ_ENTRIES); e++)
                    if (early[e]) begin
                        if (ls[e] == L_DONE || (ld_v_o[0] && a_i[0] == LQ_BITS'(e)) || (ld_v_o[1] && a_i[1] == LQ_BITS'(e)))
                             begin stale_o[e] <= 1'b1; missed[e] <= 1'b1; end
                        else ls[e]      <= L_NEW;
                    end
            lv <= lv & ~killed & ~free_i;
            for (int n = 0; n < 2; n++)
                if (t_v[n] && !t_blk[n] && !t_ok[n]) lv[t_i[n]] <= 1'b0;      // the ROB head's business
            for (int p = 0; p < int'(NUM_ALU); p++)
                if (put[p]) begin
                    lv[put_i[p]]  <= 1'b1;
                    blk[put_i[p]] <= 1'b0;
                    lxl[put_i[p]] <= 1'b0;
                    lfw[put_i[p]] <= 1'b0;
                    missed[put_i[p]] <= 1'b0;
                    ls[put_i[p]]  <= L_NEW;
                end
            if (flush_i) begin lv <= '0; blk <= '0; end
        end
    end
endmodule : load_unit
/* verilator lint_on UNUSEDSIGNAL */
