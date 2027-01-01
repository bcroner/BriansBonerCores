// Private second-level cache of one CPU-die core: unified, set associative,
// with NMSHR misses in flight at once.
//
//   D side   the L1D's port. Line reads are looked up here; stores, atomics and
//            device accesses pass to the crossbar one at a time, as before
//   I side   the L1I's port
//   E side   lines for loads that run out of order (load_unit.sv), one request per
//            cycle, any number under way: answered by address, from here (e_v[0])
//            or as the line comes from the crossbar (e_v[1]). e_ok: the line is what
//            memory holds in this cycle. e_nack: no miss slot free, or the read in
//            flight is too old; ask again
//   P side   lines the core is about to load (load_touch.sv): looked up and
//            fetched, answered to nobody. A prefetch is a hint: it is dropped
//            when the line is here, on its way, or no miss slot is free
//
// Pipeline: S0 choose, S1 tags, S2 data. A hit answers two cycles after the
// request; lookups go on while misses are outstanding (hit under miss, miss
// under miss). A miss takes a slot (MSHR) and is sent to the crossbar as a
// split read; answers come back in any order.
//
// Coherence is the die's store broadcast (cpu_xbar.sv), as for the L1s:
//   * the core's own store merges into the line here (one per cycle)
//   * another core's store, an AMO or a DMA write to a line drops it here
//     (so the snoop lanes need tag lookups, not data ports)
//   * a line written while its read is in flight is "poisoned": it is not
//     kept, and a load that arrives after the write does not take it but
//     asks again. A load that was already waiting takes it: it was performed
//     when it was asked for, before that write.
// The core performs its loads in program order, so that is what keeps
// prefetched data in memory order: data is used only if no store to the line
// has been accepted die-wide since it was read.
//
// An in-flight line that is written before its read is accepted needs nothing:
// the read will see the write.
/* verilator lint_off UNUSEDSIGNAL */      // low bits of line-granular addresses
module l2_cache #(
    parameter int unsigned SETS      = 2048,     // 2048 x 8 x 64 B = 1 MiB
    parameter int unsigned WAYS      = 8,
    parameter int unsigned NMSHR     = 16,
    parameter int unsigned PFQ       = 8,        // prefetches waiting for a lookup
    parameter int unsigned SNOOP_K   = 1,
    parameter int unsigned IDB       = 6,        // width of a split read's id on the bus
    parameter logic [63:0] RAM_BASE  = 64'h8000_0000,
    parameter logic [63:0] RAM_BYTES = 64'h0080_0000
)(
    input  logic          clk,
    input  logic          rst_n,
    // L1D
    input  logic          d_req,
    input  logic          d_we,
    input  logic          d_line,
    input  logic [63:0]   d_addr,
    input  logic          d_atom,
    output logic          d_gnt,
    output logic [63:0]   d_rdata,
    output logic [511:0]  d_rline,
    // L1I
    input  logic          i_req,
    input  logic [63:0]   i_addr,
    output logic          i_gnt,
    output logic [511:0]  i_rline,
    // loads that run out of order
    input  logic          e_req,
    input  logic [63:0]   e_addr,
    output logic          e_take,
    output logic          e_nack,
    output logic [63:0]   e_nack_addr,
    output logic [1:0]        e_v,
    output logic [1:0]        e_ok,
    output logic [1:0][63:0]  e_v_addr,
    output logic [1:0][511:0] e_line,
    // prefetch hints (physical addresses in RAM)
    input  logic          pf_valid,
    input  logic [63:0]   pf_addr,
    // crossbar port; the L1D's store data and AMO code go there directly
    output logic          bus_req,
    output logic          bus_ord_d,             // the request is the L1D's own (store, atomic, device)
    output logic          bus_split,             // a line read answered on rsp_*, by id
    output logic [IDB-1:0] bus_id,
    output logic          bus_line,
    output logic [63:0]   bus_addr,
    input  logic          bus_acc,               // split read accepted
    input  logic          bus_gnt,               // any other request done
    input  logic [63:0]   bus_rdata,
    input  logic [511:0]  bus_rline,
    input  logic          rsp_valid,
    input  logic [IDB-1:0] rsp_id,
    input  logic [511:0]  rsp_line,
    // die-wide stores and invalidations
    input  logic [SNOOP_K-1:0]       snoop_valid_i,
    input  logic [SNOOP_K-1:0][63:0] snoop_addr_i,
    input  logic [SNOOP_K-1:0][63:0] snoop_wdata_i,
    input  logic [SNOOP_K-1:0][7:0]  snoop_wmask_i,
    input  logic          inval_valid_i,
    input  logic [63:0]   inval_addr_i
);
    localparam int unsigned SB = $clog2(SETS);
    localparam int unsigned WB = (WAYS > 1) ? $clog2(WAYS) : 1;
    localparam int unsigned MB = $clog2(NMSHR);
    localparam int unsigned QB = $clog2(PFQ);
    localparam int unsigned LAB = $clog2(RAM_BYTES) - 6;      // line address within RAM
    localparam int unsigned TB = LAB - SB;
    localparam int unsigned XB = SB + WB;                     // a slot: set, way

    function automatic logic in_ram(input logic [63:0] a);
        return a >= RAM_BASE && a < RAM_BASE + RAM_BYTES;
    endfunction
    function automatic logic [LAB-1:0] ln(input logic [63:0] a);
        logic [63:0] o;
        o = a - RAM_BASE;
        return o[6 +: LAB];
    endfunction

    logic [SETS*WAYS-1:0] valid;
    logic [TB-1:0]        tag_mem  [SETS*WAYS];
    logic [511:0]         data_mem [SETS*WAYS];
    logic [SETS-1:0][WB-1:0] rr;                              // packed: cleared at reset in one go

    function automatic logic [WB:0] look(input logic [LAB-1:0] l);      // {hit, way}
        logic [XB-1:0] s;
        for (int w = 0; w < int'(WAYS); w++) begin
            s = {l[SB-1:0], WB'(w)};
            if (valid[s] && tag_mem[s] == l[LAB-1:SB]) return {1'b1, WB'(w)};
        end
        return '0;
    endfunction

    // ---------------- miss slots ----------------
    logic [NMSHR-1:0]          mv, msent, mpois, mwd, mwi, mwe;    // valid, accepted, poisoned, L1D / L1I / loads wait
    logic [NMSHR-1:0][LAB-1:0] ml;

    // is line l written die-wide in this cycle
    function automatic logic touched(input logic [LAB-1:0] l);
        logic t;
        t = inval_valid_i && in_ram(inval_addr_i) && ln(inval_addr_i) == l;
        for (int k = 0; k < int'(SNOOP_K); k++)
            if (snoop_valid_i[k] && ln(snoop_addr_i[k]) == l) t = 1'b1;
        return t;
    endfunction

    // ---------------- requesters ----------------
    typedef enum logic [1:0] { R_IDLE, R_PIPE, R_WAIT } rst_e;
    rst_e dst, ist;
    wire  d_look = d_req && d_line && !d_we && !d_atom;
    wire  i_look = i_req && in_ram(i_addr);

    logic [PFQ-1:0][LAB-1:0] pq;
    logic [QB:0]    pq_n;
    logic [QB-1:0]  pq_h, pq_t;
    logic           nl_v;                                     // next line of an instruction miss
    logic [LAB-1:0] nl_l;

    // ---------------- S0: a returning line first, then L1D, L1I, prefetches ----------------
    typedef enum logic [2:0] { O_D, O_I, O_E, O_P, O_FILL } op_e;
    logic           s0_v;
    op_e            s0_op;
    logic [LAB-1:0] s0_l;
    always_comb begin
        s0_v  = 1'b1;
        s0_op = O_FILL;
        s0_l  = ml[MB'(rsp_id)];
        if (!rsp_valid) begin
            if (d_look && dst == R_IDLE)      begin s0_op = O_D; s0_l = ln(d_addr); end
            else if (i_look && ist == R_IDLE) begin s0_op = O_I; s0_l = ln(i_addr); end
            else if (e_req)                   begin s0_op = O_E; s0_l = ln(e_addr); end
            else if (pq_n != '0)              begin s0_op = O_P; s0_l = pq[pq_h]; end
            else if (nl_v)                    begin s0_op = O_P; s0_l = nl_l; end
            else s0_v = 1'b0;
        end
    end
    assign e_take = s0_v && s0_op == O_E;
    wire pq_pop = s0_v && s0_op == O_P && pq_n != '0;
    wire nl_pop = s0_v && s0_op == O_P && pq_n == '0;

    // ---------------- S1: tags ----------------
    logic           s1_v;
    op_e            s1_op;
    logic [LAB-1:0] s1_l;
    logic [MB-1:0]  s1_id;
    logic [511:0]   s1_data;
    logic           hit, m_hit, m_take, m_free;
    logic [WB-1:0]  hway, vway;
    logic [MB-1:0]  m_idx, m_new;
    int unsigned    m_nfree;
    always_comb begin
        {hit, hway} = look(s1_l);
        m_hit = 1'b0;
        m_idx = '0;
        m_free = 1'b0;
        m_new = '0;
        m_nfree = 0;
        for (int k = int'(NMSHR) - 1; k >= 0; k--) begin
            if (mv[k] && ml[k] == s1_l) begin m_hit = 1'b1; m_idx = MB'(k); end
            if (!mv[k]) begin m_free = 1'b1; m_new = MB'(k); m_nfree = m_nfree + 1; end
        end
        // may a demand miss join the read in flight: not if the line was written
        // since, nor in the cycle its answer passes by
        m_take = m_hit && !mpois[m_idx] && !(rsp_valid && MB'(rsp_id) == m_idx);
        vway = rr[s1_l[SB-1:0]];
        for (int w = int'(WAYS) - 1; w >= 0; w--)
            if (!valid[{s1_l[SB-1:0], WB'(w)}]) vway = WB'(w);
    end
    wire s1_look  = s1_v && s1_op != O_FILL;
    wire s1_dem   = s1_op == O_D || s1_op == O_I;
    wire s1_e     = s1_look && s1_op == O_E;
    wire s1_join  = (s1_e || (s1_look && s1_dem)) && !hit && m_take;
    // early loads and prefetches leave two slots for the L1D and the L1I
    wire s1_new   = s1_look && !hit && !m_hit && (s1_dem ? m_free : m_nfree > 2);
    wire s1_keep  = s1_v && s1_op == O_FILL && !mpois[s1_id] && !touched(s1_l);
    assign e_nack      = s1_e && !hit && !s1_join && !s1_new;
    assign e_nack_addr = RAM_BASE + {(58-LAB)'(0), s1_l, 6'd0};
    wire [XB-1:0] fslot = {s1_l[SB-1:0], vway};

    // ---------------- S2: data ----------------
    logic          s2_d, s2_i, s2_e, s2_old;              // s2_old: written while it was looked up
    logic [LAB-1:0] s2_l;
    logic [XB-1:0] s2_slot;
    wire  [511:0]  s2_line = data_mem[s2_slot];

    // ---------------- answers ----------------
    wire  rd_d = rsp_valid && mwd[MB'(rsp_id)];
    wire  rd_i = rsp_valid && mwi[MB'(rsp_id)];
    logic o_busy, o_d;                                        // the pass-through request
    wire  d_ord = d_req && !d_look;
    wire  i_ord = i_req && !in_ram(i_addr);
    wire  ord   = o_busy || d_ord || i_ord;
    wire  sel_d = o_busy ? o_d : d_ord;
    assign d_gnt   = s2_d || rd_d || (ord && sel_d && bus_gnt);
    assign i_gnt   = s2_i || rd_i || (ord && !sel_d && bus_gnt);
    assign d_rdata = bus_rdata;
    assign d_rline = rd_d ? rsp_line : s2_line;
    assign i_rline = rd_i ? rsp_line : s2_i ? s2_line : bus_rline;

    always_comb begin
        e_v[0]      = s2_e;
        e_ok[0]     = !s2_old && !touched(s2_l);
        e_v_addr[0] = RAM_BASE + {(58-LAB)'(0), s2_l, 6'd0};
        e_line[0]   = s2_line;
        e_v[1]      = rsp_valid && mwe[MB'(rsp_id)];
        e_ok[1]     = !mpois[MB'(rsp_id)] && !touched(ml[MB'(rsp_id)]);
        e_v_addr[1] = RAM_BASE + {(58-LAB)'(0), ml[MB'(rsp_id)], 6'd0};
        e_line[1]   = rsp_line;
    end

    // ---------------- crossbar requests: pass-through first, then misses ----------------
    logic          sn_v;
    logic [MB-1:0] sn;
    always_comb begin
        sn_v = 1'b0;
        sn   = '0;
        for (int k = int'(NMSHR) - 1; k >= 0; k--)
            if (mv[k] && !msent[k]) begin sn_v = 1'b1; sn = MB'(k); end
        for (int k = int'(NMSHR) - 1; k >= 0; k--)
            if (mv[k] && !msent[k] && (mwd[k] || mwi[k] || mwe[k])) sn = MB'(k);
        bus_req   = ord || sn_v;
        bus_ord_d = ord && sel_d;
        bus_split = !ord;
        bus_id    = IDB'(sn);
        bus_line  = !(ord && sel_d);
        bus_addr  = !ord ? RAM_BASE + {(58-LAB)'(0), ml[sn], 6'd0} : sel_d ? d_addr : i_addr;
    end

    // ---------------- state ----------------
    wire own_store = d_req && d_we && ord && sel_d && bus_gnt;
    wire pf_take   = pf_valid && !pq_n[QB];
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            valid <= '0;
            rr    <= '0;
            mv <= '0; msent <= '0; mpois <= '0; mwd <= '0; mwi <= '0; mwe <= '0; ml <= '0;
            dst <= R_IDLE; ist <= R_IDLE;
            pq <= '0; pq_n <= '0; pq_h <= '0; pq_t <= '0; nl_v <= 1'b0; nl_l <= '0;
            s1_v <= 1'b0; s1_op <= O_D; s1_l <= '0; s1_id <= '0; s1_data <= '0;
            s2_d <= 1'b0; s2_i <= 1'b0; s2_e <= 1'b0; s2_old <= 1'b0; s2_l <= '0; s2_slot <= '0;
            o_busy <= 1'b0; o_d <= 1'b0;
        end else begin
            // pass-through
            if (bus_gnt && ord)  o_busy <= 1'b0;
            else if (ord)        begin o_busy <= 1'b1; o_d <= sel_d; end

            // prefetch queue
            if (pf_take) begin pq[pq_t] <= ln(pf_addr); pq_t <= pq_t + 1'b1; end
            if (pq_pop)  pq_h <= pq_h + 1'b1;
            pq_n <= pq_n + (QB+1)'(pf_take) - (QB+1)'(pq_pop);
            if (nl_pop)  nl_v <= 1'b0;

            // S0 -> S1
            s1_v <= s0_v;
            if (s0_v) begin s1_op <= s0_op; s1_l <= s0_l; s1_id <= MB'(rsp_id); end
            if (rsp_valid) s1_data <= rsp_line;

            // requester states
            if (s0_v && s0_op == O_D) dst <= R_PIPE;
            if (s0_v && s0_op == O_I) ist <= R_PIPE;
            if (s1_look && s1_op == O_D && !hit) dst <= (s1_join || s1_new) ? R_WAIT : R_IDLE;
            if (s1_look && s1_op == O_I && !hit) ist <= (s1_join || s1_new) ? R_WAIT : R_IDLE;
            if (s2_d || rd_d) dst <= R_IDLE;
            if (s2_i || rd_i) ist <= R_IDLE;

            // S1 -> S2
            s2_d    <= s1_look && s1_op == O_D && hit;
            s2_i    <= s1_look && s1_op == O_I && hit;
            s2_e    <= s1_e && hit;
            s2_old  <= touched(s1_l);
            s2_l    <= s1_l;
            s2_slot <= {s1_l[SB-1:0], hway};

            // miss slots
            if (!ord && sn_v && bus_acc) msent[sn] <= 1'b1;
            for (int k = 0; k < int'(NMSHR); k++)
                if (mv[k] && msent[k] && touched(ml[k])) mpois[k] <= 1'b1;
            if (s1_join) begin
                if (s1_op == O_D) mwd[m_idx] <= 1'b1;
                if (s1_op == O_I) mwi[m_idx] <= 1'b1;
                if (s1_op == O_E) mwe[m_idx] <= 1'b1;
            end
            if (s1_new) begin
                mv[m_new]    <= 1'b1;
                msent[m_new] <= 1'b0;
                mpois[m_new] <= 1'b0;
                ml[m_new]    <= s1_l;
                mwd[m_new]   <= s1_op == O_D;
                mwi[m_new]   <= s1_op == O_I;
                mwe[m_new]   <= s1_op == O_E;
                if (s1_op == O_I && s1_l[5:0] != '1) begin nl_v <= 1'b1; nl_l <= s1_l + 1'b1; end   // same 4 KB page
            end

            // the core's own store merges; anybody else's drops the line
            for (int k = 0; k < int'(SNOOP_K); k++)
                if (snoop_valid_i[k]) begin
                    logic          h;
                    logic [WB-1:0] w;
                    logic [XB-1:0] s;
                    {h, w} = look(ln(snoop_addr_i[k]));
                    s = {SB'(ln(snoop_addr_i[k])), w};
                    if (h && own_store && ln(d_addr) == ln(snoop_addr_i[k])) begin
                        for (int b = 0; b < 8; b++)
                            if (snoop_wmask_i[k][b])
                                data_mem[s][snoop_addr_i[k][5:3]*64 + b*8 +: 8] <= snoop_wdata_i[k][b*8 +: 8];
                    end else if (h) valid[s] <= 1'b0;
                end
            if (inval_valid_i && in_ram(inval_addr_i)) begin
                logic          h;
                logic [WB-1:0] w;
                {h, w} = look(ln(inval_addr_i));
                if (h) valid[{SB'(ln(inval_addr_i)), w}] <= 1'b0;
            end

            // a returned line is installed, unless it was written meanwhile
            // (last: it wins over a merge or a drop of the line it replaces)
            if (s1_v && s1_op == O_FILL) begin
                mv[s1_id]  <= 1'b0;
                mwd[s1_id] <= 1'b0;
                mwi[s1_id] <= 1'b0;
                mwe[s1_id] <= 1'b0;
                if (s1_keep) begin
                    valid[fslot]    <= 1'b1;
                    tag_mem[fslot]  <= s1_l[LAB-1:SB];
                    data_mem[fslot] <= s1_data;
                    rr[s1_l[SB-1:0]] <= vway + 1'b1;
                end
            end
        end
    end
endmodule : l2_cache
/* verilator lint_on UNUSEDSIGNAL */
