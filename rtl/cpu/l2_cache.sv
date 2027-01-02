// Private second-level cache of one CPU-die core: unified, set associative,
// with NMSHR misses in flight at once. This is where the core's stores are
// performed.
//
//   D side   the L1D's port. Line reads are looked up here. Stores to RAM are
//            written here, into a line this core owns (below); atomics and device
//            accesses pass to the crossbar one at a time
//   S2       a second store in the same cycle, the one after the L1D's in program
//            order. It is written only together with that one, and only into a
//            line this core owns and that is not being recalled
//   I side   the L1I's port
//   E side   lines for loads that run out of order (load_unit.sv), one request per
//            cycle, any number under way: answered by address, from here (e_v[0])
//            or as the line comes from the crossbar (e_v[1]). e_ok: the line is what
//            memory holds in this cycle. e_nack: no miss slot free, or the read in
//            flight is too old; ask again
//   O        lines that stores on their way to retirement will write: ownership
//            is asked for ahead of time
//   P        the line after an instruction miss: looked up and fetched, answered
//            to nobody. It is dropped when the line is here, on its way, or no
//            miss slot is free
//
// Pipeline: S0 choose, S1 tags, S2 data. A hit answers two cycles after the
// request; lookups go on while misses are outstanding (hit under miss, miss
// under miss). A miss takes a slot (MSHR) and is sent to the crossbar as a
// split read; answers come back in any order.
//
// Ownership (the die's directory, cpu_xbar.sv). A store is written into a line
// that this core owns, and goes nowhere else: nobody else holds the line. To
// become the owner the L2 asks the crossbar: with the line read if it has not
// got the line (bus_own), without if it has (bus_upg). An owned line is newer
// than the L3, so it is written back (a whole-line write, bus_put)
//   * when the crossbar recalls it, because somebody else wants the line. The
//     line stays here, readable, until the write is accepted, and afterwards too
//     if the other one only reads. The store the store buffer is waiting with
//     may still be written first, once: so every owner gets something done
//   * when it has to make room: it moves to the write-back buffer, and this
//     core remains one of the line's holders (the L1D may have it)
// Owning pays for lines nobody else wants. A line that was recalled is noted (CT
// of them), and stores to a noted line that is not owned go to the crossbar as
// they are, as without ownership: it tells the others to drop the line and writes
// the L3. So cores that pass a line back and forth, or write different bytes of
// it, do not fetch and write back the whole line for every store.
// Nor does it pay to fetch a line from memory only to overwrite it. When the
// line reads that were to make this core an owner have taken long (twice in a
// row), stores to lines that are not here go to the crossbar as they are as
// well, and only one line in 256 is still asked for ahead, to see whether
// that has changed.
// A line this core does not own is dropped when the crossbar says so (somebody
// else becomes its owner, writes it, or the directory gives its entry away),
// and a read of it that is in flight then is "poisoned": it is not
// kept, and a load that arrives after the write does not take it but
// asks again. A load that was already waiting takes it: it was performed
// when it was asked for.
/* verilator lint_off UNUSEDSIGNAL */      // low bits of line-granular addresses
module l2_cache #(
    parameter int unsigned SETS      = 2048,     // 2048 x 8 x 64 B = 1 MiB
    parameter int unsigned WAYS      = 8,        // at least 4
    parameter int unsigned NMSHR     = 16,       // also the entries of the write-back buffer
    parameter int unsigned INV_K     = 1,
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
    input  logic [63:0]   d_wdata,               // in its byte lanes
    input  logic [7:0]    d_wmask,
    input  logic          d_atom,
    output logic          d_gnt,
    output logic          d_held,                // a store: its line is here
    output logic [63:0]   d_rdata,
    output logic [511:0]  d_rline,
    // the second store
    input  logic          s2_req,
    input  logic [63:0]   s2_addr,               // a doubleword
    input  logic [63:0]   s2_wdata,
    input  logic [7:0]    s2_wmask,
    output logic          s2_gnt,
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
    // a line that a store will write
    input  logic          o_req,
    input  logic [63:0]   o_addr,
    // crossbar port; the L1D's store data and AMO code go there directly
    output logic          bus_req,
    output logic          bus_ord_d,             // the request is the L1D's own (atomic, device)
    output logic          bus_split,             // a line read answered on rsp_*, by id
    output logic          bus_own,               // and this core becomes the line's owner
    output logic          bus_upg,               // become the owner of a line that is here
    output logic          bus_put,               // write an owned line back
    output logic          bus_keep,              // and keep a copy
    output logic [511:0]  bus_wline,
    output logic [IDB-1:0] bus_id,
    output logic          bus_line,
    output logic [63:0]   bus_addr,
    input  logic          bus_acc,               // split read accepted
    input  logic          bus_took,              // whatever was asked for was accepted
    input  logic          bus_gnt,               // any other request done
    input  logic          bus_rgnt,              // the answer to the pass-through request accepted earlier
    input  logic [63:0]   bus_rdata,
    input  logic [511:0]  bus_rline,
    input  logic          rsp_valid,
    input  logic [IDB-1:0] rsp_id,
    input  logic [511:0]  rsp_line,
    // from the directory: drop a line; write it back if it is owned here
    input  logic [INV_K-1:0]         inval_valid_i,
    input  logic [INV_K-1:0]         rcl_valid_i,
    input  logic [INV_K-1:0][63:0]   inval_addr_i,
    // a line this core has just given up (for its L1s and loads)
    output logic          gone_valid,
    output logic [63:0]   gone_addr
);
    localparam int unsigned SB = $clog2(SETS);
    localparam int unsigned WB = (WAYS > 1) ? $clog2(WAYS) : 1;
    localparam int unsigned MB = $clog2(NMSHR);
    localparam int unsigned LAB = $clog2(RAM_BYTES) - 6;      // line address within RAM
    localparam int unsigned TB = LAB - SB;
    localparam int unsigned XB = SB + WB;                     // a slot: set, way
    localparam int unsigned OQ = 4;                           // lines waiting to be asked for
    localparam int unsigned RQ = 2;                           // recalls
    localparam int unsigned CT = 16;                          // lines that others want too

    function automatic logic in_ram(input logic [63:0] a);
        return a >= RAM_BASE && a < RAM_BASE + RAM_BYTES;
    endfunction
    function automatic logic [LAB-1:0] ln(input logic [63:0] a);
        logic [63:0] o;
        o = a - RAM_BASE;
        return o[6 +: LAB];
    endfunction
    function automatic logic [63:0] la(input logic [LAB-1:0] l);
        return RAM_BASE + {(58-LAB)'(0), l, 6'd0};
    endfunction

    logic [SETS*WAYS-1:0] valid;
    logic [SETS*WAYS-1:0] own;                                // this core is the line's owner
    logic [SETS*WAYS-1:0] rcl, rk, ru;                        // recalled; keep a copy then; the one more store is done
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
    logic [NMSHR-1:0]          mown, mrcl, mrk;                    // asks for ownership; recalled under way; keep then
    logic [NMSHR-1:0][LAB-1:0] ml;
    logic [NMSHR-1:0][5:0]     mage;                               // cycles since it was accepted, up to 63
    function automatic logic [MB:0] mfind(input logic [LAB-1:0] l);     // {found, slot}
        for (int k = 0; k < int'(NMSHR); k++)
            if (mv[k] && ml[k] == l) return {1'b1, MB'(k)};
        return '0;
    endfunction

    // the write-back buffer: owned lines that made room
    logic [NMSHR-1:0]          wv;
    logic [NMSHR-1:0][LAB-1:0] wl;
    logic [511:0]              wd [NMSHR];

    // ---------------- requesters ----------------
    typedef enum logic [1:0] { R_IDLE, R_PIPE, R_WAIT } rst_e;
    rst_e dst, ist;
    wire  d_look = d_req && d_line && !d_we && !d_atom;
    wire  i_look = i_req && in_ram(i_addr);

    logic           nl_v;                                     // next line of an instruction miss
    logic [LAB-1:0] nl_l;

    // ---------------- the store ----------------
    wire            st_req = d_req && d_we && !d_atom && in_ram(d_addr);
    logic           st_h;
    logic [WB-1:0]  st_w;
    always_comb {st_h, st_w} = look(ln(d_addr));
    wire [XB-1:0]   st_s  = {SB'(ln(d_addr)), st_w};
    logic [CT-1:0]           ct_v;
    logic [CT-1:0][LAB-1:0]  ct_l;
    logic [$clog2(CT)-1:0]   ct_p;
    function automatic logic noted(input logic [LAB-1:0] l);
        for (int k = 0; k < int'(CT); k++) if (ct_v[k] && ct_l[k] == l) return 1'b1;
        return 1'b0;
    endfunction
    wire            st_ok = st_req && st_h && own[st_s] && !(rcl[st_s] && ru[st_s]);
    logic [1:0]     cold;                                     // the last line reads for ownership were slow
    logic [7:0]     probe;
    logic [LAB-1:0] o_last;                                   // the last line asked for ahead
    logic           mfd;                                      // a read of the store's line is under way
    wire            st_wt = st_req && !(st_h && own[st_s]) &&                      // to the crossbar as it is
                            (noted(ln(d_addr)) || (cold[1] && !st_h && !mfd));
    wire            st_want = st_req && !(st_h && own[st_s]) && !st_wt;            // ownership first

    // is line l to be dropped or written in this cycle
    function automatic logic touched(input logic [LAB-1:0] l);
        logic t;
        t = (st_ok || wt_done) && ln(d_addr) == l;        // or written by this core: a copy of it read now is old
        if (s2_gnt && ln(s2_addr) == l) t = 1'b1;
        if (gone_valid && ln(gone_addr) == l) t = 1'b1;   // or given up
        for (int k = 0; k < int'(INV_K); k++)
            if (inval_valid_i[k] && in_ram(inval_addr_i[k]) && ln(inval_addr_i[k]) == l) t = 1'b1;
        return t;
    endfunction

    logic           wt_done;
    // the second store
    logic           s2_h;
    logic [WB-1:0]  s2_w;
    always_comb {s2_h, s2_w} = look(ln(s2_addr));
    wire [XB-1:0]   s2_s  = {SB'(ln(s2_addr)), s2_w};
    // (not in a cycle in which a line comes into its set: that one may take its place)
    assign          s2_gnt = s2_req && in_ram(s2_addr) && s2_h && own[s2_s] && !rcl[s2_s] && (st_ok || wt_done) &&
                             !(s1_fill && SB'(ln(s2_addr)) == s1_l[SB-1:0]);
    // ---------------- recalls: the oldest first ----------------
    logic [RQ-1:0]           rq_v;
    logic [RQ-1:0][LAB-1:0]  rq_l;
    logic           pr_h;
    logic [WB-1:0]  pr_w;
    always_comb {pr_h, pr_w} = look(rq_l[0]);
    wire [XB-1:0]   pr_s    = {SB'(rq_l[0]), pr_w};
    wire            pr_live = rq_v[0] && pr_h && own[pr_s] && rcl[pr_s];
    // not in the cycle in which the waiting store is written into that line
    wire            pr_go   = pr_live && !(st_ok && st_s == pr_s);
    logic           pw_v;                                     // a line in the write-back buffer
    logic [MB-1:0]  pw_i;
    always_comb begin
        pw_v = 1'b0;
        pw_i = '0;
        for (int k = int'(NMSHR) - 1; k >= 0; k--) if (wv[k]) begin pw_v = 1'b1; pw_i = MB'(k); end
    end

    // ---------------- lines to own: the waiting store's, then those asked for ahead ----------------
    logic [OQ-1:0]           oq_v;
    logic [OQ-1:0][LAB-1:0]  oq_l;
    logic           oh_h;
    logic [WB-1:0]  oh_w;
    always_comb {oh_h, oh_w} = look(oq_l[0]);
    wire [XB-1:0]   oh_s   = {SB'(oq_l[0]), oh_w};
    wire            up_d   = st_want && st_h;                 // the line is here: ask without a read
    wire            oq_no  = oq_v[0] && noted(oq_l[0]);       // not worth owning
    wire            up_o   = oq_v[0] && oh_h && !own[oh_s] && !oq_no;
    wire  [MB:0]    mf_d   = mfind(ln(d_addr));
    assign          mfd    = mf_d[MB];
    wire  [MB:0]    mf_o   = mfind(oq_l[0]);
    wire            wd_l   = st_want && !st_h && !mf_d[MB];      // a line read that makes this core the owner
    wire            wo_l   = oq_v[0] && !oh_h && !mf_o[MB] && !oq_no;

    // Loads that run ahead do not ask for the line the waiting store needs: their
    // reads, when they are invalidated under way again and again, would keep the
    // store from asking for it as an owner, and the ROB head may be waiting for
    // the store. They get the line when the store has it.
    wire e_hold = st_want && ln(e_addr) == ln(d_addr);
    // ---------------- S0: a returning line first, then L1D, L1I, ownership, loads, prefetches ----------------
    typedef enum logic [2:0] { O_D, O_I, O_E, O_P, O_FILL, O_W } op_e;
    logic           s0_v;
    op_e            s0_op;
    logic [LAB-1:0] s0_l;
    logic           s1_v;
    op_e            s1_op;
    logic [LAB-1:0] s1_l;
    wire            w_busy = s1_v && s1_op == O_W;            // one at a time: its slot is taken in S1
    always_comb begin
        s0_v  = 1'b1;
        s0_op = O_FILL;
        s0_l  = ml[MB'(rsp_id)];
        if (!rsp_valid) begin
            if (d_look && dst == R_IDLE)      begin s0_op = O_D; s0_l = ln(d_addr); end
            else if (i_look && ist == R_IDLE) begin s0_op = O_I; s0_l = ln(i_addr); end
            else if (wd_l && !w_busy)         begin s0_op = O_W; s0_l = ln(d_addr); end
            else if (e_req && !e_hold)        begin s0_op = O_E; s0_l = ln(e_addr); end
            else if (wo_l && !w_busy)         begin s0_op = O_W; s0_l = oq_l[0]; end
            else if (nl_v)                    begin s0_op = O_P; s0_l = nl_l; end
            else s0_v = 1'b0;
        end
    end
    assign e_take = s0_v && s0_op == O_E;
    wire nl_pop  = s0_v && s0_op == O_P;
    wire s0_wo   = s0_v && s0_op == O_W && !(wd_l && !w_busy);        // the one asked for ahead
    // the head of that queue is done with: owned, under way, or asked for now
    wire oq_pop  = oq_v[0] && ((oh_h && own[oh_s]) || (!oh_h && mf_o[MB]) || s0_wo || oq_no);

    // ---------------- S1: tags ----------------
    logic [MB-1:0]  s1_id;
    logic [511:0]   s1_data;
    logic           hit, m_hit, m_take, m_free;
    logic [WB-1:0]  hway, vway;
    logic           v_wb;                                     // the line that makes room goes to the write-back buffer
    logic [MB-1:0]  m_idx, m_new, w_new;
    int unsigned    m_nfree, w_used;
    always_comb begin
        logic [WAYS-1:0] no;                                  // ways that stay: a store or a write-back is at work there
        {hit, hway} = look(s1_l);
        m_hit = 1'b0;
        m_idx = '0;
        m_free = 1'b0;
        m_new = '0;
        w_new = '0;
        m_nfree = 0;
        w_used = 0;
        for (int k = int'(NMSHR) - 1; k >= 0; k--) begin
            if (mv[k] && ml[k] == s1_l) begin m_hit = 1'b1; m_idx = MB'(k); end
            if (!mv[k]) begin m_free = 1'b1; m_new = MB'(k); m_nfree = m_nfree + 1; end
            if (wv[k]) w_used = w_used + 1; else w_new = MB'(k);
        end
        // may a demand miss join the read in flight: not if the line was written
        // since, nor in the cycle its answer passes by
        m_take = m_hit && !mpois[m_idx] && !(rsp_valid && MB'(rsp_id) == m_idx);
        no = '0;
        if (st_req && st_h && SB'(ln(d_addr)) == s1_l[SB-1:0]) no[st_w] = 1'b1;
        if (pr_live && SB'(rq_l[0]) == s1_l[SB-1:0])           no[pr_w] = 1'b1;
        if (up_o && SB'(oq_l[0]) == s1_l[SB-1:0])              no[oh_w] = 1'b1;
        // a free way; else one that is not owned; else an owned one
        vway = rr[s1_l[SB-1:0]];
        v_wb = 1'b1;
        for (int j = int'(WAYS) - 1; j >= 0; j--) begin
            logic [WB-1:0] w;
            w = WB'(32'(rr[s1_l[SB-1:0]]) + 32'(j));
            if (!no[w] && own[{s1_l[SB-1:0], w}]) vway = w;
        end
        for (int j = int'(WAYS) - 1; j >= 0; j--) begin
            logic [WB-1:0] w;
            w = WB'(32'(rr[s1_l[SB-1:0]]) + 32'(j));
            if (!no[w] && !own[{s1_l[SB-1:0], w}]) begin vway = w; v_wb = 1'b0; end
        end
        for (int w = int'(WAYS) - 1; w >= 0; w--)
            if (!valid[{s1_l[SB-1:0], WB'(w)}]) begin vway = WB'(w); v_wb = 1'b0; end
    end
    // every miss under way may send a line to the write-back buffer
    wire [31:0] room = m_nfree > w_used ? m_nfree - w_used : 0;
    wire s1_look  = s1_v && s1_op != O_FILL && s1_op != O_W;
    wire s1_dem   = s1_op == O_D || s1_op == O_I;
    wire s1_e     = s1_look && s1_op == O_E;
    wire s1_join  = (s1_e || (s1_look && s1_dem)) && !hit && m_take;
    // early loads and prefetches leave two slots for the L1D, the L1I and the waiting store
    wire s1_wd    = s1_v && s1_op == O_W && st_want && ln(d_addr) == s1_l;
    wire s1_new   = ((s1_look && (s1_dem ? room > 0 : room > 2)) ||
                     (s1_v && s1_op == O_W && (s1_wd ? room > 0 : room > 2))) && !hit && !m_hit;
    wire s1_fill  = s1_v && s1_op == O_FILL;
    wire s1_keep  = s1_fill && (mown[s1_id] || (!mpois[s1_id] && !touched(s1_l)));
    assign e_nack      = s1_e && !hit && !s1_join && !s1_new;
    assign e_nack_addr = la(s1_l);
    wire [XB-1:0] fslot = {s1_l[SB-1:0], vway};

    // ---------------- S2: data ----------------
    logic          s2_d, s2_i, s2_e, s2_old;              // s2_old: written while it was looked up
    logic [LAB-1:0] s2_l;
    logic [XB-1:0] s2_slot;
    wire  [511:0]  s2_line = data_mem[s2_slot];

    // ---------------- crossbar requests ----------------
    // While a pass-through request waits for its answer only write-backs go out (the
    // answer may depend on one). Otherwise:
    // write-backs, the L1D's and the L1I's own requests, ownership for the waiting
    // store, misses (the ROB head's and fetch's first: loads that run ahead can ask
    // again and again), ownership asked for ahead.
    typedef enum logic [2:0] { B_NONE, B_PUT, B_ORD, B_UPG, B_MISS } bus_e;
    bus_e          sel;
    logic          o_d, o_sent;                           // the pass-through request is accepted and waits for its answer
    wire  d_ord = d_req && !d_look && (!st_req || st_wt);
    wire  i_ord = i_req && !in_ram(i_addr);
    wire  ord   = o_sent || d_ord || i_ord;
    wire  sel_d = o_sent ? o_d : d_ord;
    logic          sn_v;
    logic [MB-1:0] sn;
    always_comb begin
        sn_v = 1'b0;
        sn   = '0;
        for (int k = int'(NMSHR) - 1; k >= 0; k--)
            if (mv[k] && !msent[k]) begin sn_v = 1'b1; sn = MB'(k); end
        for (int k = int'(NMSHR) - 1; k >= 0; k--)
            if (mv[k] && !msent[k] && mwe[k]) sn = MB'(k);
        for (int k = int'(NMSHR) - 1; k >= 0; k--)
            if (mv[k] && !msent[k] && (mwd[k] || mwi[k] || (mown[k] && st_want && ml[k] == ln(d_addr)))) sn = MB'(k);
        if (pr_go || pw_v)          sel = B_PUT;
        else if (ord)               sel = B_ORD;
        else if (up_d)              sel = B_UPG;
        else if (sn_v)              sel = B_MISS;
        else if (up_o)              sel = B_UPG;
        else                        sel = B_NONE;
        bus_req   = sel != B_NONE;
        bus_ord_d = sel == B_ORD && sel_d;
        bus_split = sel == B_MISS;
        bus_own   = sel == B_MISS && mown[sn];
        bus_upg   = sel == B_UPG;
        bus_put   = sel == B_PUT;
        bus_keep  = pr_go ? rk[pr_s] : 1'b1;
        bus_wline = pr_go ? data_mem[pr_s] : wd[pw_i];
        bus_id    = IDB'(sn);
        bus_line  = !(sel == B_ORD && sel_d) && sel != B_UPG;
        case (sel)
            B_PUT:   bus_addr = la(pr_go ? rq_l[0] : wl[pw_i]);
            B_ORD:   bus_addr = sel_d ? d_addr : i_addr;
            B_UPG:   bus_addr = la(up_d ? ln(d_addr) : oq_l[0]);
            default: bus_addr = la(ml[sn]);
        endcase
    end
    wire ord_done = o_sent ? bus_rgnt : sel == B_ORD && bus_gnt;
    assign wt_done = ord_done && sel_d && st_req;             // a store performed at the crossbar
    wire put_done = sel == B_PUT && bus_took;
    wire upg_done = sel == B_UPG && bus_gnt;
    wire [XB-1:0] up_s = up_d ? st_s : oh_s;

    // ---------------- answers ----------------
    wire  rd_d = rsp_valid && mwd[MB'(rsp_id)];
    wire  rd_i = rsp_valid && mwi[MB'(rsp_id)];
    assign d_gnt   = s2_d || rd_d || (ord_done && sel_d) || st_ok;
    assign i_gnt   = s2_i || rd_i || (ord_done && !sel_d);
    assign d_rdata = bus_rdata;
    assign d_held  = st_h;
    assign d_rline = rd_d ? rsp_line : s2_line;
    assign i_rline = rd_i ? rsp_line : s2_i ? s2_line : bus_rline;

    always_comb begin
        e_v[0]      = s2_e;
        e_ok[0]     = !s2_old && !touched(s2_l) && valid[s2_slot];
        e_v_addr[0] = la(s2_l);
        e_line[0]   = s2_line;
        e_v[1]      = rsp_valid && mwe[MB'(rsp_id)];
        e_ok[1]     = mown[MB'(rsp_id)] || (!mpois[MB'(rsp_id)] && !touched(ml[MB'(rsp_id)]));
        e_v_addr[1] = la(ml[MB'(rsp_id)]);
        e_line[1]   = rsp_line;
    end
    // a recalled line that is written back and not kept
    assign gone_valid = put_done && pr_go && !rk[pr_s];
    assign gone_addr  = la(rq_l[0]);

    // ---------------- state ----------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            valid <= '0;
            own   <= '0;
            rcl   <= '0;
            rr    <= '0;
            mv <= '0; msent <= '0; mpois <= '0; mwd <= '0; mwi <= '0; mwe <= '0; ml <= '0;
            mown <= '0; mrcl <= '0; mrk <= '0;
            ct_v <= '0; ct_l <= '0; ct_p <= '0; cold <= '0; probe <= '0; o_last <= '0;
            wv <= '0; wl <= '0; rq_v <= '0; rq_l <= '0; oq_v <= '0; oq_l <= '0;
            dst <= R_IDLE; ist <= R_IDLE;
            nl_v <= 1'b0; nl_l <= '0;
            s1_v <= 1'b0; s1_op <= O_D; s1_l <= '0; s1_id <= '0; s1_data <= '0;
            s2_d <= 1'b0; s2_i <= 1'b0; s2_e <= 1'b0; s2_old <= 1'b0; s2_l <= '0; s2_slot <= '0;
            o_d <= 1'b0; o_sent <= 1'b0;
        end else begin
            // pass-through
            if (ord_done) o_sent <= 1'b0;
            else if (sel == B_ORD && bus_took) begin
                o_sent <= 1'b1;
                o_d    <= sel_d;
            end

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

            // lines to own, asked for ahead
            begin
                logic [OQ-1:0]          v;
                logic [OQ-1:0][LAB-1:0] l;
                logic                   dup;
                v = oq_v; l = oq_l;
                if (oq_pop || upg_done && !up_d) begin
                    for (int k = 0; k < int'(OQ) - 1; k++) begin v[k] = v[k+1]; l[k] = l[k+1]; end
                    v[OQ-1] = 1'b0;
                end
                dup = 1'b0;
                for (int k = 0; k < int'(OQ); k++) if (v[k] && l[k] == ln(o_addr)) dup = 1'b1;
                if (o_req && in_ram(o_addr)) o_last <= ln(o_addr);
                if (o_req && in_ram(o_addr) && ln(o_addr) != o_last) probe <= probe + 1'b1;
                if (o_req && in_ram(o_addr) && !dup && (!cold[1] || (probe == '0 && ln(o_addr) != o_last)))
                    for (int k = int'(OQ) - 1; k >= 0; k--) if (!v[k]) begin
                        if (k == 0 || v[k-1]) begin v[k] = 1'b1; l[k] = ln(o_addr); end
                    end
                oq_v <= v; oq_l <= l;
            end

            // miss slots
            if (sel == B_MISS && bus_acc) begin msent[sn] <= 1'b1; mage[sn] <= '0; end
            for (int k = 0; k < int'(NMSHR); k++) if (mv[k] && msent[k] && mage[k] != '1) mage[k] <= mage[k] + 1'b1;
            for (int k = 0; k < int'(NMSHR); k++)
                if (mv[k] && msent[k] && !mown[k] && touched(ml[k])) mpois[k] <= 1'b1;
            if (s1_join) begin
                if (s1_op == O_D) mwd[m_idx] <= 1'b1;
                if (s1_op == O_I) mwi[m_idx] <= 1'b1;
                if (s1_op == O_E) mwe[m_idx] <= 1'b1;
            end
            if (s1_new) begin
                mv[m_new]    <= 1'b1;
                msent[m_new] <= 1'b0;
                mpois[m_new] <= 1'b0;
                mown[m_new]  <= s1_op == O_W;
                mrcl[m_new]  <= 1'b0;
                ml[m_new]    <= s1_l;
                mwd[m_new]   <= s1_op == O_D;
                mwi[m_new]   <= s1_op == O_I;
                mwe[m_new]   <= s1_op == O_E;
                if (s1_op == O_I && s1_l[5:0] != '1) begin nl_v <= 1'b1; nl_l <= s1_l + 1'b1; end   // same 4 KB page
            end

            // the store
            if (st_ok || (wt_done && st_h)) begin
                for (int b = 0; b < 8; b++)
                    if (d_wmask[b]) data_mem[st_s][d_addr[5:3]*64 + b*8 +: 8] <= d_wdata[b*8 +: 8];
                if (st_ok && rcl[st_s]) ru[st_s] <= 1'b1;
            end
            if (s2_gnt)                                   // after the first one
                for (int b = 0; b < 8; b++)
                    if (s2_wmask[b]) data_mem[s2_s][s2_addr[5:3]*64 + b*8 +: 8] <= s2_wdata[b*8 +: 8];
            // this core becomes the owner of a line it has
            if (upg_done) begin own[up_s] <= 1'b1; rcl[up_s] <= 1'b0; end

            // The recall queue of the next cycle: the oldest leaves, then the new ones
            // enter (nv, nl: worked out here, in this order).
            begin
            logic [RQ-1:0]           nv;
            logic [RQ-1:0][LAB-1:0]  nl;
            nv = rq_v;
            nl = rq_l;
            if (rq_v[0] && (!pr_live || (put_done && pr_go))) begin
                for (int j = 0; j < int'(RQ) - 1; j++) begin nv[j] = nv[j+1]; nl[j] = nl[j+1]; end
                nv[RQ-1] = 1'b0;
            end
            // from the directory
            for (int k = 0; k < int'(INV_K); k++)
                if ((inval_valid_i[k] || rcl_valid_i[k]) && in_ram(inval_addr_i[k])) begin
                    logic           h, f, q;
                    logic [WB-1:0]  w;
                    logic [MB-1:0]  m;
                    logic [XB-1:0]  s;
                    {h, w} = look(ln(inval_addr_i[k]));
                    {f, m} = mfind(ln(inval_addr_i[k]));
                    s = {SB'(ln(inval_addr_i[k])), w};
                    if (rcl_valid_i[k] && ((h && own[s]) || (f && mown[m] && msent[m])) && !noted(ln(inval_addr_i[k]))) begin
                        ct_v[ct_p] <= 1'b1;
                        ct_l[ct_p] <= ln(inval_addr_i[k]);
                        ct_p       <= ct_p + 1'b1;
                    end
                    if (rcl_valid_i[k] && h && own[s]) begin
                        // written back from where it is; asked again if there is no room to note it
                        q = 1'b0;
                        for (int j = 0; j < int'(RQ); j++) if (nv[j] && nl[j] == ln(inval_addr_i[k])) q = 1'b1;
                        if (!q)
                            for (int j = 0; j < int'(RQ); j++)
                                if (!q && !nv[j]) begin nv[j] = 1'b1; nl[j] = ln(inval_addr_i[k]); q = 1'b1; end
                        if (q) begin
                            rcl[s] <= 1'b1;
                            if (!rcl[s]) ru[s] <= 1'b0;
                            rk[s]  <= (rcl[s] ? rk[s] : 1'b1) && !inval_valid_i[k];
                        end
                    end else if (rcl_valid_i[k] && f && mown[m] && msent[m]) begin
                        mrcl[m] <= 1'b1;
                        mrk[m]  <= (mrcl[m] ? mrk[m] : 1'b1) && !inval_valid_i[k];
                    end else if (inval_valid_i[k] && h && !own[s]) valid[s] <= 1'b0;
                end

            // written back
            if (put_done) begin
                if (pr_go) begin
                    own[pr_s] <= 1'b0;
                    rcl[pr_s] <= 1'b0;
                    if (!rk[pr_s]) valid[pr_s] <= 1'b0;
                end else wv[pw_i] <= 1'b0;
            end
            // A store waits for a recalled line to be written back, and the recall is
            // not in the queue (there was no room, or the line came recalled and
            // whoever wanted it has stopped asking): it is queued here, or the store
            // would wait for ever.
            if (st_req && st_h && own[st_s] && rcl[st_s] && ru[st_s]) begin
                logic q;
                q = 1'b0;
                for (int j = 0; j < int'(RQ); j++) if (nv[j] && nl[j] == ln(d_addr)) q = 1'b1;
                for (int j = 0; j < int'(RQ); j++)
                    if (!q && !nv[j]) begin nv[j] = 1'b1; nl[j] = ln(d_addr); q = 1'b1; end
            end
            rq_v <= nv;
            rq_l <= nl;
            end

            // a returned line is installed, unless it was written meanwhile
            // (last: it wins over what was done to the line it replaces)
            if (s1_fill) begin
                if (mown[s1_id]) cold <= (mage[s1_id] != '1) ? '0 : (cold == '1) ? cold : cold + 1'b1;
                mv[s1_id]  <= 1'b0;
                mwd[s1_id] <= 1'b0;
                mwi[s1_id] <= 1'b0;
                mwe[s1_id] <= 1'b0;
                if (s1_keep) begin
                    if (valid[fslot] && v_wb) begin
                        wv[w_new] <= 1'b1;
                        wl[w_new] <= {tag_mem[fslot], s1_l[SB-1:0]};
                        wd[w_new] <= data_mem[fslot];
                    end
                    valid[fslot]    <= 1'b1;
                    own[fslot]      <= mown[s1_id];
                    rcl[fslot]      <= mown[s1_id] && mrcl[s1_id];
                    rk[fslot]       <= mrk[s1_id];
                    ru[fslot]       <= 1'b0;
                    tag_mem[fslot]  <= s1_l[LAB-1:SB];
                    data_mem[fslot] <= s1_data;
                    rr[s1_l[SB-1:0]] <= vway + 1'b1;
                end
            end
        end
    end
endmodule : l2_cache
/* verilator lint_on UNUSEDSIGNAL */
