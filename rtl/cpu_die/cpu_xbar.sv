// BriansRISCV-256 die crossbar: every core's tile port to the L3 slices and
// the devices.
//
// Masters are the tiles and the die's link port (one transaction in flight each, tile bus protocol:
// hold the request until gnt; read data arrives in the gnt cycle). Memory is
// interleaved by 64-byte line over NS L3 slices (line % NS), each behind a
// request queue.
//
// Per cycle every slice queue accepts one request (round robin among the
// masters that want it), so up to NS requests are accepted at once, stores
// included. One request to the devices (MMIO) is accepted at a time.
//
// Coherence is a directory (coh_dir.sv, one per slice): for each line, the tiles
// that may hold it. It is read and written as a request is accepted:
//   * a tile's line read puts the tile into the line's entry;
//   * a tile that wants to write a line first becomes its owner (m_own with a
//     line read, or m_upg if it has the line already): all other tiles leave
//     the entry and are told to drop the line in that cycle. From then on the
//     tile writes the line in its own L2 and nothing comes here;
//   * whoever wants a line that has an owner is not accepted. The owner is told
//     to write the line back (a recall), and does so with a whole-line write
//     (m_we and m_line), which ends its ownership. Then the request is accepted;
//   * a store that comes here (a tile without an L2) takes all other tiles out
//     of the entry, and those tiles are told to drop the line. The tile
//     that stores updates its own copy. Stores are posted: granted when
//     accepted, which is also when they take their place in their slice's queue;
//   * an atomic that writes, a successful SC and a whole-line write (DMA) take
//     every tile out, the one that asked included;
//   * a read that needs an entry when its set is full replaces one, and the
//     tiles of that entry drop its line (an owner writes it back first).
// A tile takes J such invalidations per cycle. A request whose invalidations do
// not all fit is not accepted in this cycle; the slices take turns to go first.
//
// So a tile holds a line only while no store by anybody else has been accepted
// since it read it, and since a slice answers in queue order, a read sees
// exactly the stores accepted before it. A refill that is under way when its
// line is invalidated is not kept (l1d_cache.sv, l2_cache.sv). A store is
// performed when its owner writes it, and nobody else can have the line then;
// each core writes its stores in program order.
//
// Atomics (bus_atom / bus_amo from the tiles):
//   * LR is a read; when it is accepted the master's reservation is set on
//     its line.
//   * SC is checked against the reservation when it is accepted: if it still
//     holds, the SC is a store like any other (a snoop lane, posted, answer
//     0); if not, it is answered at once with 1 and goes nowhere.
//   * every other AMO goes to its slice, which performs it on the line and
//     answers with the old value.
// Split line reads (m_split, from the tiles' L2s and the link port): m_acc when a
// slice queue takes the request, the line later on m_rsp_* with its id. A
// master may have many in flight, to any slices, and gets one answer per
// cycle; a slice holds an answer that has to wait. The rule that keeps the
// caches coherent is unchanged: a read sees exactly the stores accepted before
// it, and whoever waits for it is told if the line is written meanwhile.
//
//   * an accepted store or AMO to a reserved line clears the reservation; any
//     SC clears its own master's.
module cpu_xbar #(
    parameter int unsigned M         = 256,        // masters
    parameter int unsigned NS        = 128,        // L3 slices (power of 2)
    parameter int unsigned J         = 2,          // invalidations a tile takes per cycle
    parameter int unsigned DIR_SETS  = 4096,       // directory of each slice: sets (power of 2, at least 2)
    parameter int unsigned DIR_WAYS  = 8,          // and ways (power of 2)
    parameter int unsigned QD        = 8,          // queue depth per slice
    parameter int unsigned CAW       = 28,         // slice line-address width
    parameter logic [63:0] RAM_BASE  = 64'h8000_0000,
    parameter logic [63:0] RAM_BYTES = 64'h8_0000_0000,
    parameter int unsigned IDB       = 6,          // id of a split read
    localparam int unsigned TW       = (M > 1) ? $clog2(M) : 1,
    localparam int unsigned STW      = TW + 1 + IDB,   // slice tag: {split, id, master}
    localparam int unsigned CB       = (NS > 1) ? $clog2(NS) : 1,
    localparam int unsigned NT       = M - 1,      // the tiles; the last master has no cache
    localparam int unsigned JB       = $clog2(J + 1),
    localparam int unsigned TI       = (M > 2) ? $clog2(M - 1) : 1,
    localparam int unsigned JI       = (J > 1) ? $clog2(J) : 1
)(
    input  logic                  clk,
    input  logic                  rst_n,
    // masters
    input  logic [M-1:0]          m_req,
    input  logic [M-1:0]          m_we,
    input  logic [M-1:0]          m_line,
    input  logic [M-1:0][63:0]    m_addr,
    input  logic [M-1:0][63:0]    m_wdata,
    input  logic [M-1:0][7:0]     m_wmask,
    input  logic [M-1:0]          m_atom,
    input  logic [M-1:0][4:0]     m_amo,
    input  logic [M-1:0]          m_own,         // with a line read: become the owner
    input  logic [M-1:0]          m_upg,         // become the owner of a line the tile holds (posted, no data)
    input  logic [M-1:0]          m_keep,        // with a tile's line write: it keeps a copy
    input  logic [NT-1:0][511:0]  m_wline,       // the tiles' line writes
    output logic [M-1:0]          m_took,        // the request was accepted in this cycle
    output logic [M-1:0]          m_rgnt,        // m_gnt is the answer to a request accepted earlier
    output logic [M-1:0]          m_gnt,
    output logic [M-1:0][63:0]    m_rdata,
    output logic [M-1:0][511:0]   m_rline,
    // split line reads
    input  logic [M-1:0]          m_split,
    input  logic [M-1:0][IDB-1:0] m_id,
    output logic [M-1:0]          m_acc,
    output logic [M-1:0]          m_rsp_valid,
    output logic [M-1:0][IDB-1:0] m_rsp_id,
    output logic [M-1:0][511:0]   m_rsp_line,
    // whole-line writes, from the last master only (m_we and m_line)
    input  logic [511:0]          x_wline,
    input  logic [63:0]           x_lmask,
    // lines to drop, to each tile
    output logic [NT-1:0][J-1:0]       t_inv_valid,   // drop the line
    output logic [NT-1:0][J-1:0]       t_rc_valid,    // write it back if you own it
    output logic [NT-1:0][J-1:0][63:0] t_inv_addr,
    // L3 slices
    output logic [NS-1:0]         s_valid,
    input  logic [NS-1:0]         s_ready,
    output logic [NS-1:0]         s_we,
    output logic [NS-1:0][CAW-1:0] s_addr,
    output logic [NS-1:0][511:0]  s_wdata,
    output logic [NS-1:0][63:0]   s_wmask,
    output logic [NS-1:0][STW-1:0] s_tag,
    output logic [NS-1:0][5:0]    s_amo,         // {atomic, funct5}
    input  logic [NS-1:0]         s_rsp_valid,
    output logic [NS-1:0]         s_rsp_ready,
    input  logic [NS-1:0][STW-1:0] s_rsp_tag,
    input  logic [NS-1:0][511:0]  s_rsp_rdata,
    // devices (chip_periph)
    output logic                  io_req,
    output logic                  io_we,
    output logic                  io_line,
    output logic [63:0]           io_addr,
    output logic [63:0]           io_wdata,
    output logic [7:0]            io_wmask,
    input  logic                  io_busy,
    input  logic                  io_ack,
    input  logic [63:0]           io_rdata,
    input  logic [511:0]          io_rline
);
    // (a + b) mod M, for a < M and b <= M: M need not be a power of 2
    function automatic logic [TW-1:0] addm(input logic [TW-1:0] a, input int b);
        int t;
        t = int'(32'(a)) + b;
        return TW'(t >= int'(M) ? t - int'(M) : t);
    endfunction

    // ---------------- targets ----------------
    logic [M-1:0]         inflight;
    logic [M-1:0][2:0]    wsel;
    logic [M-1:0]         tgt_hbm;
    logic [M-1:0][CB-1:0] tgt_ch;
    logic [NS-1:0]        q_full;
    logic                 io_req_r;
    logic [M-1:0]         elig_h, elig_io;
    logic [M-1:0]         is_wide, on_inv;       // whole-line write; it or an AMO: no tile keeps the line
    logic [M-1:0]         is_lr, is_sc, is_amo, sc_ok, sc_fail, st, is_put;
    logic [M-1:0]         res_v;                 // reservations
    logic [M-1:0][57:0]   res_line;

    /* verilator lint_off UNUSEDSIGNAL */   // only the slice bits of the offset
    always_comb
        for (int m = 0; m < int'(M); m++) begin
            logic [63:0] off;
            off        = m_addr[m] - RAM_BASE;
            tgt_hbm[m] = m_addr[m] >= RAM_BASE && m_addr[m] < RAM_BASE + RAM_BYTES;
            tgt_ch[m]  = (NS > 1) ? off[6 +: CB] : '0;
            is_lr[m]   = m_atom[m] && m_amo[m] == 5'b00010;
            is_sc[m]   = m_atom[m] && m_amo[m] == 5'b00011;
            is_amo[m]  = m_atom[m] && !is_lr[m] && !is_sc[m];
            is_wide[m] = m == int'(M) - 1 && m_we[m] && m_line[m];
            on_inv[m]  = is_amo[m] || is_wide[m];
            is_put[m]  = m < int'(NT) && m_we[m] && m_line[m];      // an owner writes its line back
            sc_ok[m]   = res_v[m] && res_line[m] == m_addr[m][63:6];
            sc_fail[m] = m_req[m] && !inflight[m] && is_sc[m] && !sc_ok[m];
            st[m]      = m_we[m] || is_sc[m];            // posted store (SC: when it holds)
            // while a master waits for an answer it may still write a line back: the answer
            // may depend on it (a device that reads the line before it answers)
            elig_h[m]  = m_req[m] && (!inflight[m] || is_put[m]) && tgt_hbm[m] && !q_full[tgt_ch[m]] && !sc_fail[m];
            elig_io[m] = m_req[m] && !inflight[m] && !is_put[m] && !tgt_hbm[m] && !io_busy && !io_req_r && !m_atom[m];
        end
    /* verilator lint_on UNUSEDSIGNAL */

    // ---------------- one winner per slice ----------------
    logic [NS-1:0][TW-1:0] rr, win;
    logic [NS-1:0]         win_any;
    always_comb
        for (int s = 0; s < int'(NS); s++) begin
            win_any[s] = 1'b0;
            win[s]     = rr[s];
            for (int i = int'(M) - 1; i >= 0; i--) begin
                logic [TW-1:0] m;
                m = addm(rr[s], i);
                if (elig_h[m] && 32'(tgt_ch[m]) == 32'(s)) begin
                    win_any[s] = 1'b1;
                    win[s]     = m;
                end
            end
        end

    // ---------------- the directory, for each slice's winner ----------------
    localparam logic [2:0] D_ADD = 3'd0, D_KEEP = 3'd1, D_CLR = 3'd2, D_NONE = 3'd3, D_OWN = 3'd4, D_PUTK = 3'd5, D_PUTD = 3'd6;
    logic [NS-1:0]         acc;
    logic [NS-1:0][NT-1:0] need;                 // the tiles that have to drop inv_a
    logic [NS-1:0][63:0]   inv_a;
    logic [NS-1:0]         blk;                  // has to wait
    logic [NS-1:0][NT-1:0] rc_t;                 // for this owner, who is told to write rc_a back
    logic [NS-1:0][63:0]   rc_a;
    logic [NS-1:0]         rc_drop;              // and to keep no copy
    genvar gs;
    generate
        for (gs = 0; gs < NS; gs++) begin : gen_dir
            logic [63:0]    off;
            logic           d_hit, d_full, d_own, v_own, tile;
            logic [NT-1:0]  d_sh, v_sh, me;
            logic [CAW-1:0] v_line;
            logic [2:0]     d_op;
            logic [63:0]    v_off;
            assign off = m_addr[win[gs]] - RAM_BASE;
            /* verilator lint_off UNUSEDSIGNAL */
            wire [63:0] dl = off >> (6 + CB);
            /* verilator lint_on UNUSEDSIGNAL */
            coh_dir #(.SETS(DIR_SETS), .WAYS(DIR_WAYS), .NT(NT), .LW(CAW)) u_dir (
                .clk(clk), .rst_n(rst_n),
                .line(dl[CAW-1:0]), .hit(d_hit), .sh(d_sh), .own(d_own), .full(d_full), .v_line(v_line), .v_sh(v_sh),
                .v_own(v_own), .upd(acc[gs] && d_op != D_NONE), .op(d_op), .who(me)
            );
            always_comb begin
                logic [TW-1:0] w;
                logic          rdl, entry;
                w     = win[gs];
                tile  = 32'(w) < NT;
                for (int t = 0; t < int'(NT); t++) me[t] = 32'(w) == 32'(t);
                v_off = (64'(v_line) << (6 + CB)) | (64'(gs) << 6);
                rdl   = m_line[w] && !m_we[w] && !m_atom[w] && tile;     // a tile's line read
                entry = 1'b0;                                           // takes an entry
                d_op        = D_NONE;
                need[gs]    = '0;
                inv_a[gs]   = {m_addr[w][63:6], 6'd0};
                blk[gs]     = 1'b0;
                rc_t[gs]    = '0;
                rc_a[gs]    = {m_addr[w][63:6], 6'd0};
                rc_drop[gs] = 1'b1;
                if (is_put[w]) d_op = m_keep[w] ? D_PUTK : D_PUTD;
                else if (d_own) begin                    // the L3 may be behind: the owner first
                    blk[gs]     = 1'b1;
                    rc_t[gs]    = d_sh;
                    rc_drop[gs] = !((rdl && !m_own[w]) || is_lr[w] || (!tile && !m_we[w]));
                end else if (m_upg[w]) begin
                    if ((d_sh & me) != '0) begin
                        d_op     = D_OWN;
                        need[gs] = d_sh & ~me;
                    end else blk[gs] = 1'b1;             // it has lost the line: it will ask again with a read
                end else if (on_inv[w] || is_sc[w] || (m_we[w] && !tile)) begin
                    d_op     = D_CLR;
                    need[gs] = d_sh;
                end else if (m_we[w]) begin
                    d_op     = D_KEEP;
                    need[gs] = d_sh & ~me;
                end else if (rdl) begin
                    d_op     = m_own[w] ? D_OWN : D_ADD;
                    need[gs] = m_own[w] ? d_sh & ~me : '0;
                    entry    = 1'b1;
                end
                if (entry && !d_hit && d_full) begin
                    if (v_own) begin
                        blk[gs]     = 1'b1;
                        rc_t[gs]    = v_sh;
                        rc_a[gs]    = RAM_BASE + v_off;
                    end else begin
                        need[gs]  = v_sh;
                        inv_a[gs] = RAM_BASE + v_off;
                    end
                end
            end
        end
    endgenerate

    // ---------------- accept what the tiles can take ----------------
    logic [CB-1:0]  wrr;                         // the slice that goes first
    logic [NS-1:0]  pass;                        // its winner waits: the next master's turn
    always_comb begin
        logic [JB-1:0] cnt [NT];
        logic          ok;
        acc         = '0;
        pass        = '0;
        t_inv_valid = '0;
        t_rc_valid  = '0;
        for (int t = 0; t < int'(NT); t++) begin
            cnt[t]        = '0;
            t_inv_addr[t] = '0;
        end
        for (int j = 0; j < int'(NS); j++) begin
            logic [CB-1:0] s;
            s  = CB'(32'(wrr) + 32'(j));
            ok = win_any[s] && !blk[s];
            for (int t = 0; t < int'(NT); t++)
                if (need[s][t] && 32'(cnt[t]) == J) ok = 1'b0;
            if (ok) begin
                acc[s] = 1'b1;
                for (int t = 0; t < int'(NT); t++)
                    if (need[s][t]) begin
                        t_inv_valid[t][JI'(cnt[t])] = 1'b1;
                        t_inv_addr[t][JI'(cnt[t])]  = inv_a[s];
                        cnt[t]                 = cnt[t] + 1'b1;
                    end
            end else if (win_any[s] && blk[s]) begin
                pass[s] = 1'b1;
                for (int t = 0; t < int'(NT); t++)
                    if (rc_t[s][t] && 32'(cnt[t]) < J) begin
                        t_rc_valid[t][JI'(cnt[t])]  = 1'b1;
                        t_inv_valid[t][JI'(cnt[t])] = rc_drop[s];
                        t_inv_addr[t][JI'(cnt[t])]  = rc_a[s];
                        cnt[t]                 = cnt[t] + 1'b1;
                    end
            end
        end
    end

    // ---------------- slice queues ----------------
    generate
        for (gs = 0; gs < NS; gs++) begin : gen_q
            logic [63:0] off;
            assign off = m_addr[win[gs]] - RAM_BASE;
            /* verilator lint_off UNUSEDSIGNAL */
            wire [63:0] caddr = off >> (6 + CB);
            /* verilator lint_on UNUSEDSIGNAL */
            hbm_queue #(.QD(QD), .CAW(CAW), .TW(STW), .XW(6)) u_q (
                .clk(clk), .rst_n(rst_n),
                .push(acc[gs] && !m_upg[win[gs]]), .full(q_full[gs]),
                .in_we(st[win[gs]] || is_amo[win[gs]]), .in_addr(caddr[CAW-1:0]),
                .in_data(is_wide[win[gs]] ? x_wline : is_put[win[gs]] ? m_wline[TI'(win[gs])] : {8{m_wdata[win[gs]]}}),
                .in_mask(is_wide[win[gs]] ? x_lmask : is_put[win[gs]] ? '1 : 64'(m_wmask[win[gs]]) << (8 * 32'(m_addr[win[gs]][5:3]))),
                .in_tag({m_split[win[gs]], m_id[win[gs]], win[gs]}), .in_x({is_amo[win[gs]], m_amo[win[gs]]}), .out_x(s_amo[gs]),
                .valid(s_valid[gs]), .ready(s_ready[gs]), .out_we(s_we[gs]), .out_addr(s_addr[gs]),
                .out_data(s_wdata[gs]), .out_mask(s_wmask[gs]), .out_tag(s_tag[gs])
            );
        end
    endgenerate

    // ---------------- devices: one request at a time ----------------
    logic [TW-1:0] io_rr, io_sel, io_tag;
    logic          io_any;
    always_comb begin
        io_any = 1'b0;
        io_sel = io_rr;
        for (int i = int'(M) - 1; i >= 0; i--) begin
            logic [TW-1:0] m;
            m = addm(io_rr, i);
            if (elig_io[m]) begin
                io_any = 1'b1;
                io_sel = m;
            end
        end
    end
    assign io_req = io_req_r;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rr       <= '0;
            wrr      <= '0;
            inflight <= '0;
            wsel     <= '0;
            io_rr    <= '0;
            io_req_r <= 1'b0;
            io_tag   <= '0;
            io_we    <= 1'b0;
            io_line  <= 1'b0;
            io_addr  <= '0;
            io_wdata <= '0;
            io_wmask <= '0;
            res_v    <= '0;
            /* verilator lint_off WIDTHCONCAT */   // whole-array reset
            res_line <= '0;
            /* verilator lint_on WIDTHCONCAT */
        end else begin
            // reservations: set by an accepted LR; cleared by any SC of the
            // master and by an accepted store or AMO to the line
            for (int m = 0; m < int'(M); m++) begin
                logic hit;
                hit = 1'b0;
                for (int s = 0; s < int'(NS); s++)
                    if (acc[s] && (st[win[s]] || on_inv[win[s]] || m_upg[win[s]] || m_own[win[s]]) &&
                        res_line[m] == m_addr[win[s]][63:6]) hit = 1'b1;
                if (hit || (m_req[m] && is_sc[m] && (sc_fail[m] || m_gnt[m]))) res_v[m] <= 1'b0;
            end
            for (int s = 0; s < int'(NS); s++)
                if (acc[s] && is_lr[win[s]]) begin
                    res_v[win[s]]    <= 1'b1;
                    res_line[win[s]] <= m_addr[win[s]][63:6];
                end
            wrr <= wrr + 1'b1;
            for (int s = 0; s < int'(NS); s++)
                if (s_rsp_valid[s] && !s_rsp_tag[s][STW-1]) inflight[s_rsp_tag[s][TW-1:0]] <= 1'b0;
            if (io_ack) begin
                inflight[io_tag] <= 1'b0;
                io_req_r         <= 1'b0;
            end
            for (int s = 0; s < int'(NS); s++)
                if (acc[s] || pass[s]) rr[s] <= addm(win[s], 1);
            for (int s = 0; s < int'(NS); s++)
                if (acc[s]) begin
                    if (!st[win[s]] && !m_split[win[s]] && !m_upg[win[s]]) begin       // reads, LR, AMOs wait for the slice
                        inflight[win[s]] <= 1'b1;
                        wsel[win[s]]     <= m_addr[win[s]][5:3];
                    end
                end
            if (io_any) begin
                io_rr            <= addm(io_sel, 1);
                inflight[io_sel] <= 1'b1;
                io_req_r         <= 1'b1;
                io_tag           <= io_sel;
                io_we            <= m_we[io_sel];
                io_line          <= m_line[io_sel];
                io_addr          <= m_addr[io_sel];
                io_wdata         <= m_wdata[io_sel];
                io_wmask         <= m_wmask[io_sel];
            end
        end
    end

    logic [NS-1:0][TW-1:0] s_mst;                    // the master an answer is for
    always_comb for (int s = 0; s < int'(NS); s++) s_mst[s] = s_rsp_tag[s][TW-1:0];

    // ---------------- grants and read data ----------------
    always_comb begin
        for (int m = 0; m < int'(M); m++) begin
            m_gnt[m]   = 1'b0;
            m_rline[m] = io_rline;
            m_rdata[m] = io_rdata;
        end
        for (int s = 0; s < int'(NS); s++)
            if (acc[s] && (st[win[s]] || m_upg[win[s]])) begin       // posted: a store, an SC, a new owner
                m_gnt[win[s]]   = 1'b1;
                m_rdata[win[s]] = 64'd0;
            end
        for (int m = 0; m < int'(M); m++)
            if (sc_fail[m]) begin                                    // failed SC: answer 1
                m_gnt[m]   = 1'b1;
                m_rdata[m] = (m_wmask[m] == 8'hFF) ? 64'd1 : 64'h0000_0001_0000_0001;
            end
        m_rgnt = '0;
        if (io_ack) begin m_gnt[io_tag] = 1'b1; m_rgnt[io_tag] = 1'b1; end
        for (int s = 0; s < int'(NS); s++)
            if (s_rsp_valid[s] && !s_rsp_tag[s][STW-1]) begin
                m_gnt[s_mst[s]]   = 1'b1;
                m_rgnt[s_mst[s]]  = 1'b1;
                m_rline[s_mst[s]] = s_rsp_rdata[s];
                m_rdata[s_mst[s]] = s_rsp_rdata[s][64 * 32'(wsel[s_mst[s]]) +: 64];
            end
    end

    // ---------------- split reads ----------------
    always_comb begin
        m_acc       = '0;
        m_took      = '0;
        if (io_any) m_took[io_sel] = 1'b1;
        for (int s = 0; s < int'(NS); s++) if (acc[s]) m_took[win[s]] = 1'b1;
        m_rsp_valid = '0;
        m_rsp_id    = '0;
        for (int m = 0; m < int'(M); m++) m_rsp_line[m] = s_rsp_rdata[0];
        for (int s = 0; s < int'(NS); s++) begin
            if (acc[s] && m_split[win[s]]) m_acc[win[s]] = 1'b1;
            s_rsp_ready[s] = 1'b1;
            if (s_rsp_valid[s] && s_rsp_tag[s][STW-1]) begin
                if (m_rsp_valid[s_mst[s]]) s_rsp_ready[s] = 1'b0;      // one answer per master and cycle
                else begin
                    m_rsp_valid[s_mst[s]] = 1'b1;
                    m_rsp_id[s_mst[s]]    = s_rsp_tag[s][TW +: IDB];
                    m_rsp_line[s_mst[s]]  = s_rsp_rdata[s];
                end
            end
        end
    end
endmodule : cpu_xbar
