// A die's port to the other three dies of the package.
//
//   * registers: doorbells, mailboxes, interrupt, DMA engine, access control
//   * a window onto each peer's accelerator registers
//   * a DMA engine: push (this die's memory -> peer) or pull (peer -> here),
//     with up to 32 lines in flight, so that a copy streams at up to one
//     64-byte line per cycle, the rate of the link
//   * the target side: takes the peers' requests in order, up to one per
//     cycle, with up to 32 of their reads in flight
//
// Local register map (LINK_REGS = 0x3000_0000; d = die: 0 CPU, 1 AGI,
// 2 Supercompute, 3 BriansArch):
//   0x000         INFO: [1:0] this die, [7:4] links that are up
//   0x008         IRQ_PEND, write 1 to clear: [3:0] doorbell from die d,
//                 [4] DMA done, [5] DMA error, [6] a peer's request was refused
//                 (FAULT_*), [7] a window read timed out
//   0x010         IRQ_EN
//   0x018         REG_PEERS: [3:0] dies that may use this die's accelerator
//                 registers
//   0x020 + 8d    DOORBELL d: write sends the 64-bit value to die d
//   0x040 + 8d    MAILBOX d: the last value die d sent (a newer one replaces it)
//   0x060         FAULT_ADDR, 0x068 FAULT_INFO ([1:0] die, [6:4] operation) of
//                 the first refused request since IRQ_PEND[6] was cleared
//   0x100         DMA_SRC   0x108  DMA_DST   (64-byte aligned)
//   0x110         DMA_LEN   (bytes; the last line may be partial)
//   0x118         DMA_CTRL: write [0] start, [1] 0 push / 1 pull, [5:4] peer;
//                 read [0] busy, [1] done, [2] error
//   0x200 + 32i   region i (of 8): BASE, +8 LIMIT (first address after it),
//                 +16 PERM: [0] read, [1] write, [7:4] the dies it is open to,
//                 [8] lock: this region stays as it is until reset
// Peer windows: 0x4000_0000 + d * 0x1000_0000, the peer's accelerator
// registers from offset 0. A write is posted; a read waits for the answer.
// An access to this die's own window, to a link that is down, or one that times
// out or is refused reads all ones, as on PCIe.
//
// Access control. A peer reaches a line of this die's memory only through a
// region that is open to it for that operation, and the accelerator registers
// only if REG_PEERS names it. After reset nothing is open, except on dies
// without a CPU of their own, which start out open to the die named by
// RESET_PEERS (the host). Only this die's own cores can write these registers:
// they are not in any window. Regions count in whole lines. Doorbells are
// always taken: they carry a value, not an access.
//
// A push is done when the peer has answered a flush that follows its last line,
// so its data is in the peer's memory by then, and a refused line is an error.
module die_port
    import die_link_pkg::*;
#(
    parameter logic [1:0]  SELF        = 2'd0,
    parameter logic [63:0] MEM_BASE    = 64'h8000_0000,
    parameter logic [63:0] MEM_BYTES   = 64'h0,          // 0: this die has no memory port
    parameter logic [63:0] REG_BYTES   = 64'h0,          // size of the accelerator registers
    parameter logic [3:0]  RESET_PEERS = 4'b0000,        // dies everything is open to after reset
    parameter logic [63:0] LINK_REGS   = 64'h3000_0000,
    parameter int unsigned TIMEOUT     = 1 << 20
)(
    input  logic                  clk,
    input  logic                  rst_n,
    input  logic [ND-1:0]         link_up,
    // links (index: the peer's die number; the own entry is unused)
    output logic [ND-1:0]         treq_valid,
    input  logic [ND-1:0]         treq_ready,
    output link_req_t             treq,                // the same packet to every link
    output logic [ND-1:0]         tcpl_valid,
    input  logic [ND-1:0]         tcpl_ready,
    output link_cpl_t             tcpl,
    input  logic [ND-1:0]         rreq_valid,
    output logic [ND-1:0]         rreq_ready,
    input  link_req_t [ND-1:0]    rreq,
    input  logic [ND-1:0]         rcpl_valid,
    output logic [ND-1:0]         rcpl_ready,
    input  link_cpl_t [ND-1:0]    rcpl,
    // local register and window accesses (held until ack)
    input  logic                  s_req,
    input  logic                  s_we,
    input  logic [63:0]           s_addr,
    input  logic [63:0]           s_wdata,
    input  logic [7:0]            s_wmask,
    output logic                  s_ack,
    output logic [63:0]           s_rdata,
    // this die's memory, 64-byte lines: a request is taken in a cycle with m_acc
    // (writes are posted); reads are answered by id, in any order
    output logic                  m_req,
    output logic                  m_we,
    output logic [5:0]            m_id,
    output logic [63:0]           m_addr,
    output logic [511:0]          m_wline,
    output logic [63:0]           m_lmask,
    input  logic                  m_acc,
    input  logic                  m_rsp_valid,
    input  logic [5:0]            m_rsp_id,
    input  logic [511:0]          m_rsp_line,
    // this die's accelerator registers, for the peers (held until ack)
    output logic                  t_req,
    output logic                  t_we,
    output logic [63:0]           t_off,
    output logic [63:0]           t_wdata,
    output logic [7:0]            t_wmask,
    input  logic                  t_ack,
    input  logic [63:0]           t_rdata,
    // doorbell to the CPU die rung by hardware (dies without a CPU)
    input  logic                  hdb_valid,
    output logic                  hdb_ready,
    input  logic [63:0]           hdb_data,
    output logic                  irq
);
    localparam int unsigned NR = 8;                    // regions
    localparam int unsigned NS = 32;                   // lines in flight, each for the DMA and for the peers
    wire [ND-1:0] up = link_up & ~(ND'(1) << SELF);

    // ---------------- registers ----------------
    logic [7:0]             pend, en, set;
    logic [ND-1:0][63:0]    mbox;
    logic [63:0]            d_src, d_dst, f_addr;
    logic [31:0]            d_len;
    logic                   d_busy, d_done, d_err;
    logic [1:0]             d_peer;
    logic [6:0]             f_info;
    logic [3:0]             reg_peers;
    logic [NR-1:0][57:0]    r_base, r_limit;
    logic [NR-1:0][8:0]     r_perm;
    assign irq = |(pend & en);

    wire        is_reg = s_addr[63:16] == LINK_REGS[63:16];
    wire [15:0] roff   = s_addr[15:0];
    wire        is_db  = is_reg && s_we && roff >= 16'h020 && roff < 16'h040;
    wire        is_win = s_addr[63:30] == 34'd1;                       // 0x4000_0000 .. 0x7FFF_FFFF
    wire [1:0]  s_die  = is_win ? s_addr[29:28] : roff[4:3];
    wire        is_rgn = roff >= 16'h200 && roff < 16'h300;
    wire [2:0]  rgn    = roff[7:5];

    // ---------------- what goes out on the request channel ----------------
    logic        w_wait;                         // a window read is waiting
    logic [3:0]  w_seq;
    logic [1:0]  w_die;
    logic        w_done;
    logic [63:0] w_data;
    logic [31:0] w_timer;

    wire         want_s = s_req && up[s_die] && (is_db || (is_win && (s_we || (!w_wait && !w_done))));
    logic        dt_valid, dt_ready;             // DMA packet
    link_req_t   dt;
    logic        go_s, go_h;
    assign go_s      = want_s && treq_ready[s_die];
    assign go_h      = !want_s && hdb_valid && up[DIE_CPU] && treq_ready[DIE_CPU];
    assign hdb_ready = go_h || (hdb_valid && !up[DIE_CPU]);
    assign dt_ready  = !go_s && !go_h && treq_ready[d_peer];
    always_comb begin
        treq_valid = '0;
        treq       = dt;
        if (go_s) begin
            treq_valid[s_die] = 1'b1;
            treq      = '0;
            treq.op   = is_db ? LK_MSG : s_we ? LK_REG_WR : LK_REG_RD;
            treq.tag  = {4'h8, w_seq};
            treq.addr = {36'd0, s_addr[27:0]};
            treq.mask = {56'd0, s_wmask};
            treq.data = {448'd0, s_wdata};
        end else if (go_h) begin
            treq_valid[DIE_CPU] = 1'b1;
            treq      = '0;
            treq.op   = LK_MSG;
            treq.data = {448'd0, hdb_data};
        end else if (dt_valid) treq_valid[d_peer] = 1'b1;
    end

    // ---------------- local accesses ----------------
    always_comb begin
        s_ack   = 1'b0;
        s_rdata = '0;
        if (s_req) begin
            if (is_db)       s_ack = go_s || !up[s_die];
            else if (is_win) begin
                s_rdata = '1;
                if (!up[s_die])  s_ack = 1'b1;
                else if (s_we)   s_ack = go_s;
                else if (w_done) begin s_ack = 1'b1; s_rdata = w_data; end
            end else begin
                s_ack = 1'b1;
                if (is_rgn)
                    case (roff[4:3])
                        2'd0:    s_rdata = {r_base[rgn], 6'd0};
                        2'd1:    s_rdata = {r_limit[rgn], 6'd0};
                        2'd2:    s_rdata = 64'(r_perm[rgn]);
                        default: ;
                    endcase
                else case (roff)
                    16'h000: s_rdata = {56'd0, up, 2'd0, SELF};
                    16'h008: s_rdata = 64'(pend);
                    16'h010: s_rdata = 64'(en);
                    16'h018: s_rdata = 64'(reg_peers);
                    16'h040, 16'h048, 16'h050, 16'h058: s_rdata = mbox[roff[4:3]];
                    16'h060: s_rdata = f_addr;
                    16'h068: s_rdata = 64'(f_info);
                    16'h100: s_rdata = d_src;
                    16'h108: s_rdata = d_dst;
                    16'h110: s_rdata = 64'(d_len);
                    16'h118: s_rdata = {58'd0, d_peer, 1'b0, d_err, d_done, d_busy};
                    default: ;
                endcase
            end
        end
    end
    wire reg_wr   = s_req && s_we && is_reg && !is_db;
    wire dma_go   = reg_wr && roff == 16'h118 && s_wdata[0] && !d_busy;

    // ---------------- DMA: state ----------------
    // Lines are numbered from 0; line n uses slot n % NS. A push reads lines
    // ahead into the slots and sends them in order; a pull asks for them and
    // stores the answers as they come.
    typedef enum logic [2:0] { D_IDLE, D_PUSH, D_FLUSH, D_FWAIT, D_PULL, D_DRAIN } dst_e;
    dst_e        ds;
    logic [26:0] lines, ask, moved;              // total; asked for (read); sent or stored
    logic [57:0] src, dst;                       // first lines
    logic [63:0] tail;                           // byte mask of the last line
    logic [NS-1:0] sbusy, sfull;                 // slot waits for its line; holds it (push)
    logic [511:0]  sbuf [NS];
    logic [26:0]   sline [NS];
    logic [1:0]  d_gen;                          // tells this DMA's answers from an abandoned one's
    logic        bad;
    logic [31:0] d_timer;
    assign       d_busy = ds != D_IDLE;
    wire   [4:0] askn   = ask[4:0], movn = moved[4:0];

    // ---------------- completions coming back ----------------
    logic dc_take;                               // the DMA takes the completion at its peer's link
    wire  dc_mine  = d_busy && rcpl_valid[d_peer] && !rcpl[d_peer].tag[7] && rcpl[d_peer].tag[6:5] == d_gen;
    always_comb
        for (int d = 0; d < int'(ND); d++)
            rcpl_ready[d] = (2'(d) == d_peer && dc_mine) ? dc_take : 1'b1;     // stale ones are dropped
    link_cpl_t dc;
    assign     dc = rcpl[d_peer];
    wire [4:0] dcs = dc.tag[4:0];
    wire       wc_valid = w_wait && rcpl_valid[w_die] && rcpl[w_die].tag == {4'h8, w_seq};

    // ---------------- target side: the request at hand ----------------
    logic [1:0] trr, tsel, tsel_q;
    logic       tany, thold;                     // an unfinished request keeps its turn
    always_comb begin
        tany = 1'b0;
        tsel = trr;
        for (int i = int'(ND) - 1; i >= 0; i--)
            if (rreq_valid[trr + 2'(i)]) begin tany = 1'b1; tsel = trr + 2'(i); end
        if (thold) begin tany = 1'b1; tsel = tsel_q; end
    end
    link_req_t rq;
    assign rq = rreq[tsel];

    // may the peer do this
    logic mem_ok, reg_ok;
    always_comb begin
        mem_ok = 1'b0;
        for (int r = 0; r < int'(NR); r++)
            if (r_perm[r][4 + 32'(tsel)] && (rq.op == LK_MEM_WR ? r_perm[r][1] : r_perm[r][0]) &&
                rq.addr[63:6] >= r_base[r] && rq.addr[63:6] < r_limit[r]) mem_ok = 1'b1;
        /* verilator lint_off UNSIGNED */            // dies whose range starts at 0 or is empty
        if (!(rq.addr >= MEM_BASE && rq.addr - MEM_BASE < MEM_BYTES)) mem_ok = 1'b0;
        reg_ok = reg_peers[tsel] && rq.addr < REG_BYTES;
        /* verilator lint_on UNSIGNED */
    end
    wire is_mem = tany && (rq.op == LK_MEM_WR || rq.op == LK_MEM_RD);
    wire is_rgo = tany && (rq.op == LK_REG_WR || rq.op == LK_REG_RD);
    wire refuse = (is_mem && !mem_ok) || (is_rgo && !reg_ok);
    wire wants_slot = tany && (rq.op == LK_MEM_RD || rq.op == LK_REG_RD || rq.op == LK_FLUSH);

    // answers under way: a slot per read, filled in any order, sent as they fill
    logic [NS-1:0]      cbusy, cfull, cerr;
    logic [1:0]         cdie [NS];
    logic [7:0]         ctag [NS];
    logic [511:0]       cbuf [NS];
    logic [ND-1:0]      werr;                    // a write of this peer was refused since its last flush
    logic               cfree, csend;
    logic [4:0]         cnew, csel, crr;
    always_comb begin
        cfree = 1'b0;
        cnew  = '0;
        csend = 1'b0;
        csel  = '0;
        for (int k = int'(NS) - 1; k >= 0; k--) begin
            if (!cbusy[k]) begin cfree = 1'b1; cnew = 5'(k); end
            if (cfull[crr + 5'(k)] && tcpl_ready[cdie[crr + 5'(k)]]) begin csend = 1'b1; csel = crr + 5'(k); end
        end
        tcpl_valid = '0;
        if (csend) tcpl_valid[cdie[csel]] = 1'b1;
        tcpl.tag  = ctag[csel];
        tcpl.err  = cerr[csel];
        tcpl.data = cerr[csel] ? '1 : cbuf[csel];
    end

    // ---------------- memory port: the peers' request or the DMA's ----------------
    logic tm_req, dm_req, dm_we, mturn, mdma;
    assign tm_req = is_mem && mem_ok && (rq.op == LK_MEM_WR || cfree);
    wire   push_rd = ds == D_PUSH && ask != lines && !sbusy[askn] && !sfull[askn];
    wire   pull_wr = ds == D_PULL && dc_mine && !dc.err;
    assign dm_req = push_rd || pull_wr;
    assign dm_we  = pull_wr;
    assign mdma   = dm_req && (!tm_req || mturn);
    always_comb begin
        m_req   = tm_req || dm_req;
        m_we    = mdma ? dm_we : rq.op == LK_MEM_WR;
        m_id    = mdma ? {1'b0, askn} : {1'b1, cnew};
        m_addr  = {rq.addr[63:6], 6'd0};
        m_wline = mdma ? dc.data : rq.data;
        m_lmask = rq.mask;
        if (mdma) begin
            m_addr  = {pull_wr ? dst + 58'(sline[dcs]) : src + 58'(ask), 6'd0};
            m_lmask = (sline[dcs] + 27'd1 == lines) ? tail : '1;
        end
    end
    wire dm_acc = mdma && m_acc;
    wire tm_acc = tm_req && !mdma && m_acc;
    assign dc_take = ds == D_PULL ? (dc.err || dm_acc) : 1'b1;

    // ---------------- accelerator registers ----------------
    assign t_req   = is_rgo && reg_ok && (rq.op == LK_REG_WR || cfree);
    assign t_we    = rq.op == LK_REG_WR;
    assign t_off   = {rq.addr[63:3], 3'd0};
    assign t_wdata = rq.data[63:0];
    assign t_wmask = rq.mask[7:0];

    logic tdone;                                 // the request at hand is finished
    always_comb begin
        tdone = 1'b0;
        if (tany) begin
            if (refuse)      tdone = !wants_slot || cfree;
            else if (is_mem) tdone = tm_acc;
            else if (is_rgo) tdone = t_req && t_ack;
            else             tdone = rq.op != LK_FLUSH || cfree;
        end
        rreq_ready = '0;
        rreq_ready[tsel] = tdone;
    end

    // ---------------- DMA packets ----------------
    wire push_tx = ds == D_PUSH && sfull[movn] && moved != lines;
    wire pull_rq = ds == D_PULL && ask != lines && !sbusy[askn] && !bad;
    always_comb begin
        dt      = '0;
        dt.op   = LK_MEM_WR;
        dt.tag  = {1'b0, d_gen, askn};
        dt.addr = {dst + 58'(moved), 6'd0};
        dt.mask = (moved + 27'd1 == lines) ? tail : '1;
        dt.data = sbuf[movn];
        if (ds == D_FLUSH) dt.op = LK_FLUSH;
        if (ds == D_PULL) begin
            dt.op   = LK_MEM_RD;
            dt.addr = {src + 58'(ask), 6'd0};
        end
    end
    assign dt_valid = push_tx || pull_rq || ds == D_FLUSH;
    wire   dt_fire  = dt_valid && dt_ready;
    wire   stuck    = d_timer >= TIMEOUT || !up[d_peer];

    always_comb begin
        set    = '0;
        if (tdone && rq.op == LK_MSG) set[{1'b0, tsel}] = 1'b1;
        set[6] = tdone && refuse;
        set[7] = w_wait && !wc_valid && w_timer >= TIMEOUT;
    end

    always_ff @(posedge clk) begin
        if (m_rsp_valid && !m_rsp_id[5]) sbuf[m_rsp_id[4:0]] <= m_rsp_line;
        if (m_rsp_valid && m_rsp_id[5])  cbuf[m_rsp_id[4:0]] <= m_rsp_line;
        if (tdone && wants_slot && !is_mem) cbuf[cnew] <= {448'd0, t_rdata};
        if (tdone && wants_slot) begin
            cdie[cnew] <= tsel;
            ctag[cnew] <= rq.tag;
        end
        if (pull_rq && dt_fire) sline[askn] <= ask;
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pend <= '0; en <= '0; mbox <= '0; f_addr <= '0; f_info <= '0;
            reg_peers <= RESET_PEERS;
            r_base <= '0; r_limit <= '0; r_perm <= '0;
            if (RESET_PEERS != '0 && MEM_BYTES != '0) begin
                r_base[0]  <= MEM_BASE[63:6];
                r_limit[0] <= 58'((MEM_BASE + MEM_BYTES) >> 6);
                r_perm[0]  <= {1'b0, RESET_PEERS, 4'b0011};
            end
            d_src <= '0; d_dst <= '0; d_len <= '0; d_peer <= '0; d_done <= 1'b0; d_err <= 1'b0;
            w_wait <= 1'b0; w_seq <= '0; w_die <= '0; w_done <= 1'b0; w_data <= '0; w_timer <= '0;
            mturn <= 1'b0;
            trr <= '0; tsel_q <= '0; thold <= 1'b0;
            cbusy <= '0; cfull <= '0; cerr <= '0; crr <= '0; werr <= '0;
            ds <= D_IDLE; lines <= '0; ask <= '0; moved <= '0; src <= '0; dst <= '0; tail <= '0;
            sbusy <= '0; sfull <= '0; d_gen <= '0; bad <= 1'b0; d_timer <= '0;
        end else begin
            // ---- registers
            pend <= (reg_wr && roff == 16'h008) ? ((pend & ~s_wdata[7:0]) | set) : (pend | set);
            if (reg_wr) begin
                case (roff)
                    16'h010: en <= s_wdata[7:0];
                    16'h018: reg_peers <= s_wdata[3:0];
                    16'h100: if (!d_busy) d_src <= s_wdata;
                    16'h108: if (!d_busy) d_dst <= s_wdata;
                    16'h110: if (!d_busy) d_len <= s_wdata[31:0];
                    default: ;
                endcase
                if (is_rgn && !r_perm[rgn][8])
                    case (roff[4:3])
                        2'd0:    r_base[rgn]  <= s_wdata[63:6];
                        2'd1:    r_limit[rgn] <= s_wdata[63:6];
                        2'd2:    r_perm[rgn]  <= s_wdata[8:0];
                        default: ;
                    endcase
            end
            if (set[6] && !pend[6]) begin
                f_addr <= rq.addr;
                f_info <= {rq.op, 2'd0, tsel};
            end

            // ---- window reads
            if (s_ack) w_done <= 1'b0;
            if (go_s && is_win && !s_we) begin
                w_wait  <= 1'b1;
                w_die   <= s_die;
                w_timer <= '0;
            end else if (w_wait) begin
                w_timer <= w_timer + 32'd1;
                if (wc_valid || w_timer >= TIMEOUT || !up[w_die]) begin
                    w_wait <= 1'b0;
                    w_done <= 1'b1;
                    w_seq  <= w_seq + 4'd1;
                    w_data <= (wc_valid && !rcpl[w_die].err) ? rcpl[w_die].data[63:0] : '1;
                end
            end

            // ---- target side
            if (m_acc && m_req) mturn <= !mdma;
            thold  <= tany && !tdone;
            tsel_q <= tsel;
            if (tdone) begin
                trr <= tsel + 2'd1;
                if (rq.op == LK_MSG)   mbox[tsel] <= rq.data[63:0];
                if (rq.op == LK_FLUSH) werr[tsel] <= 1'b0;
                if (refuse && !wants_slot) werr[tsel] <= 1'b1;
                if (wants_slot) begin
                    cbusy[cnew] <= 1'b1;
                    cfull[cnew] <= !(is_mem && !refuse);
                    cerr[cnew]  <= refuse || (rq.op == LK_FLUSH && werr[tsel]);
                end
            end
            if (m_rsp_valid && m_rsp_id[5]) cfull[m_rsp_id[4:0]] <= 1'b1;
            if (csend) begin
                cbusy[csel] <= 1'b0;
                cfull[csel] <= 1'b0;
                crr         <= csel + 5'd1;
            end

            // ---- DMA
            if (dt_fire || dm_acc || dc_mine || m_rsp_valid || ds == D_IDLE) d_timer <= '0;
            else                                                            d_timer <= d_timer + 32'd1;
            if (m_rsp_valid && !m_rsp_id[5]) begin
                sbusy[m_rsp_id[4:0]] <= 1'b0;
                sfull[m_rsp_id[4:0]] <= ds == D_PUSH;
            end
            case (ds)
                D_IDLE: if (dma_go) begin
                    d_peer <= s_wdata[5:4];
                    d_done <= 1'b0;
                    d_err  <= 1'b0;
                    bad    <= 1'b0;
                    d_gen  <= d_gen + 2'd1;
                    src    <= d_src[63:6];
                    dst    <= d_dst[63:6];
                    lines  <= 27'((33'(d_len) + 33'd63) >> 6);
                    tail   <= (d_len[5:0] == '0) ? '1 : (64'd1 << d_len[5:0]) - 64'd1;
                    ask    <= '0;
                    moved  <= '0;
                    sbusy  <= '0;
                    sfull  <= '0;
                    if (d_src[5:0] != '0 || d_dst[5:0] != '0 || d_len == '0 || !up[s_wdata[5:4]] || MEM_BYTES == '0) begin
                        d_done  <= 1'b1;
                        d_err   <= 1'b1;
                        pend[5] <= 1'b1;
                    end else ds <= s_wdata[1] ? D_PULL : D_PUSH;
                end
                D_PUSH: begin
                    if (push_rd && dm_acc) begin sbusy[askn] <= 1'b1; ask <= ask + 27'd1; end
                    if (push_tx && dt_fire) begin
                        sfull[movn] <= 1'b0;
                        moved       <= moved + 27'd1;
                        if (moved + 27'd1 == lines) ds <= D_FLUSH;
                    end
                end
                D_FLUSH: if (dt_fire) ds <= D_FWAIT;
                D_FWAIT: if (dc_mine) begin
                    ds      <= D_IDLE;
                    d_done  <= 1'b1;
                    d_err   <= dc.err;
                    pend[4] <= 1'b1;
                    if (dc.err) pend[5] <= 1'b1;
                end
                D_PULL: begin
                    if (pull_rq && dt_fire) begin sbusy[askn] <= 1'b1; ask <= ask + 27'd1; end
                    if (dc_mine && dc_take) begin
                        sbusy[dcs] <= 1'b0;
                        moved      <= moved + 27'd1;
                        if (dc.err) bad <= 1'b1;
                    end
                    if (sbusy == '0 && (moved == lines || bad) && !(pull_rq && dt_fire)) begin
                        ds <= D_IDLE; d_done <= 1'b1; d_err <= bad; pend[4] <= 1'b1;
                        if (bad) pend[5] <= 1'b1;
                    end
                end
                default: if (sbusy == '0) begin          // D_DRAIN: this die's memory still owes lines
                    ds <= D_IDLE; d_done <= 1'b1; d_err <= 1'b1; pend[5:4] <= 2'b11;
                end
            endcase
            // the link went away or nothing moves: give up
            if (d_busy && ds != D_DRAIN && stuck) begin
                ds <= D_DRAIN;
                if (ds == D_PULL) sbusy <= '0;           // those were owed by the peer
            end
        end
    end

    wire unused_ok = &{1'b0, s_addr[2:0], rq.addr[2:0], dc.tag, LINK_REGS[15:0]};
endmodule : die_port
