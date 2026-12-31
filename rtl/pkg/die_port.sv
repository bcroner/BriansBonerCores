// A die's port to the other three dies of the package.
//
//   * registers: doorbells, mailboxes, interrupt, DMA engine
//   * a window onto each peer's accelerator registers
//   * a DMA engine: push (this die's memory -> peer) or pull (peer -> here)
//   * the target side: performs the peers' requests on this die's memory and
//     accelerator registers, one at a time, in order
//
// Local register map (LINK_REGS = 0x3000_0000; d = die: 0 CPU, 1 AGI,
// 2 Supercompute, 3 BriansArch):
//   0x000         INFO: [1:0] this die, [7:4] links that are up
//   0x008         IRQ_PEND, write 1 to clear: [3:0] doorbell from die d,
//                 [4] DMA done, [5] DMA error, [6] a peer asked for an address
//                 this die does not have, [7] a window read timed out
//   0x010         IRQ_EN
//   0x020 + 8d    DOORBELL d: write sends the 64-bit value to die d
//   0x040 + 8d    MAILBOX d: the last value die d sent (a newer one replaces it)
//   0x100         DMA_SRC   0x108  DMA_DST   (64-byte aligned)
//   0x110         DMA_LEN   (bytes; the last line may be partial)
//   0x118         DMA_CTRL: write [0] start, [1] 0 push / 1 pull, [5:4] peer;
//                 read [0] busy, [1] done, [2] error
// Peer windows: 0x4000_0000 + d * 0x1000_0000, the peer's accelerator
// registers from offset 0. A write is posted; a read waits for the answer.
// This die's own number stands for the second package: a doorbell from it sets
// that bit and mailbox, and on the CPU die, which holds the link to it, the own
// window and DMA peer lead there (pkg_gateway.sv).
// An access to a window that leads nowhere, to a link that is down, or one that times
// out reads all ones, as on PCIe.
//
// A push is done when a read of its last line has come back, so its data is
// in the peer's memory by then. Links carry physical addresses and the target
// side checks only that they exist: the four dies trust each other.
module die_port
    import die_link_pkg::*;
#(
    parameter logic [1:0]  SELF      = 2'd0,
    parameter logic [63:0] MEM_BASE  = 64'h8000_0000,
    parameter logic [63:0] MEM_BYTES = 64'h0,          // 0: this die has no memory port
    parameter logic [63:0] REG_BYTES = 64'h0,          // size of the accelerator registers
    parameter logic [63:0] LINK_REGS = 64'h3000_0000,
    parameter int unsigned TIMEOUT   = 1 << 20
)(
    input  logic                  clk,
    input  logic                  rst_n,
    input  logic [ND-1:0]         link_up,             // own entry: package 2 is there and this die is the way to it
    // links (index: the peer's die number; the own entry leads to the gateway)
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
    // this die's memory: 64-byte lines (held until gnt)
    output logic                  m_req,
    output logic                  m_we,
    output logic [63:0]           m_addr,
    output logic [511:0]          m_wline,
    output logic [63:0]           m_lmask,
    input  logic                  m_gnt,
    input  logic [511:0]          m_rline,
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
    wire [ND-1:0] up = link_up;

    // ---------------- registers ----------------
    logic [7:0]             pend, en, set;
    logic [ND-1:0][63:0]    mbox;
    logic [63:0]            d_src, d_dst;
    logic [31:0]            d_len;
    logic                   d_pull, d_busy, d_done, d_err;
    logic [1:0]             d_peer;
    assign irq = |(pend & en);

    wire        is_reg = s_addr[63:16] == LINK_REGS[63:16];
    wire [15:0] roff   = s_addr[15:0];
    wire        is_db  = is_reg && s_we && roff >= 16'h020 && roff < 16'h040;
    wire        is_win = s_addr[63:30] == 34'd1;                       // 0x4000_0000 .. 0x7FFF_FFFF
    wire [1:0]  s_die  = is_win ? s_addr[29:28] : roff[4:3];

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
                case (roff)
                    16'h000: s_rdata = {56'd0, up, 2'd0, SELF};
                    16'h008: s_rdata = 64'(pend);
                    16'h010: s_rdata = 64'(en);
                    16'h040, 16'h048, 16'h050, 16'h058: s_rdata = mbox[roff[4:3]];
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

    // ---------------- completions coming back ----------------
    logic [6:0] d_gen;                           // tag of this DMA's reads
    logic       dc_ready;                        // the DMA can take a completion
    always_comb
        for (int d = 0; d < int'(ND); d++)
            rcpl_ready[d] = rcpl[d].tag[7] || !d_busy || rcpl[d].tag[6:0] != d_gen ||
                            2'(d) != d_peer || dc_ready;
    wire       dc_valid = d_busy && rcpl_valid[d_peer] && !rcpl[d_peer].tag[7] && rcpl[d_peer].tag[6:0] == d_gen;
    link_cpl_t dc;
    assign     dc = rcpl[d_peer];
    wire       wc_valid = w_wait && rcpl_valid[w_die] && rcpl[w_die].tag == {4'h8, w_seq};

    // ---------------- memory port: the target side and the DMA take turns ----------------
    logic         tm_req, tm_we, dm_req, dm_we, mb, mown, mpick, mlast;
    logic [63:0]  dm_addr, dm_mask;
    logic [511:0] dbuf;
    link_req_t    q;                             // the request being performed for a peer
    assign mpick   = mb ? mown : (dm_req && (!tm_req || !mlast));       // 1: DMA
    assign m_req   = mpick ? dm_req : tm_req;
    assign m_we    = mpick ? dm_we  : tm_we;
    assign m_addr  = mpick ? dm_addr : {q.addr[63:6], 6'd0};
    assign m_wline = mpick ? dbuf : q.data;
    assign m_lmask = mpick ? dm_mask : q.mask;
    wire   dm_gnt  = mpick && m_gnt;
    wire   tm_gnt  = !mpick && m_gnt;

    // ---------------- target side ----------------
    typedef enum logic [1:0] { T_IDLE, T_MEM, T_REG, T_CPL } tst_e;
    tst_e       ts;
    logic [1:0] qd, trr, tsel;
    logic       tany;
    always_comb begin
        tany = 1'b0;
        tsel = trr;
        for (int i = int'(ND) - 1; i >= 0; i--)
            if (rreq_valid[trr + 2'(i)]) begin tany = 1'b1; tsel = trr + 2'(i); end
        rreq_ready = '0;
        if (ts == T_IDLE && tany) rreq_ready[tsel] = 1'b1;
    end
    link_req_t rq;
    assign rq = rreq[tsel];
    wire [1:0] bell = (rq.tag == TAG_PKG2) ? SELF : tsel;     // package 2 uses this die's own number
    /* verilator lint_off UNSIGNED */            // dies whose range starts at 0 or is empty
    wire   rq_mem_ok = rq.addr >= MEM_BASE && rq.addr - MEM_BASE < MEM_BYTES;
    wire   rq_reg_ok = rq.addr < REG_BYTES;
    /* verilator lint_on UNSIGNED */
    assign tm_req  = ts == T_MEM;
    assign tm_we   = q.op == LK_MEM_WR;
    assign t_req   = ts == T_REG;
    assign t_we    = q.op == LK_REG_WR;
    assign t_off   = {q.addr[63:3], 3'd0};
    assign t_wdata = q.data[63:0];
    assign t_wmask = q.mask[7:0];
    always_comb begin
        tcpl_valid = '0;
        if (ts == T_CPL) tcpl_valid[qd] = 1'b1;
    end

    // ---------------- DMA ----------------
    typedef enum logic [2:0] { D_IDLE, D_READ, D_SEND, D_FLUSH, D_FWAIT, D_PULL, D_STORE } dst_e;
    dst_e        ds;
    logic [31:0] left, ask_left;                 // bytes still to move; to ask for (pull)
    logic [63:0] src, dst;
    logic [3:0]  outst;                          // pull reads in flight
    logic        bad;
    logic [31:0] d_timer;
    logic [63:0] lmask;
    always_comb begin
        lmask = '1;
        if (left < 32'd64) lmask = (64'd1 << left[5:0]) - 64'd1;
    end
    wire ask = (ds == D_PULL || ds == D_STORE) && ask_left != '0 && outst < 4'd8 && !bad;
    always_comb begin
        dt      = '0;
        dt.tag  = {1'b0, d_gen};
        dt.data = dbuf;
        dt.op   = LK_MEM_RD;
        dt.addr = src;
        dt.mask = '1;
        case (ds)
            D_SEND:  begin dt.op = LK_MEM_WR; dt.addr = dst; dt.mask = lmask; end
            D_FLUSH: dt.addr = dst - 64'd64;
            default: ;
        endcase
    end
    assign dt_valid = ds == D_SEND || ds == D_FLUSH || ask;
    assign dm_req   = ds == D_READ || ds == D_STORE;
    assign dm_we    = ds == D_STORE;
    assign dm_addr  = dm_we ? dst : src;
    assign dm_mask  = lmask;
    assign dc_ready = ds == D_FWAIT || ds == D_PULL;
    assign d_busy   = ds != D_IDLE;
    wire   dt_fire  = dt_valid && dt_ready;
    wire   stuck    = d_timer >= TIMEOUT || !up[d_peer];
    wire [31:0] next_left = (left > 32'd64) ? left - 32'd64 : 32'd0;

    always_comb begin
        set    = '0;
        if (rreq_valid[tsel] && rreq_ready[tsel]) begin
            if (rq.op == LK_MSG) set[{1'b0, bell}] = 1'b1;
            else if ((rq.op inside {LK_MEM_WR, LK_MEM_RD}) ? !rq_mem_ok : !rq_reg_ok) set[6] = 1'b1;
        end
        set[7] = w_wait && !wc_valid && w_timer >= TIMEOUT;
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pend <= '0; en <= '0; mbox <= '0;
            d_src <= '0; d_dst <= '0; d_len <= '0; d_pull <= 1'b0; d_peer <= '0; d_done <= 1'b0; d_err <= 1'b0;
            w_wait <= 1'b0; w_seq <= '0; w_die <= '0; w_done <= 1'b0; w_data <= '0; w_timer <= '0;
            mb <= 1'b0; mown <= 1'b0; mlast <= 1'b0;
            ts <= T_IDLE; q <= '0; qd <= '0; trr <= '0; tcpl <= '0;
            ds <= D_IDLE; left <= '0; ask_left <= '0; src <= '0; dst <= '0; outst <= '0; bad <= 1'b0;
            d_gen <= '0; d_timer <= '0; dbuf <= '0;
        end else begin
            // ---- registers
            pend <= (reg_wr && roff == 16'h008) ? ((pend & ~s_wdata[7:0]) | set) : (pend | set);
            if (reg_wr)
                case (roff)
                    16'h010: en <= s_wdata[7:0];
                    16'h100: if (!d_busy) d_src <= s_wdata;
                    16'h108: if (!d_busy) d_dst <= s_wdata;
                    16'h110: if (!d_busy) d_len <= s_wdata[31:0];
                    default: ;
                endcase

            // ---- window reads
            if (s_ack) w_done <= 1'b0;
            if (go_s && is_win && !s_we) begin
                w_wait  <= 1'b1;
                w_die   <= s_die;
                w_timer <= '0;
            end else if (w_wait) begin
                w_timer <= w_timer + 32'd1;
                if (wc_valid || w_timer >= TIMEOUT) begin
                    w_wait <= 1'b0;
                    w_done <= 1'b1;
                    w_seq  <= w_seq + 4'd1;
                    w_data <= (wc_valid && !rcpl[w_die].err) ? rcpl[w_die].data[63:0] : '1;
                end
            end

            // ---- memory port owner
            if (m_req && m_gnt) begin mb <= 1'b0; mlast <= mpick; end
            else if (m_req)     begin mb <= 1'b1; mown  <= mpick; end

            // ---- target side
            case (ts)
                T_IDLE: if (tany) begin
                    q        <= rq;
                    qd       <= tsel;
                    trr      <= tsel + 2'd1;
                    tcpl.tag <= rq.tag;
                    tcpl.err <= 1'b0;
                    case (rq.op)
                        LK_MSG: mbox[bell] <= rq.data[63:0];
                        LK_MEM_WR, LK_MEM_RD:
                            if (rq_mem_ok) ts <= T_MEM;
                            else if (rq.op == LK_MEM_RD) begin tcpl.err <= 1'b1; tcpl.data <= '1; ts <= T_CPL; end
                        default:
                            if (rq_reg_ok) ts <= T_REG;
                            else if (rq.op == LK_REG_RD) begin tcpl.err <= 1'b1; tcpl.data <= '1; ts <= T_CPL; end
                    endcase
                end
                T_MEM: if (tm_gnt) begin
                    tcpl.data <= m_rline;
                    ts        <= tm_we ? T_IDLE : T_CPL;
                end
                T_REG: if (t_ack) begin
                    tcpl.data <= {448'd0, t_rdata};
                    ts        <= t_we ? T_IDLE : T_CPL;
                end
                default: if (tcpl_ready[qd]) ts <= T_IDLE;
            endcase

            // ---- DMA
            if (dt_fire || dc_valid || dm_gnt || ds == D_IDLE) d_timer <= '0;
            else                                               d_timer <= d_timer + 32'd1;
            if (ask && dt_fire) begin
                src      <= src + 64'd64;
                ask_left <= (ask_left > 32'd64) ? ask_left - 32'd64 : 32'd0;
            end
            outst <= outst + 4'(ask && dt_fire) - 4'(ds == D_PULL && dc_valid);
            case (ds)
                D_IDLE: if (dma_go) begin
                    d_pull   <= s_wdata[1];
                    d_peer   <= s_wdata[5:4];
                    d_done   <= 1'b0;
                    d_err    <= 1'b0;
                    bad      <= 1'b0;
                    d_gen    <= d_gen + 7'd1;
                    outst    <= '0;
                    src      <= d_src;
                    dst      <= d_dst;
                    left     <= d_len;
                    ask_left <= d_len;
                    if (d_src[5:0] != '0 || d_dst[5:0] != '0 || d_len == '0 || !up[s_wdata[5:4]] || MEM_BYTES == '0) begin
                        d_done  <= 1'b1;
                        d_err   <= 1'b1;
                        pend[5] <= 1'b1;
                    end else ds <= s_wdata[1] ? D_PULL : D_READ;
                end
                D_READ: if (dm_gnt) begin dbuf <= m_rline; ds <= D_SEND; end
                D_SEND: if (dt_fire) begin
                    src  <= src + 64'd64;
                    dst  <= dst + 64'd64;
                    left <= next_left;
                    ds   <= (next_left == '0) ? D_FLUSH : D_READ;
                end
                D_FLUSH: if (dt_fire) ds <= D_FWAIT;
                D_FWAIT: if (dc_valid) begin
                    ds      <= D_IDLE;
                    d_done  <= 1'b1;
                    d_err   <= dc.err;
                    pend[4] <= 1'b1;
                    if (dc.err) pend[5] <= 1'b1;
                end
                D_PULL:
                    if (dc_valid) begin
                        if (dc.err || bad) begin             // stop asking, drain what is in flight
                            bad <= 1'b1;
                            if (outst == 4'd1 && !(ask && dt_fire)) begin
                                ds <= D_IDLE; d_done <= 1'b1; d_err <= 1'b1; pend[5:4] <= 2'b11;
                            end
                        end else begin dbuf <= dc.data; ds <= D_STORE; end
                    end else if (bad && outst == '0) begin
                        ds <= D_IDLE; d_done <= 1'b1; d_err <= 1'b1; pend[5:4] <= 2'b11;
                    end
                D_STORE: if (dm_gnt) begin
                    dst  <= dst + 64'd64;
                    left <= next_left;
                    if (next_left == '0) begin ds <= D_IDLE; d_done <= 1'b1; pend[4] <= 1'b1; end
                    else ds <= D_PULL;
                end
                default: ds <= D_IDLE;
            endcase
            // the link went away: give up, unless a memory access must finish first
            if (d_busy && stuck && !dm_req) begin
                ds <= D_IDLE; d_done <= 1'b1; d_err <= 1'b1; pend[5:4] <= 2'b11;
            end
        end
    end

    wire unused_ok = &{1'b0, d_pull, s_addr[2:0], q.addr[2:0], q.tag, dc.tag, LINK_REGS[15:0]};
endmodule : die_port
