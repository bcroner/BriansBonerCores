// BriansRISCV-256 die crossbar: every core's tile port to the L3 slices and
// the devices.
//
// Masters are the tiles and the die's link port (one transaction in flight each, tile bus protocol:
// hold the request until gnt; read data arrives in the gnt cycle). Memory is
// interleaved by 64-byte line over NS L3 slices (line % NS), each behind a
// request queue.
//
// Per cycle:
//   * every slice queue accepts one request (round robin among the masters
//     that want it), so up to NS requests are accepted at once;
//   * at most K of them are stores (rotating priority over the slices). The
//     accepted stores are the K snoop lanes: they are broadcast to every
//     tile's L1s in the cycle they are accepted, which is also the cycle they
//     take their place in their slice's queue. Since a slice answers in queue
//     order, every core sees every store at the same point, and a refill that
//     overlaps a store to its line is dropped by the L1 (see l1d_cache.sv).
//     Stores are posted: granted when accepted.
//   * one request to the devices (MMIO) is accepted at a time.
//
// Atomics (bus_atom / bus_amo from the tiles):
//   * LR is a read; when it is accepted the master's reservation is set on
//     its line.
//   * SC is checked against the reservation when it is accepted: if it still
//     holds, the SC is a store like any other (a snoop lane, posted, answer
//     0); if not, it is answered at once with 1 and goes nowhere.
//   * every other AMO goes to its slice (at most one AMO is accepted per
//     cycle die-wide), which performs it on the line and answers with the old
//     value; in the cycle it is accepted, its line is invalidated in every
//     tile (the AMO lane).
// Split line reads (m_split, from the tiles' L2s and the link port): m_acc when a
// slice queue takes the request, the line later on m_rsp_* with its id. A
// master may have many in flight, to any slices, and gets one answer per
// cycle; a slice holds an answer that has to wait. The rule that keeps the
// caches coherent is unchanged: a read sees exactly the stores accepted before
// it, and whoever waits for it watches the snoop lanes meanwhile.
//
// Whole-line writes (the link port's DMA) use the AMO lane: at most one AMO or
// line write is accepted per cycle die-wide, and every tile drops the line.
//
//   * an accepted store or AMO to a reserved line clears the reservation; any
//     SC clears its own master's.
module cpu_xbar #(
    parameter int unsigned M         = 256,        // masters
    parameter int unsigned NS        = 128,        // L3 slices (power of 2)
    parameter int unsigned K         = 8,          // store snoop lanes
    parameter int unsigned QD        = 8,          // queue depth per slice
    parameter int unsigned CAW       = 28,         // slice line-address width
    parameter logic [63:0] RAM_BASE  = 64'h8000_0000,
    parameter logic [63:0] RAM_BYTES = 64'h8_0000_0000,
    parameter int unsigned IDB       = 6,          // id of a split read
    localparam int unsigned TW       = (M > 1) ? $clog2(M) : 1,
    localparam int unsigned STW      = TW + 1 + IDB,   // slice tag: {split, id, master}
    localparam int unsigned CB       = (NS > 1) ? $clog2(NS) : 1,
    localparam int unsigned KB       = $clog2(K + 1),
    localparam int unsigned LB       = (K > 1) ? $clog2(K) : 1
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
    // store snoop lanes, to every tile
    output logic [K-1:0]          snp_valid,
    output logic [K-1:0][63:0]    snp_addr,
    output logic [K-1:0][63:0]    snp_wdata,
    output logic [K-1:0][7:0]     snp_wmask,
    // AMO lane: the line of the accepted AMO, invalidated in every tile
    output logic                  inv_valid,
    output logic [63:0]           inv_addr,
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
    logic [M-1:0]         is_wide, on_inv;       // whole-line write; uses the AMO lane
    logic [M-1:0]         is_lr, is_sc, is_amo, sc_ok, sc_fail, st;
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
            sc_ok[m]   = res_v[m] && res_line[m] == m_addr[m][63:6];
            sc_fail[m] = m_req[m] && !inflight[m] && is_sc[m] && !sc_ok[m];
            st[m]      = m_we[m] || is_sc[m];            // posted store (SC: when it holds)
            elig_h[m]  = m_req[m] && !inflight[m] && tgt_hbm[m] && !q_full[tgt_ch[m]] && !sc_fail[m];
            elig_io[m] = m_req[m] && !inflight[m] && !tgt_hbm[m] && !io_busy && !io_req_r && !m_atom[m];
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

    // ---------------- at most K stores and one AMO ----------------
    logic [CB-1:0]         wrr;          // slice that has first claim on a lane
    logic [NS-1:0]         acc;
    logic [K-1:0][CB-1:0]  lane_s;
    logic [KB-1:0]         nst;
    logic                  amo_any;
    logic [CB-1:0]         amo_s;
    always_comb begin
        acc     = '0;
        lane_s  = '0;
        nst     = '0;
        amo_any = 1'b0;
        amo_s   = '0;
        for (int j = 0; j < int'(NS); j++) begin
            logic [CB-1:0] s;
            s = CB'(32'(wrr) + 32'(j));
            if (win_any[s]) begin
                if (on_inv[win[s]]) begin
                    if (!amo_any) begin
                        acc[s]  = 1'b1;
                        amo_any = 1'b1;
                        amo_s   = s;
                    end
                end else if (!st[win[s]]) acc[s] = 1'b1;
                else if (32'(nst) < 32'(K)) begin
                    acc[s]         = 1'b1;
                    lane_s[LB'(nst)] = s;
                    nst            = nst + 1'b1;
                end
            end
        end
    end
    assign inv_valid = amo_any;
    assign inv_addr  = {m_addr[win[amo_s]][63:6], 6'd0};

    always_comb
        for (int k = 0; k < int'(K); k++) begin
            snp_valid[k] = 32'(k) < 32'(nst);
            snp_addr[k]  = m_addr[win[lane_s[k]]];
            snp_wdata[k] = m_wdata[win[lane_s[k]]];
            snp_wmask[k] = m_wmask[win[lane_s[k]]];
        end

    // ---------------- slice queues ----------------
    genvar gs;
    generate
        for (gs = 0; gs < NS; gs++) begin : gen_q
            logic [63:0] off;
            assign off = m_addr[win[gs]] - RAM_BASE;
            /* verilator lint_off UNUSEDSIGNAL */
            wire [63:0] caddr = off >> (6 + CB);
            /* verilator lint_on UNUSEDSIGNAL */
            hbm_queue #(.QD(QD), .CAW(CAW), .TW(STW), .XW(6)) u_q (
                .clk(clk), .rst_n(rst_n),
                .push(acc[gs]), .full(q_full[gs]),
                .in_we(st[win[gs]] || is_amo[win[gs]]), .in_addr(caddr[CAW-1:0]),
                .in_data(is_wide[win[gs]] ? x_wline : {8{m_wdata[win[gs]]}}),
                .in_mask(is_wide[win[gs]] ? x_lmask : 64'(m_wmask[win[gs]]) << (8 * 32'(m_addr[win[gs]][5:3]))),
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
                hit = amo_any && res_line[m] == m_addr[win[amo_s]][63:6];
                for (int k = 0; k < int'(K); k++)
                    if (snp_valid[k] && res_line[m] == snp_addr[k][63:6]) hit = 1'b1;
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
                if (acc[s]) begin
                    rr[s] <= addm(win[s], 1);
                    if (!st[win[s]] && !m_split[win[s]]) begin       // reads, LR, AMOs wait for the slice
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
            if (acc[s] && st[win[s]]) begin                         // posted store (and SC)
                m_gnt[win[s]]   = 1'b1;
                m_rdata[win[s]] = 64'd0;
            end
        for (int m = 0; m < int'(M); m++)
            if (sc_fail[m]) begin                                    // failed SC: answer 1
                m_gnt[m]   = 1'b1;
                m_rdata[m] = (m_wmask[m] == 8'hFF) ? 64'd1 : 64'h0000_0001_0000_0001;
            end
        if (io_ack) m_gnt[io_tag] = 1'b1;
        for (int s = 0; s < int'(NS); s++)
            if (s_rsp_valid[s] && !s_rsp_tag[s][STW-1]) begin
                m_gnt[s_mst[s]]   = 1'b1;
                m_rline[s_mst[s]] = s_rsp_rdata[s];
                m_rdata[s_mst[s]] = s_rsp_rdata[s][64 * 32'(wsel[s_mst[s]]) +: 64];
            end
    end

    // ---------------- split reads ----------------
    always_comb begin
        m_acc       = '0;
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
