// One L3 slice: a write-back, set-associative cache in front of one HBM
// pseudo-channel, with several misses in flight.
//
// The fabric interleaves memory by 64-byte line over the pseudo-channels, so
// slice c caches exactly the lines that live on channel c, and every bus
// master (CPU, RZN engine, graph engine) reaches memory through it: the L3 is
// the point where they all agree.
//
// Requests are looked up in arrival order, up to one per cycle:
//   read hit    answered in the cycle after the lookup
//   write hit   merges the bytes, marks the line dirty (writes are posted)
//   miss        takes one of NMSHR miss slots, which writes the victim back if
//               it is dirty, reads the line (not for a write of the whole line)
//               and finishes the request when the line is here. Meanwhile the
//               requests behind it go on: hits, and misses of other lines
//   atomic      (in_amo, CPU die) a write whose data is the AMO's result on
//               the old value; answered with the old line
// Order is kept per line. A write to a line whose miss is under way is merged
// into the slot, to be applied after the request that missed; any other
// request to that line waits for it, and those behind it wait too. Answers to
// different lines can come in any order: they carry the request's tag.
//
// Memory may answer the slots in any order (hbm_tag is the slot), but must keep
// the order of a write and a read of one line. Replacement: round robin per
// set. Tags and data are synchronous-read arrays with one write per cycle, the
// shape an SRAM compiler macro takes.
module l3_slice #(
    parameter int unsigned SETS  = 1024,      // power of 2
    parameter int unsigned WAYS  = 4,
    parameter int unsigned CAW   = 28,        // channel line-address width
    parameter int unsigned TW    = 3,         // fabric tag width
    parameter int unsigned NMSHR = 8,         // misses in flight, power of 2
    localparam int unsigned MB  = $clog2(NMSHR),
    localparam int unsigned SB  = $clog2(SETS),
    localparam int unsigned WB  = (WAYS > 1) ? $clog2(WAYS) : 1,
    localparam int unsigned TGB = CAW - SB
)(
    input  logic            clk,
    input  logic            rst_n,
    // requests from the fabric's channel queue
    input  logic            in_valid,
    output logic            in_ready,
    input  logic            in_we,
    input  logic [CAW-1:0]  in_addr,
    input  logic [511:0]    in_wdata,
    input  logic [63:0]     in_wmask,
    input  logic [TW-1:0]   in_tag,
    input  logic [5:0]      in_amo,       // {atomic, funct5}; in_we is 1
    // answers to the fabric
    output logic            out_rsp_valid,
    input  logic            out_rsp_ready,
    output logic [TW-1:0]   out_rsp_tag,
    output logic [511:0]    out_rsp_rdata,
    // the HBM pseudo-channel
    output logic            hbm_valid,
    input  logic            hbm_ready,
    output logic            hbm_we,
    output logic [CAW-1:0]  hbm_addr,
    output logic [511:0]    hbm_wdata,
    output logic [63:0]     hbm_wmask,
    output logic [MB-1:0]   hbm_tag,
    input  logic            hbm_rsp_valid,
    input  logic [MB-1:0]   hbm_rsp_tag,
    input  logic [511:0]    hbm_rsp_rdata
);
    localparam int unsigned XB = $clog2(SETS * WAYS);
    function automatic logic [XB-1:0] slot(input logic [SB-1:0] s, input logic [WB-1:0] w);
        return XB'(32'(s) * WAYS + 32'(w));
    endfunction

    // arrays (one entry per set and way)
    logic [TGB-1:0]          tag_mem  [SETS * WAYS];
    logic [511:0]            data_mem [SETS * WAYS];
    logic [SETS*WAYS-1:0]    valid, dirty;
    logic [SETS-1:0][WB-1:0] rr;          // next victim of each set

    // ---------------- the request being looked up ----------------
    logic           r_v, r_fresh;         // rd_* hold its set as it is now
    logic           r_we;
    logic [CAW-1:0] r_addr;
    logic [511:0]   r_wdata;
    logic [63:0]    r_wmask;
    logic [TW-1:0]  r_tag;
    logic [5:0]     r_amo;
    wire  [SB-1:0]  r_set = r_addr[SB-1:0];
    wire  [TGB-1:0] r_tg  = r_addr[CAW-1:SB];
    logic           r_done;               // it leaves in this cycle
    logic [TGB-1:0] rd_tag  [WAYS];
    logic [511:0]   rd_data [WAYS];

    // ---------------- miss slots ----------------
    logic [NMSHR-1:0]          m_v, m_ev, m_rd, m_ok;       // in use; victim to write; line to read; line here
    logic [NMSHR-1:0][CAW-1:0] m_addr;
    logic [NMSHR-1:0][TGB-1:0] m_vtg;                       // the victim's tag (its set is the line's)
    logic [NMSHR-1:0][WB-1:0]  m_way;
    logic [NMSHR-1:0]          m_ans;                       // the request wants an answer
    logic [NMSHR-1:0][TW-1:0]  m_tag;
    logic [NMSHR-1:0][5:0]     m_amo;
    logic [NMSHR-1:0][63:0]    m_wmask;
    logic [511:0]              m_wdata [NMSHR];
    logic [511:0]              m_line  [NMSHR];             // the victim, later the line

    // ---------------- lookup ----------------
    logic          hit, m_hit, ev_hit, m_free, way_ok;
    logic [WB-1:0] hway, vway;
    logic [MB-1:0] m_idx, m_new;
    logic [WAYS-1:0] held;                                  // ways of this set that wait for a line
    always_comb begin
        hit  = 1'b0;
        hway = '0;
        for (int w = 0; w < int'(WAYS); w++)
            if (valid[slot(r_set, WB'(w))] && rd_tag[w] == r_tg && !hit) begin
                hit  = 1'b1;
                hway = WB'(w);
            end
        m_hit = 1'b0; m_idx = '0; ev_hit = 1'b0; m_free = 1'b0; m_new = '0; held = '0;
        for (int k = 0; k < int'(NMSHR); k++) begin
            if (m_v[k] && m_addr[k] == r_addr) begin m_hit = 1'b1; m_idx = MB'(k); end
            if (m_v[k] && m_ev[k] && {m_vtg[k], m_addr[k][SB-1:0]} == r_addr) ev_hit = 1'b1;
            if (m_v[k] && m_addr[k][SB-1:0] == r_set) held[m_way[k]] = 1'b1;
            if (!m_v[k]) begin m_free = 1'b1; m_new = MB'(k); end
        end
        // the next way in turn that is not waiting for a line
        vway   = rr[r_set];
        way_ok = 1'b0;
        for (int i = 0; i < int'(WAYS); i++) begin
            int unsigned w;
            w = 32'(rr[r_set]) + i;
            if (w >= WAYS) w = w - WAYS;
            if (!way_ok && !held[WB'(w)]) begin way_ok = 1'b1; vway = WB'(w); end
        end
    end
    wire v_dirty = valid[slot(r_set, vway)] && dirty[slot(r_set, vway)];
    wire r_full  = r_we && !r_amo[5] && &r_wmask;           // a write of the whole line
    wire r_ans   = !r_we || r_amo[5];

    // ---------------- a slot that can finish goes first ----------------
    wire           o_free = !out_rsp_valid || out_rsp_ready;
    logic          f_v;
    logic [MB-1:0] f_i;
    always_comb begin
        f_v = 1'b0;
        f_i = '0;
        for (int k = 0; k < int'(NMSHR); k++)
            if (m_v[k] && m_ok[k] && !m_ev[k] && (!m_ans[k] || o_free)) begin
                f_v = 1'b1;
                f_i = MB'(k);
            end
    end
    wire [SB-1:0] f_set = m_addr[f_i][SB-1:0];

    // what the request does in this cycle
    logic do_hit, do_merge, do_full, do_miss;
    always_comb begin
        do_hit = 1'b0; do_merge = 1'b0; do_full = 1'b0; do_miss = 1'b0;
        if (r_v && r_fresh && !f_v) begin
            if (m_hit)       do_merge = !r_ans && !m_amo[m_idx][5];
            else if (ev_hit) ;                                              // its old copy is not yet in memory
            else if (hit)    do_hit = !r_ans || o_free;
            else if (r_full && way_ok && !v_dirty) do_full = 1'b1;
            else             do_miss = m_free && way_ok;
        end
        r_done = do_hit || do_merge || do_full || do_miss;
    end
    assign in_ready = !r_v || r_done;

    wire          wr_en   = f_v || do_full || (do_hit && r_we);
    // ---------------- the write of this cycle: old line, new bytes ----------------
    logic [511:0]  line, merged, wsrc, w_data;
    logic [63:0]   w_mask;
    logic [5:0]    w_amo;
    always_comb begin
        line   = f_v ? m_line[f_i]  : do_hit ? rd_data[hway] : '0;
        w_data = f_v ? m_wdata[f_i] : r_wdata;
        w_mask = f_v ? m_wmask[f_i] : r_we ? r_wmask : '0;
        w_amo  = f_v ? m_amo[f_i]   : r_amo;
    end

    // AMO: on the doubleword the mask selects; a 4-byte mask is a .W operation
    function automatic logic [63:0] amo_op(input logic [4:0] f, input logic w, input logic [63:0] a,
                                           input logic [63:0] b);
        logic signed [63:0] sa, sb;
        logic [63:0]        ua, ub;
        sa = w ? {{32{a[31]}}, a[31:0]} : a;
        sb = w ? {{32{b[31]}}, b[31:0]} : b;
        ua = w ? {32'd0, a[31:0]} : a;
        ub = w ? {32'd0, b[31:0]} : b;
        case (f)
            5'b00001: return b;                                    // swap
            5'b00000: return a + b;                                // add
            5'b00100: return a ^ b;                                // xor
            5'b01100: return a & b;                                // and
            5'b01000: return a | b;                                // or
            5'b10000: return (sa < sb) ? a : b;                    // min
            5'b10100: return (sa > sb) ? a : b;                    // max
            5'b11000: return (ua < ub) ? a : b;                    // minu
            default:  return (ua > ub) ? a : b;                    // maxu
        endcase
    endfunction
    always_comb begin
        logic        w, hi;
        logic [63:0] o, v, res;
        wsrc = w_data;
        {w, hi, o, v, res} = '0;
        if (w_amo[5]) for (int d = 0; d < 8; d++) begin
            w   = w_mask[8*d +: 8] != 8'hFF;
            hi  = w_mask[8*d + 4] && w;
            o   = line[64*d +: 64];
            v   = w_data[64*d +: 64];
            res = amo_op(w_amo[4:0], w, o, v);
            if (hi) begin
                res = amo_op(w_amo[4:0], 1'b1, {32'd0, o[63:32]}, {32'd0, v[63:32]});
                res = {res[31:0], 32'd0};
            end
            if (|w_mask[8*d +: 8]) wsrc[64*d +: 64] = res;
        end
        merged = line;
        if (wr_en) for (int b = 0; b < 64; b++)
            merged[8*b +: 8] = w_mask[b] ? wsrc[8*b +: 8] : line[8*b +: 8];
    end
    wire [XB-1:0] wr_slot = f_v ? slot(f_set, m_way[f_i]) : slot(r_set, do_hit ? hway : vway);

    // ---------------- memory: victims first, then the lines ----------------
    logic          h_v;
    logic [MB-1:0] h_i;
    always_comb begin
        h_v = 1'b0;
        h_i = '0;
        for (int k = 0; k < int'(NMSHR); k++)
            if (m_v[k] && m_rd[k] && !m_ev[k]) begin h_v = 1'b1; h_i = MB'(k); end
        for (int k = 0; k < int'(NMSHR); k++)
            if (m_v[k] && m_ev[k]) begin h_v = 1'b1; h_i = MB'(k); end
        hbm_valid = h_v;
        hbm_we    = m_ev[h_i];
        hbm_addr  = m_ev[h_i] ? {m_vtg[h_i], m_addr[h_i][SB-1:0]} : m_addr[h_i];
        hbm_wdata = m_line[h_i];
        hbm_wmask = '1;
        hbm_tag   = h_i;
    end

    // ---------------- arrays ----------------
    // A set is read for a request that comes in, and again for the one here if a
    // write changed its set
    wire          rd_en  = (in_valid && in_ready) || (r_v && !r_done);
    wire [SB-1:0] rd_set = in_ready ? in_addr[SB-1:0] : r_set;
    wire [SB-1:0] wr_set = f_v ? f_set : r_set;
    always_ff @(posedge clk) begin
        if (rd_en)
            for (int w = 0; w < int'(WAYS); w++) begin
                rd_tag[w]  <= tag_mem[slot(rd_set, WB'(w))];
                rd_data[w] <= data_mem[slot(rd_set, WB'(w))];
            end
        if (wr_en) begin
            tag_mem[wr_slot]  <= f_v ? m_addr[f_i][CAW-1:SB] : r_tg;
            data_mem[wr_slot] <= merged;
        end
        if (in_valid && in_ready) begin
            r_we <= in_we; r_addr <= in_addr; r_wdata <= in_wdata; r_wmask <= in_wmask; r_tag <= in_tag; r_amo <= in_amo;
        end
        if (do_miss) begin
            m_line[m_new]  <= rd_data[vway];
            m_wdata[m_new] <= r_wdata;
        end
        if (do_merge)
            for (int b = 0; b < 64; b++)
                if (r_wmask[b]) m_wdata[m_idx][8*b +: 8] <= r_wdata[8*b +: 8];
        if (hbm_rsp_valid) m_line[hbm_rsp_tag] <= hbm_rsp_rdata;
        if (o_free) begin
            out_rsp_tag   <= f_v ? m_tag[f_i] : r_tag;
            out_rsp_rdata <= line;
        end
    end

/* verilator lint_off WIDTHCONCAT */   // whole-array resets of valid, dirty, rr
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            r_v <= 1'b0; r_fresh <= 1'b0;
            valid <= '0; dirty <= '0; rr <= '0;
            m_v <= '0; m_ev <= '0; m_rd <= '0; m_ok <= '0; m_addr <= '0; m_vtg <= '0; m_way <= '0; m_ans <= '0;
            m_tag <= '0; m_amo <= '0; m_wmask <= '0;
            out_rsp_valid <= 1'b0;
        end else begin
            if (in_ready) r_v <= in_valid;
            // the set was read in this cycle, before this cycle's write
            r_fresh <= rd_en && !(wr_en && wr_set == rd_set);

            if (o_free) out_rsp_valid <= f_v ? m_ans[f_i] : (do_hit && r_ans);

            if (wr_en) begin
                valid[wr_slot] <= 1'b1;
                dirty[wr_slot] <= w_mask != '0;
            end
            if (do_miss) begin
                valid[slot(r_set, vway)] <= 1'b0;
                m_v[m_new]    <= 1'b1;
                m_ev[m_new]   <= v_dirty;
                m_rd[m_new]   <= !r_full;
                m_ok[m_new]   <= r_full;
                m_addr[m_new] <= r_addr;
                m_vtg[m_new]  <= rd_tag[vway];
                m_way[m_new]  <= vway;
                m_ans[m_new]  <= r_ans;
                m_tag[m_new]  <= r_tag;
                m_amo[m_new]  <= r_amo;
                m_wmask[m_new] <= r_we ? r_wmask : '0;
            end
            if (do_miss || do_full) rr[r_set] <= 32'(vway) == WAYS - 1 ? '0 : vway + 1'b1;
            if (do_merge) m_wmask[m_idx] <= m_wmask[m_idx] | r_wmask;
            if (hbm_valid && hbm_ready) begin
                if (m_ev[h_i]) m_ev[h_i] <= 1'b0;
                else           m_rd[h_i] <= 1'b0;
            end
            if (hbm_rsp_valid) m_ok[hbm_rsp_tag] <= 1'b1;
            if (f_v) m_v[f_i] <= 1'b0;
        end
    end
/* verilator lint_on WIDTHCONCAT */
endmodule : l3_slice
