// Graph engine: RZNAI_AGI's breadth-first search over the Knowledge Bank
// (executeBFS in RZNAI_AGI.cpp), in hardware.
//
// Knowledge Bank in memory (kept by the CPU):
//   buckets  PRIME 32-bit words: index of the first entry of each bucket
//            (0 = empty); a state's bucket is state % PRIME, made non-negative
//   entries  16 bytes each, index 0 unused:
//            int32 init_state, int32 action, int32 vect_state, uint32 next
// Search from START for GOAL, as executeBFS does: pop a state, walk its
// bucket's chain to the first entry for that state, then take the entries
// for it while they last; a newly seen vect_state records its parent and is
// queued; reaching GOAL ends the search.
//
// Result, written to PATH as 32-bit states (executeBFS's return value):
// START ... GOAL (count = LEN) when found; just GOAL (LEN = 1) otherwise.
// The seen map is an on-chip open-addressing table of VCAP entries (the same
// hash as bfs_map_slot); a search that would fill more than half of it stops
// with OVERFLOW set, for software to finish.
module graph_engine #(
    parameter int unsigned VCAP = 4096,      // seen-map entries, a power of 2
    localparam int unsigned VB  = $clog2(VCAP)
)(
    input  logic        clk,
    input  logic        rst_n,
    input  logic        start,
    input  logic [63:0] buckets,
    input  logic [31:0] prime,
    input  logic [63:0] entries,
    input  logic [31:0] start_state,
    input  logic [31:0] goal,
    input  logic [63:0] path,
    output logic        busy,
    output logic        done_pulse,
    output logic        found,
    output logic        overflow,
    output logic [31:0] len,
    output logic [31:0] visited,
    // fabric port
    output logic        m_req,
    output logic        m_we,
    output logic        m_line,
    output logic [63:0] m_addr,
    output logic [63:0] m_wdata,
    output logic [7:0]  m_wmask,
    input  logic        m_gnt,
    input  logic [63:0] m_rdata,
    input  logic [511:0] m_rline
);
    typedef enum logic [3:0] { IDLE, CLEAR, PUT, POP, MOD, HEAD, ENTRY, LOOKUP, BACK_COUNT, BACK_FIND, WRITE, FIN } st_e;
    st_e st;
    logic writing;                        // backtrack phase: 0 count, 1 write

    // seen map: key -> parent
    logic [VCAP-1:0]  used;
    logic [31:0]      key [VCAP];
    logic [31:0]      par [VCAP];
    logic [31:0]      count;
    // queue of states to expand
    logic [31:0]      q [VCAP/2];
    logic [VB-2:0]    qh, qt;
    logic [VB-1:0]    qn;

    logic [63:0] r_buckets, r_entries, r_path;
    logic [31:0] r_prime, r_start, r_goal;
    logic [31:0] node, idx, cur;          // state being expanded, entry index, entry's vect_state
    logic        matching;                // inside the run of entries for node
    logic [31:0] lk_key, lk_val;          // the key being looked up / put
    logic [VB-1:0] lk_i;
    logic [31:0] tracker, cpath, wi;
    logic [31:0] e_next;

    function automatic logic [VB-1:0] hslot(input logic [31:0] k);
        logic [31:0] h;
        h = k * 32'd2654435761;
        h = h ^ (h >> 16);
        return h[VB-1:0];
    endfunction

    // bucket = node % prime, non-negative (kb_bucket): 32-step remainder of |node|
    logic [31:0] dv_num, dv_rem;
    logic [5:0]  dv_step;

    assign busy = st != IDLE;

    always_comb begin
        m_req   = 1'b0;
        m_we    = 1'b0;
        m_line  = 1'b0;
        m_addr  = '0;
        m_wdata = '0;
        m_wmask = '0;
        case (st)
            HEAD: begin
                m_req  = 1'b1;
                m_addr = {r_buckets + 64'(dv_rem) * 4} & ~64'h7;
            end
            ENTRY: begin
                m_req  = 1'b1;
                m_line = 1'b1;
                m_addr = (r_entries + 64'(idx) * 16) & ~64'h3F;
            end
            WRITE: begin
                m_req   = 1'b1;
                m_we    = 1'b1;
                m_addr  = (r_path + 64'(wi) * 4) & ~64'h7;
                m_wdata = {2{tracker}};
                m_wmask = (wi[0] ^ r_path[2]) ? 8'hF0 : 8'h0F;
            end
            default: ;
        endcase
    end

/* verilator lint_off WIDTHCONCAT */   // whole-map resets
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= IDLE; writing <= 1'b0;
            done_pulse <= 1'b0; found <= 1'b0; overflow <= 1'b0; len <= '0; visited <= '0;
            used <= '0; count <= '0; qh <= '0; qt <= '0; qn <= '0;
            r_buckets <= '0; r_entries <= '0; r_path <= '0; r_prime <= '0; r_start <= '0; r_goal <= '0;
            node <= '0; idx <= '0; cur <= '0; matching <= 1'b0;
            lk_key <= '0; lk_val <= '0; lk_i <= '0;
            tracker <= '0; cpath <= '0; wi <= '0; e_next <= '0;
            dv_num <= '0; dv_rem <= '0; dv_step <= '0;
        end else begin
            done_pulse <= 1'b0;
            case (st)
                IDLE: if (start) begin
                    r_buckets <= buckets; r_entries <= entries; r_path <= path;
                    r_prime <= prime; r_start <= start_state; r_goal <= goal;
                    found <= 1'b0; overflow <= 1'b0; len <= '0;
                    st <= CLEAR;
                end
                CLEAR: begin
                    used <= '0; count <= '0; qh <= '0; qt <= '0; qn <= '0;
                    // seen[start] = start; queue start
                    lk_key <= r_start; lk_val <= r_start; lk_i <= hslot(r_start);
                    q[0] <= r_start; qt <= 1; qn <= 1;
                    found <= r_goal == r_start;
                    st <= PUT;
                end
                PUT: begin   // insert lk_key -> lk_val (absent; probe to a free slot)
                    if (used[lk_i]) lk_i <= lk_i + 1'b1;
                    else begin
                        used[lk_i] <= 1'b1;
                        key[lk_i]  <= lk_key;
                        par[lk_i]  <= lk_val;
                        count <= count + 1;
                        st <= POP;
                    end
                end
                POP: begin
                    if (found || qn == 0) begin
                        visited <= count;
                        tracker <= r_goal;
                        cpath   <= 1;
                        writing <= 1'b0;
                        wi      <= 0;
                        if (found) st <= BACK_COUNT;
                        else begin len <= 1; writing <= 1'b1; st <= WRITE; end
                    end else begin
                        node <= q[qh];
                        qh <= qh + 1'b1;
                        qn <= qn - 1'b1;
                        dv_step <= 6'd32;
                        dv_rem  <= '0;
                        dv_num  <= q[qh][31] ? -q[qh] : q[qh];
                        st <= MOD;
                    end
                end
                MOD: begin
                    if (dv_step != 0) begin
                        logic [32:0] rem;
                        rem = {dv_rem, dv_num[31]};
                        if (rem >= {1'b0, r_prime}) rem = rem - {1'b0, r_prime};
                        dv_rem  <= rem[31:0];
                        dv_num  <= {dv_num[30:0], 1'b0};
                        dv_step <= dv_step - 1'b1;
                    end else begin
                        // C's % takes the dividend's sign; kb_bucket then adds prime
                        if (node[31] && dv_rem != 0) dv_rem <= r_prime - dv_rem;
                        st <= HEAD;
                    end
                end
                HEAD: if (m_gnt) begin
                    logic [31:0] h;
                    h = (dv_rem[0] ^ r_buckets[2]) ? m_rdata[63:32] : m_rdata[31:0];
                    idx <= h;
                    matching <= 1'b0;
                    st <= (h == 0) ? POP : ENTRY;
                end
                ENTRY: if (m_gnt) begin
                    /* verilator lint_off UNUSEDSIGNAL */   // the action field is the CPU's
                    logic [127:0] e;
                    /* verilator lint_on UNUSEDSIGNAL */
                    e = m_rline[128 * 32'(2'(r_entries[5:4] + idx[1:0])) +: 128];
                    e_next <= e[127:96];
                    if (e[31:0] == node) begin
                        matching <= 1'b1;
                        cur <= e[95:64];
                        lk_key <= e[95:64];
                        lk_i <= hslot(e[95:64]);
                        st <= LOOKUP;
                    end else if (matching || e[127:96] == 0) st <= POP;   // the run for node ended
                    else idx <= e[127:96];
                end
                LOOKUP: begin   // is cur already seen?
                    if (used[lk_i] && key[lk_i] == lk_key) begin
                        // seen: next entry
                        if (e_next == 0) st <= POP;
                        else begin idx <= e_next; st <= ENTRY; end
                    end else if (used[lk_i]) lk_i <= lk_i + 1'b1;
                    else begin
                        if ((count + 1) * 2 > VCAP) begin
                            overflow <= 1'b1;
                            st <= FIN;
                        end else begin
                            // seen[cur] = node; insert at the free slot found
                            used[lk_i] <= 1'b1;
                            key[lk_i]  <= cur;
                            par[lk_i]  <= node;
                            count <= count + 1;
                            if (cur == r_goal) begin
                                found <= 1'b1;
                                st <= POP;
                            end else begin
                                q[qt] <= cur;
                                qt <= qt + 1'b1;
                                qn <= qn + 1'b1;
                                if (e_next == 0) st <= POP;
                                else begin idx <= e_next; st <= ENTRY; end
                            end
                        end
                    end
                end
                BACK_COUNT: begin   // count START .. GOAL
                    if (tracker == r_start) begin
                        len <= cpath;
                        wi <= cpath - 1;
                        tracker <= r_goal;
                        writing <= 1'b1;
                        st <= WRITE;
                    end else begin
                        lk_key <= tracker;
                        lk_i <= hslot(tracker);
                        st <= BACK_FIND;
                    end
                end
                BACK_FIND: begin
                    if (used[lk_i] && key[lk_i] == lk_key) begin
                        if (!writing) begin
                            // counting
                            tracker <= par[lk_i];
                            cpath <= cpath + 1;
                            st <= BACK_COUNT;
                        end else begin
                            // writing: next state back
                            tracker <= par[lk_i];
                            wi <= wi - 1;
                            st <= WRITE;
                        end
                    end else if (used[lk_i]) lk_i <= lk_i + 1'b1;
                    else begin
                        // broken chain: report not found (executeBFS does the same)
                        found <= 1'b0;
                        len <= 1; wi <= 0; tracker <= r_goal; writing <= 1'b1;
                        st <= WRITE;
                    end
                end
                WRITE: if (m_gnt) begin
                    if (wi == 0) st <= FIN;
                    else begin
                        lk_key <= tracker;
                        lk_i <= hslot(tracker);
                        st <= BACK_FIND;
                    end
                end
                FIN: begin
                    visited <= count;
                    done_pulse <= 1'b1;
                    st <= IDLE;
                end
                default: st <= IDLE;
            endcase
        end
    end
    wire unused_ok = &{1'b0, m_rline[0]};
/* verilator lint_on WIDTHCONCAT */
endmodule : graph_engine
