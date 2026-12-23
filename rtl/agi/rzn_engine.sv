// RZN engine: the integer neural network of RZNAI_AGI in hardware.
//
// A network is a list of layers in memory, each described by a 64-byte
// descriptor (little-endian 64-bit words):
//   w0  address of the layer's connections
//   w1  [31:0] S sources        [63:32] F connections per source
//   w2  [31:0] T destinations   [63:32] row stride in bytes (multiple of 64)
//   w3  [31:0] source buffer    [63:32] destination buffer
//   w4  [31:0] seed base (RZNAI_AGI: c * 7919 for hidden layer c, else 0)
//   w5  [31:0] target salt      [63:32] weight salt
// Connection k of source i is 8 bytes at address + i * stride + 8k:
// int32 weight, then int32 target. Firing bits live in NB on-chip buffers of
// MAXN bits; buffer 0 is the input (written by the CPU).
//
// Commands (same arithmetic as RZNAI_AGI.cpp):
//   FORWARD    for each layer: sum[t] += w over the connections of firing
//              sources; destination t fires when sum[t] >= 0 (perform_iann)
//   REINFORCE  for each firing source's connections:
//              w += (destination t fired) ? amt : -amt
//              (a reward is amt = inc_amt; a disincentive amt = -dec_amt)
//   DECAY      every connection: w /= 2 (toward zero); a weight that reaches
//              0 is re-seeded: target = rzn_seed(base+i+cycle, k, tsalt) % T,
//              weight = rzn_seed(base+i+cycle, k, wsalt) % 32768 - 16384
//
// Connections stream through LANES fabric ports (lines in flight); 8 per
// cycle are consumed, each lane of the line adding into its own accumulator
// bank, so no two additions collide. Sources that did not fire are skipped.
/* verilator lint_off WIDTHCONCAT */   // whole-buffer resets
module rzn_engine #(
    parameter int unsigned LANES = 4,           // fabric ports, a power of 2
    parameter int unsigned MAXN  = 1024,        // sources / destinations per layer
    parameter int unsigned NB    = 32,          // firing buffers
    localparam int unsigned NBB  = $clog2(NB),
    localparam int unsigned NIB  = $clog2(MAXN)
)(
    input  logic                    clk,
    input  logic                    rst_n,
    // control
    input  logic                    start,
    input  logic [1:0]              cmd,          // 1 forward, 2 reinforce, 3 decay
    input  logic [63:0]             desc_addr,
    input  logic [31:0]             nlayers,
    input  logic [31:0]             amt,
    input  logic [31:0]             cyc,
    output logic                    busy,
    output logic                    done_pulse,
    // firing buffers: CPU write of the input, CPU read of any buffer
    input  logic                    in_we,
    input  logic [NIB-7:0]          in_word,      // 64-bit word of buffer 0
    input  logic [63:0]             in_data,
    input  logic [NBB-1:0]          rd_buf,
    input  logic [NIB-7:0]          rd_word,
    output logic [63:0]             rd_data,
    // fabric lanes
    output logic [LANES-1:0]        l_req,
    output logic [LANES-1:0]        l_we,
    output logic [LANES-1:0]        l_line,
    output logic [LANES-1:0][63:0]  l_addr,
    output logic [LANES-1:0][511:0] l_wline,
    output logic [LANES-1:0][63:0]  l_lmask,
    input  logic [LANES-1:0]        l_gnt,
    input  logic [LANES-1:0][511:0] l_rline
);
    localparam int unsigned LB = (LANES > 1) ? $clog2(LANES) : 1;
    localparam logic [1:0] FWD = 2'd1, REINF = 2'd2, DECAY = 2'd3;

    typedef enum logic [2:0] { IDLE, DESC, RUN, RESEED, REDUCE, NEXT } st_e;
    st_e st;

    // ---------------- firing buffers and accumulators ----------------
    logic [NB-1:0][MAXN-1:0] fire;
    logic [7:0][MAXN-1:0][31:0] acc;
    assign rd_data = fire[rd_buf][64 * 32'(rd_word) +: 64];

    // ---------------- command and current layer ----------------
    logic [1:0]  r_cmd;
    logic [63:0] r_desc;
    logic [31:0] r_n, r_amt, r_cyc, j;
    logic [63:0] L_base;
    logic [31:0] L_S, L_F, L_T, L_stride, L_seed, L_ts, L_ws;
    logic [NBB-1:0] L_src, L_dst;
    wire  [31:0] nl_row = (L_F + 32'd7) >> 3;          // lines per source row
    assign busy = st != IDLE;

    // ---------------- producer: jobs (row, line) handed to lanes in order ----------------
    typedef enum logic [1:0] { EMPTY, RD, FULL, WR } ls_e;
    ls_e [LANES-1:0]       ls;
    logic [LANES-1:0][31:0] lrow, lln;
    logic [LANES-1:0][511:0] lbuf;
    logic [31:0] pi, pl;                 // next job
    logic [31:0] pn, cn;                 // jobs handed out, jobs consumed
    wire  [LB-1:0] plane = LB'(pn);
    wire  [LB-1:0] clane = LB'(cn);
    wire  prod_done  = pi >= L_S;
    wire  row_ok     = r_cmd == DECAY || fire[L_src][NIB'(pi)];

    // ---------------- consumer ----------------
    wire  [511:0] cl   = lbuf[clane];
    wire  [31:0]  crow = lrow[clane];
    wire  [31:0]  cln  = lln[clane];
    logic [7:0]   pv;                    // pairs of the line that exist
    always_comb
        for (int p = 0; p < 8; p++) pv[p] = cln * 8 + 32'(p) < L_F;
    wire  cons_go = st == RUN && cn != pn && ls[clane] == FULL;

    // reinforce / decay: the new line
    logic [511:0] nline;
    logic [7:0]   zero;                  // decayed to 0: needs a new seed
    always_comb begin
        nline = cl;
        zero  = '0;
        for (int p = 0; p < 8; p++) begin
            logic signed [31:0] w, w2;
            logic [31:0] t;
            w = cl[64*p +: 32];
            t = cl[64*p + 32 +: 32];
            w2 = w;
            if (pv[p]) begin
                if (r_cmd == REINF)
                    w2 = w + ((t < MAXN && fire[L_dst][NIB'(t)]) ? r_amt : -r_amt);
                else if (r_cmd == DECAY) begin
                    w2 = (w + ((w < 0) ? 32'sd1 : 32'sd0)) >>> 1;
                    zero[p] = w2 == 0;
                end
            end
            nline[64*p +: 32] = w2;
        end
    end

    // rzn_seed (RZNAI_AGI.cpp)
    /* verilator lint_off UNUSEDSIGNAL */
    function automatic logic [31:0] rzn_seed(input logic [31:0] src, input logic [31:0] slot, input logic [31:0] salt);
        logic [31:0] h;
        h = src * 32'd374761393 + slot * 32'd668265263 + salt * 32'd2246822519;
        h = h ^ (h >> 13);
        h = h * 32'd1274126177;
        h = h ^ (h >> 16);
        return h & 32'h7FFF_FFFF;
    endfunction
    /* verilator lint_on UNUSEDSIGNAL */

    // reseeding: one zero weight at a time, target by a 31-step remainder
    logic [511:0] rs_line;
    logic [7:0]   rs_left;
    logic [2:0]   rs_p;
    logic [4:0]   rs_step;
    logic [31:0]  rs_num;
    logic [30:0]  rs_rem;
    logic         rs_busy;
    wire  [31:0]  rs_src  = L_seed + crow + r_cyc;
    wire  [31:0]  rs_slot = cln * 8 + 32'(rs_p);

    // ---------------- lane ports ----------------
    always_comb
        for (int k = 0; k < int'(LANES); k++) begin
            l_req[k]   = ls[k] == RD || ls[k] == WR;
            l_we[k]    = ls[k] == WR;
            l_line[k]  = 1'b1;
            l_addr[k]  = L_base + 64'(lrow[k]) * 64'(L_stride) + 64'(lln[k]) * 64;
            l_wline[k] = lbuf[k];
            l_lmask[k] = '1;
            if (k == 0 && st == DESC) begin
                l_req[k]  = 1'b1;
                l_we[k]   = 1'b0;
                l_addr[k] = r_desc + 64'(j) * 64;
            end
        end

    // ---------------- reduce ----------------
    logic [31:0] rt;
    logic signed [31:0] rsum;
    always_comb begin
        rsum = '0;
        for (int b = 0; b < 8; b++) rsum = rsum + acc[b][NIB'(rt)];
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= IDLE; done_pulse <= 1'b0;
            fire <= '0; acc <= '0;
            r_cmd <= '0; r_desc <= '0; r_n <= '0; r_amt <= '0; r_cyc <= '0; j <= '0;
            L_base <= '0; L_S <= '0; L_F <= '0; L_T <= '0; L_stride <= '0; L_seed <= '0; L_ts <= '0; L_ws <= '0;
            L_src <= '0; L_dst <= '0;
            ls <= '0; lrow <= '0; lln <= '0; lbuf <= '0;
            pi <= '0; pl <= '0; pn <= '0; cn <= '0; rt <= '0;
            rs_line <= '0; rs_left <= '0; rs_p <= '0; rs_step <= '0; rs_num <= '0; rs_rem <= '0; rs_busy <= 1'b0;
        end else begin
            done_pulse <= 1'b0;
            if (in_we && st == IDLE) fire[0][64 * 32'(in_word) +: 64] <= in_data;
            // lane transactions
            for (int k = 0; k < int'(LANES); k++)
                if (l_gnt[k] && !(k == 0 && st == DESC)) begin
                    if (ls[k] == RD) begin ls[k] <= FULL; lbuf[k] <= l_rline[k]; end
                    else if (ls[k] == WR) ls[k] <= EMPTY;
                end
            case (st)
                IDLE: if (start) begin
                    r_cmd <= cmd; r_desc <= desc_addr; r_n <= nlayers; r_amt <= amt; r_cyc <= cyc;
                    j <= '0;
                    st <= (nlayers == 0) ? IDLE : DESC;
                    if (nlayers == 0) done_pulse <= 1'b1;
                end
                DESC: if (l_gnt[0]) begin
                    L_base   <= l_rline[0][63:0];
                    L_S      <= l_rline[0][95:64];
                    L_F      <= l_rline[0][127:96];
                    L_T      <= l_rline[0][159:128];
                    L_stride <= l_rline[0][191:160];
                    L_src    <= NBB'(l_rline[0][223:192]);
                    L_dst    <= NBB'(l_rline[0][255:224]);
                    L_seed   <= l_rline[0][287:256];
                    L_ts     <= l_rline[0][351:320];
                    L_ws     <= l_rline[0][383:352];
                    pi <= '0; pl <= '0; pn <= '0; cn <= '0;
                    if (r_cmd == FWD) acc <= '0;
                    st <= RUN;
                end
                RUN: begin
                    // producer
                    if (!prod_done) begin
                        if (!row_ok || L_F == 0) pi <= pi + 1;
                        else if (ls[plane] == EMPTY && !(cons_go && clane == plane)) begin
                            ls[plane]   <= RD;
                            lrow[plane] <= pi;
                            lln[plane]  <= pl;
                            pn <= pn + 1;
                            if (pl + 1 == nl_row) begin pl <= '0; pi <= pi + 1; end
                            else pl <= pl + 1;
                        end
                    end
                    // consumer
                    if (cons_go) begin
                        if (r_cmd == FWD) begin
                            for (int p = 0; p < 8; p++)
                                if (pv[p] && cl[64*p + 32 +: 32] < MAXN)
                                    acc[p][NIB'(cl[64*p + 32 +: 32])] <= acc[p][NIB'(cl[64*p + 32 +: 32])] + cl[64*p +: 32];
                            ls[clane] <= EMPTY;
                            cn <= cn + 1;
                        end else if (r_cmd == DECAY && |zero) begin
                            rs_line <= nline;
                            rs_left <= zero;
                            st <= RESEED;
                        end else begin
                            lbuf[clane] <= nline;
                            ls[clane]   <= WR;
                            cn <= cn + 1;
                        end
                    end else if (prod_done && cn == pn && ls == '0) begin
                        // the layer is finished (every lane empty)
                        rt <= '0;
                        st <= (r_cmd == FWD) ? REDUCE : NEXT;
                    end
                end
                RESEED: begin
                    if (!rs_busy) begin
                        if (rs_left == '0) begin
                            lbuf[clane] <= rs_line;
                            ls[clane]   <= WR;
                            cn <= cn + 1;
                            st <= RUN;
                        end else begin
                            for (int p = 7; p >= 0; p--) if (rs_left[p]) rs_p <= 3'(p);
                            rs_busy <= 1'b1;
                            rs_step <= 5'd31;
                            rs_rem  <= '0;
                            rs_num  <= '0;     // loaded on the first step below
                        end
                    end else begin
                        // restoring remainder of rzn_seed(..., L_ts) by T, one bit per step
                        /* verilator lint_off UNUSEDSIGNAL */   // rzn_seed is 31 bits
                        logic [31:0] num;
                        /* verilator lint_on UNUSEDSIGNAL */
                        logic [31:0] rem;
                        num = (rs_step == 5'd31) ? rzn_seed(rs_src, rs_slot, L_ts) : rs_num;
                        rem = {rs_rem, num[30]};
                        if (rem >= L_T) rem = rem - L_T;
                        rs_rem <= rem[30:0];
                        rs_num <= {num[30:0], 1'b0};
                        if (rs_step == 5'd1) begin
                            rs_line[64*32'(rs_p) +: 32]      <= (rzn_seed(rs_src, rs_slot, L_ws) & 32'h7FFF) - 32'd16384;
                            rs_line[64*32'(rs_p) + 32 +: 32] <= rem;
                            rs_left[rs_p] <= 1'b0;
                            rs_busy <= 1'b0;
                        end
                        rs_step <= rs_step - 1'b1;
                    end
                end
                REDUCE: begin
                    if (rt < L_T) begin
                        fire[L_dst][NIB'(rt)] <= rsum >= 0;
                        rt <= rt + 1;
                    end else st <= NEXT;
                end
                NEXT: begin
                    if (j + 1 == r_n) begin
                        st <= IDLE;
                        done_pulse <= 1'b1;
                    end else begin
                        j  <= j + 1;
                        st <= DESC;
                    end
                end
                default: st <= IDLE;
            endcase
        end
    end
endmodule : rzn_engine
/* verilator lint_on WIDTHCONCAT */
