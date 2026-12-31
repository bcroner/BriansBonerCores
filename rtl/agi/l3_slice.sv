// One L3 slice of the BriansAGIOptimizer die: a write-back, set-associative
// cache in front of one HBM pseudo-channel.
//
// The fabric interleaves memory by 64-byte line over the pseudo-channels, so
// slice c caches exactly the lines that live on channel c, and every bus
// master (CPU, RZN engine, graph engine) reaches memory through it: the L3 is
// the point where they all agree.
//
// One request at a time, in arrival order (so a read after a write to the
// same line sees it):
//   read hit    answer the next cycle after the tag lookup
//   write hit   merge the bytes, mark the line dirty (writes are posted)
//   miss        write the victim back to HBM if dirty, read the line from
//               HBM (skipped for a write of the whole line), then as a hit
//   atomic      (in_amo, CPU die) a write whose data is the AMO's result on
//               the old value; answered with the old line
// Replacement: round robin per set. Tags and data are synchronous-read
// arrays, the shape an SRAM compiler macro takes.
module l3_slice #(
    parameter int unsigned SETS = 1024,       // power of 2
    parameter int unsigned WAYS = 4,
    parameter int unsigned CAW  = 28,         // channel line-address width
    parameter int unsigned TW   = 3,          // fabric tag width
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
    output logic [TW-1:0]   hbm_tag,
    input  logic            hbm_rsp_valid,
    input  logic [TW-1:0]   hbm_rsp_tag,
    input  logic [511:0]    hbm_rsp_rdata
);
    typedef enum logic [2:0] { IDLE, LOOK, EVICT, FETCH, WAITF, DONE } st_e;
    st_e st;

    // arrays (one entry per set and way)
    logic [TGB-1:0] tag_mem  [SETS * WAYS];
    logic [511:0]   data_mem [SETS * WAYS];
    logic [SETS*WAYS-1:0] valid, dirty;
    logic [SETS-1:0][WB-1:0] rr;   // next victim of each set

    // the request in progress
    logic           r_we;
    logic [CAW-1:0] r_addr;
    logic [511:0]   r_wdata;
    logic [63:0]    r_wmask;
    logic [TW-1:0]  r_tag;
    logic [5:0]     r_amo;
    wire  [SB-1:0]  r_set = r_addr[SB-1:0];
    wire  [TGB-1:0] r_tg  = r_addr[CAW-1:SB];

    function automatic int unsigned slot(input logic [SB-1:0] s, input int unsigned w);
        return 32'(s) * WAYS + w;
    endfunction

    // synchronous reads of every way of the set
    logic [TGB-1:0] rd_tag  [WAYS];
    logic [511:0]   rd_data [WAYS];
    always_ff @(posedge clk)
        if (st == IDLE && in_valid)
            for (int w = 0; w < int'(WAYS); w++) begin
                rd_tag[w]  <= tag_mem[slot(in_addr[SB-1:0], w)];
                rd_data[w] <= data_mem[slot(in_addr[SB-1:0], w)];
            end

    // was the request a hit (so the line keeps its dirty bit)
    logic hit_q;

    logic          hit;
    logic [WB-1:0] hway;
    always_comb begin
        hit  = 1'b0;
        hway = '0;
        for (int w = 0; w < int'(WAYS); w++)
            if (valid[slot(r_set, w)] && rd_tag[w] == r_tg && !hit) begin
                hit  = 1'b1;
                hway = WB'(w);
            end
    end

    logic [WB-1:0] vway;              // victim / fill way
    wire  [$clog2(SETS*WAYS)-1:0] fslot = $clog2(SETS*WAYS)'(slot(r_set, int'(vway)));  // its slot
    logic [511:0]  line;              // the line being completed (hit data or fill)
    logic [511:0]  merged;
    logic [511:0]  wsrc;              // write data: the request's, or the AMO's result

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
        wsrc = r_wdata;
        for (int d = 0; d < 8; d++) begin
            w   = r_wmask[8*d +: 8] != 8'hFF;
            hi  = r_wmask[8*d + 4] && w;
            o   = line[64*d +: 64];
            v   = r_wdata[64*d +: 64];
            res = amo_op(r_amo[4:0], w, o, v);
            if (hi) begin
                res = amo_op(r_amo[4:0], 1'b1, {32'd0, o[63:32]}, {32'd0, v[63:32]});
                res = {res[31:0], 32'd0};
            end
            if (r_amo[5] && |r_wmask[8*d +: 8]) wsrc[64*d +: 64] = res;
        end
        for (int b = 0; b < 64; b++)
            merged[8*b +: 8] = r_wmask[b] ? wsrc[8*b +: 8] : line[8*b +: 8];
    end

    assign in_ready = st == IDLE;
    assign hbm_tag  = '0;

    always_comb begin
        hbm_valid = 1'b0;
        hbm_we    = 1'b0;
        hbm_addr  = r_addr;
        hbm_wdata = '0;
        hbm_wmask = '0;
        if (st == EVICT) begin
            hbm_valid = 1'b1;
            hbm_we    = 1'b1;
            hbm_addr  = {rd_tag[vway], r_set};
            hbm_wdata = rd_data[vway];
            hbm_wmask = '1;
        end else if (st == FETCH) begin
            hbm_valid = 1'b1;
        end
    end

/* verilator lint_off WIDTHCONCAT */   // whole-array resets of valid, dirty, rr
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= IDLE;
            valid <= '0;
            dirty <= '0;
            rr <= '0;
            r_we <= 1'b0; r_addr <= '0; r_wdata <= '0; r_wmask <= '0; r_tag <= '0; r_amo <= '0;
            vway <= '0; line <= '0;
            out_rsp_valid <= 1'b0; out_rsp_tag <= '0; out_rsp_rdata <= '0;
        end else begin
            if (out_rsp_ready) out_rsp_valid <= 1'b0;
            case (st)
                IDLE: if (in_valid) begin
                    r_we <= in_we; r_addr <= in_addr; r_wdata <= in_wdata; r_wmask <= in_wmask; r_tag <= in_tag;
                    r_amo <= in_amo;
                    st <= LOOK;
                end
                LOOK: begin
                    if (hit) begin
                        vway <= hway;
                        line <= rd_data[hway];
                        st   <= DONE;
                    end else begin
                        vway <= rr[r_set];
                        rr[r_set] <= (rr[r_set] == WB'(WAYS - 1)) ? '0 : rr[r_set] + 1'b1;
                        if (valid[slot(r_set, int'(rr[r_set]))] && dirty[slot(r_set, int'(rr[r_set]))]) st <= EVICT;
                        else if (r_we && &r_wmask) begin line <= '0; st <= DONE; end
                        else st <= FETCH;
                    end
                end
                EVICT: if (hbm_ready) begin
                    if (r_we && &r_wmask) begin line <= '0; st <= DONE; end
                    else st <= FETCH;
                end
                FETCH: if (hbm_ready) st <= WAITF;
                WAITF: if (hbm_rsp_valid) begin
                    line <= hbm_rsp_rdata;
                    st   <= DONE;
                end
                DONE: if (!out_rsp_valid || out_rsp_ready) begin     // the last answer has gone
                    tag_mem[fslot]  <= r_tg;
                    data_mem[fslot] <= r_we ? merged : line;
                    valid[fslot]    <= 1'b1;
                    if (r_we) dirty[fslot] <= 1'b1;
                    else if (!hit_q) dirty[fslot] <= 1'b0;
                    if (!r_we || r_amo[5]) begin
                        out_rsp_valid <= 1'b1;
                        out_rsp_tag   <= r_tag;
                        out_rsp_rdata <= line;
                    end
                    st <= IDLE;
                end
                default: st <= IDLE;
            endcase
        end
    end

    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) hit_q <= 1'b0;
        else if (st == LOOK) hit_q <= hit;

    wire unused_ok = &{1'b0, hbm_rsp_tag};
/* verilator lint_on WIDTHCONCAT */
endmodule : l3_slice
