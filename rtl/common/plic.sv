// Platform-level interrupt controller (RISC-V PLIC register layout).
//
// NSRC sources (source 0 does not exist), NCTX contexts: context 2h is hart
// h's M-mode, 2h+1 its S-mode. Sources are level-triggered: a source that is
// high becomes pending; a claim takes the highest-priority pending source
// enabled for the context and above its threshold (ties go to the lower
// number) and holds it until the context writes its number back (complete).
//
//   0x000000 + 4*s       priority of source s (3 bits)
//   0x001000             pending bits
//   0x002000 + 0x80*c    enable bits of context c
//   0x200000 + 0x1000*c  threshold of context c; +4: claim (read) / complete (write)
//
// The bus delivers 8-byte-aligned accesses with a byte mask; a read takes the
// 4-byte register(s) its mask selects, and only a read of the claim word
// claims.
module plic #(
    parameter int unsigned NCTX = 8,
    parameter int unsigned NSRC = 32
)(
    input  logic             clk,
    input  logic             rst_n,
    input  logic [NSRC-1:0]  src_i,       // bit 0 unused
    input  logic             req_i,
    input  logic             we_i,
    input  logic [25:0]      off_i,       // offset in the PLIC window, 8-byte aligned
    input  logic [63:0]      wdata_i,
    input  logic [7:0]       wmask_i,
    output logic [63:0]      rdata_o,
    output logic [NCTX-1:0]  irq_o
);
    localparam int unsigned SB = $clog2(NSRC);
    localparam int unsigned CB = (NCTX > 1) ? $clog2(NCTX) : 1;

    logic [NSRC-1:0][2:0]  prio;
    logic [NSRC-1:0]       pend, busy;
    logic [NCTX-1:0][NSRC-1:0] en;
    logic [NCTX-1:0][2:0]  thr;

    // best source for a context (0: none)
    function automatic logic [SB-1:0] best(input logic [NSRC-1:0] e, input logic [2:0] t);
        logic [SB-1:0] id;
        logic [2:0]    p;
        id = '0;
        p  = t;
        for (int s = 1; s < int'(NSRC); s++)
            if (pend[s] && e[s] && prio[s] > p) begin id = SB'(s); p = prio[s]; end
        return id;
    endfunction

    always_comb
        for (int c = 0; c < int'(NCTX); c++) irq_o[c] = best(en[c], thr[c]) != '0;

    // which register the access names
    wire          a_prio = off_i < 26'h1000;
    wire          a_pend = off_i == 26'h1000;
    wire  [25:0]  eoff   = off_i - 26'h2000;
    wire          a_en   = off_i >= 26'h2000 && off_i < 26'h200000 && eoff[6:3] == 4'd0 && (eoff >> 7) < 26'(NCTX);
    wire  [CB-1:0] e_ctx = CB'(eoff >> 7);
    wire  [25:0]  toff   = off_i - 26'h200000;
    wire          a_thr  = off_i >= 26'h200000 && toff[11:3] == 9'd0 && (toff >> 12) < 26'(NCTX);
    wire  [CB-1:0] t_ctx = CB'(toff >> 12);
    wire  [SB-1:0] claim = best(en[t_ctx], thr[t_ctx]);

    always_comb begin
        rdata_o = '0;
        if (a_prio) begin
            for (int h = 0; h < 2; h++)
                if (32'(off_i[11:3]) * 2 + 32'(h) < NSRC)
                    rdata_o[32*h +: 3] = prio[32'(off_i[11:3]) * 2 + 32'(h)];
        end else if (a_pend) rdata_o[NSRC-1:0] = pend;
        else if (a_en)       rdata_o[NSRC-1:0] = en[e_ctx];
        else if (a_thr) begin
            rdata_o[2:0]   = thr[t_ctx];
            rdata_o[32 +: SB] = claim;
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            prio <= '0;
            pend <= '0;
            busy <= '0;
            /* verilator lint_off WIDTHCONCAT */   // whole-array reset
            en   <= '0;
            /* verilator lint_on WIDTHCONCAT */
            thr  <= '0;
        end else begin
            // gateways: a high source that is not being handled becomes pending
            for (int s = 1; s < int'(NSRC); s++)
                if (src_i[s] && !busy[s]) pend[s] <= 1'b1;
            if (req_i && we_i) begin
                if (a_prio) begin
                    for (int h = 0; h < 2; h++)
                        if (wmask_i[4*h] && 32'(off_i[11:3]) * 2 + 32'(h) < NSRC)
                            prio[32'(off_i[11:3]) * 2 + 32'(h)] <= wdata_i[32*h +: 3];
                end else if (a_en && wmask_i[0]) en[e_ctx] <= wdata_i[NSRC-1:0] & ~NSRC'(1);
                else if (a_thr) begin
                    if (wmask_i[0]) thr[t_ctx] <= wdata_i[2:0];
                    if (wmask_i[4] && 32'(wdata_i[63:32]) < NSRC && en[t_ctx][wdata_i[32 +: SB]])
                        busy[wdata_i[32 +: SB]] <= 1'b0;            // complete
                end
            end else if (req_i && a_thr && wmask_i[4] && claim != '0) begin
                pend[claim] <= 1'b0;                                // claim
                busy[claim] <= 1'b1;
            end
        end
    end

    wire unused_ok = &{1'b0, src_i[0], wmask_i[7:5], wmask_i[3:1], wdata_i[31:3]};
endmodule : plic
