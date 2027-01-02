// Directory of one L3 slice: the tiles that may hold each line.
//
// An entry is a line's address and one bit per tile. A tile's bit is set when
// the crossbar accepts its read of the line and stays set until the tile is
// told to drop the line, so a tile whose bit is clear holds no copy and has no
// read of the line under way. The bit says "may hold": a tile that has given
// the line up by itself keeps its bit until the next write, and is then told
// to drop a line it no longer has.
//
// The lookup is for the request the crossbar is about to accept and answers in
// the same cycle; upd applies that request:
//   D_ADD   a read by the tile "who". A line without an entry takes a free one
//           (an entry without tiles is free), or replaces the entry v_line,
//           whose tiles v_sh then have to drop that line
//   D_KEEP  a store by the tile "who": all other tiles leave the entry
//   D_CLR   an atomic, or a write by somebody who is no tile: all tiles leave
//   D_OWN   the tile "who" becomes the line's owner: the only tile of the entry,
//           and the only one that may write the line, in its own cache. While
//           a line has an owner the L3 may be behind, and nobody else gets at
//           the line before the owner has written it back:
//   D_PUTK  the owner "who" has written the line back and keeps a copy
//   D_PUTD  the same, and it keeps none
// The crossbar replaces only entries without an owner.
module coh_dir #(
    parameter int unsigned SETS = 4096,           // power of 2, at least 2
    parameter int unsigned WAYS = 8,              // power of 2
    parameter int unsigned NT   = 256,            // tiles
    parameter int unsigned LW   = 22              // line address within the slice
)(
    input  logic          clk,
    input  logic          rst_n,
    input  logic [LW-1:0] line,
    output logic          hit,
    output logic [NT-1:0] sh,                     // the tiles that may hold it
    output logic          own,                    // sh is its owner
    output logic          full,                   // D_ADD would replace v_line
    output logic [LW-1:0] v_line,
    output logic [NT-1:0] v_sh,
    output logic          v_own,
    input  logic          upd,
    input  logic [2:0]    op,
    input  logic [NT-1:0] who                     // one bit, or none
);
    localparam logic [2:0] D_ADD = 3'd0, D_KEEP = 3'd1, D_CLR = 3'd2, D_OWN = 3'd4, D_PUTK = 3'd5, D_PUTD = 3'd6;
    localparam int unsigned SB  = $clog2(SETS);
    localparam int unsigned WB  = (WAYS > 1) ? $clog2(WAYS) : 1;
    localparam int unsigned TGB = LW - SB;
    localparam int unsigned ENT = SETS << WB;

    logic [ENT-1:0] dv;                           // the entry has tiles
    logic [ENT-1:0] ow;                           // and they are one owner
    logic [TGB-1:0] tag_mem [ENT];
    logic [NT-1:0]  sh_mem  [ENT];
    logic [WB-1:0]  vrr;                          // the way that is replaced next

    wire [SB-1:0] set = line[SB-1:0];
    logic          free;
    logic [WB-1:0] hway, fway;
    always_comb begin
        hit  = 1'b0;
        hway = '0;
        free = 1'b0;
        fway = '0;
        for (int w = int'(WAYS) - 1; w >= 0; w--) begin
            if (dv[{set, WB'(w)}] && tag_mem[{set, WB'(w)}] == line[LW-1:SB]) begin hit = 1'b1; hway = WB'(w); end
            if (!dv[{set, WB'(w)}]) begin free = 1'b1; fway = WB'(w); end
        end
        sh     = hit ? sh_mem[{set, hway}] : '0;
        own    = hit && ow[{set, hway}];
        v_own  = ow[{set, vrr}];
        full   = !hit && !free;
        v_line = {tag_mem[{set, vrr}], set};
        v_sh   = sh_mem[{set, vrr}];
    end

    wire [SB+WB-1:0] hs = {set, hway};
    wire [SB+WB-1:0] ns = {set, free ? fway : vrr};
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) begin
            /* verilator lint_off WIDTHCONCAT */   // whole-vector reset
            dv  <= '0;
            ow  <= '0;
            /* verilator lint_on WIDTHCONCAT */
            vrr <= '0;
        end else if (upd)
            case (op)
                D_ADD, D_OWN: begin
                    if (!hit) begin
                        dv[ns] <= 1'b1;
                        if (!free) vrr <= (32'(vrr) == WAYS - 1) ? '0 : vrr + 1'b1;
                    end
                    ow[hit ? hs : ns] <= op == D_OWN;
                end
                D_PUTK:  if (own && sh == who) ow[hs] <= 1'b0;
                D_PUTD:  if (own && sh == who) begin ow[hs] <= 1'b0; dv[hs] <= 1'b0; end
                D_KEEP:  if (hit && (sh & who) == '0) dv[hs] <= 1'b0;
                D_CLR:   if (hit) dv[hs] <= 1'b0;
                default: ;
            endcase
    always_ff @(posedge clk)
        if (upd)
            case (op)
                D_ADD:
                    if (hit) sh_mem[hs] <= sh | who;
                    else begin
                        tag_mem[ns] <= line[LW-1:SB];
                        sh_mem[ns]  <= who;
                    end
                D_KEEP:  if (hit) sh_mem[hs] <= sh & who;
                D_OWN: begin
                    if (!hit) tag_mem[ns] <= line[LW-1:SB];
                    sh_mem[hit ? hs : ns] <= who;
                end
                default: ;
            endcase
endmodule : coh_dir
