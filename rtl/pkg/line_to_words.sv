// A master that moves 64-byte lines, on a bus whose stores are 8 bytes (the
// CPU die's crossbar, where every store is also a snoop). A line write becomes
// one store per doubleword that has bytes to write; a line read passes through.
module line_to_words (
    input  logic         clk,
    input  logic         rst_n,
    input  logic         i_req,
    input  logic         i_we,
    input  logic [63:0]  i_addr,        // 64-byte aligned
    input  logic [511:0] i_wline,
    input  logic [63:0]  i_lmask,
    output logic         i_gnt,
    output logic         o_req,
    output logic         o_we,
    output logic         o_line,
    output logic [63:0]  o_addr,
    output logic [63:0]  o_wdata,
    output logic [7:0]   o_wmask,
    input  logic         o_gnt
);
    logic [7:0] done;                   // doublewords already written
    logic [7:0] todo;
    logic [2:0] w;
    always_comb begin
        for (int k = 0; k < 8; k++) todo[k] = |i_lmask[8*k +: 8] && !done[k];
        w = 3'd0;
        for (int k = 7; k >= 0; k--) if (todo[k]) w = 3'(k);
    end
    wire last = (todo & ~(8'd1 << w)) == '0;
    assign o_req   = i_req && (!i_we || todo != '0);
    assign o_we    = i_we;
    assign o_line  = !i_we;
    assign o_addr  = i_we ? {i_addr[63:6], w, 3'd0} : i_addr;
    assign o_wdata = i_wline[64 * 32'(w) +: 64];
    assign o_wmask = i_we ? i_lmask[8 * 32'(w) +: 8] : 8'h00;
    assign i_gnt   = i_req && (i_we ? (todo == '0 || (o_gnt && last)) : o_gnt);
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n)              done <= '0;
        else if (i_gnt)          done <= '0;
        else if (o_gnt && i_we)  done[w] <= 1'b1;
endmodule : line_to_words
