// A stand-in for a package die whose RTL lives in another repository:
// BriansSupercompute (bcroner/BriansSupercompute) and BriansArch
// (bcroner/BriansArch). See docs/PACKAGE.md.
//
// It does none of those dies' compute. It is what the package needs from them
// to bring the links up and test them: a small memory that takes arriving
// writes, and a mailbox that answers when it is rung.
//
// The mailbox: a doorbell's word is the address of a request line that has
// been written into the stub's memory before it.
//
//   dw 0   address to write the answer to, on the die it goes to
//   dw 1   bit 8 set: answer over this die's link [1:0]; clear: over the link
//          the doorbell came from
//   dw 2, 3   become dw 0 and 1 of the answer
//   dw 4..7   each comes back one larger
//
// The answer is one line, followed by a doorbell whose word is the address of
// that line. So an answer is itself a request, and a line can be sent around
// the package from die to die, each one adding 1. A doorbell whose word is
// not a line of the stub's memory is counted and otherwise ignored.
module die_stub #(
    parameter int unsigned NLINK    = 3,
    parameter int unsigned LINES    = 256,        // 64-byte lines of memory (power of 2)
    parameter logic [63:0] RAM_BASE = 64'h8000_0000
)(
    input  logic                    clk,
    input  logic                    rst_n,
    // this die's end of each link
    output logic [NLINK-1:0]        lk_tx_valid,
    input  logic [NLINK-1:0]        lk_tx_ready,
    output logic [NLINK-1:0]        lk_tx_doorbell,
    output logic [NLINK-1:0][63:0]  lk_tx_addr,
    output logic [NLINK-1:0][511:0] lk_tx_data,
    output logic [NLINK-1:0][63:0]  lk_tx_mask,
    input  logic [NLINK-1:0]        lk_rx_valid,
    output logic [NLINK-1:0]        lk_rx_ready,
    input  logic [NLINK-1:0]        lk_rx_doorbell,
    input  logic [NLINK-1:0][63:0]  lk_rx_addr,
    input  logic [NLINK-1:0][511:0] lk_rx_data,
    input  logic [NLINK-1:0][63:0]  lk_rx_mask,
    // what the stub has seen
    output logic [63:0]             doorbells,
    output logic [63:0]             writes
);
    localparam int unsigned AB = (LINES > 1) ? $clog2(LINES) : 1;
    localparam int unsigned LB = (NLINK > 1) ? $clog2(NLINK) : 1;

    logic [511:0] mem [LINES];

    // the answer being sent: the line, then its doorbell
    typedef enum logic [1:0] {A_IDLE, A_LINE, A_BELL} astate_t;
    astate_t       ast;
    logic [LB-1:0] a_link;
    logic [63:0]   a_addr;
    logic [511:0]  a_data;

    // take one flit a cycle, round robin; doorbells wait while an answer goes out
    logic [LB-1:0] last_pick, pick;
    logic          pick_any;
    always_comb begin
        pick_any = 1'b0;
        pick     = '0;
        for (int i = int'(NLINK); i >= 1; i--) begin
            logic [LB-1:0] l;
            l = LB'((32'(last_pick) + 32'(i)) % NLINK);
            if (lk_rx_valid[l] && !(lk_rx_doorbell[l] && ast != A_IDLE)) begin
                pick_any = 1'b1;
                pick     = l;
            end
        end
        for (int l = 0; l < int'(NLINK); l++) begin
            lk_rx_ready[l]    = pick_any && 32'(pick) == l;
            lk_tx_valid[l]    = ast != A_IDLE && 32'(a_link) == l;
            lk_tx_doorbell[l] = ast == A_BELL;
            lk_tx_addr[l]     = a_addr;
            lk_tx_data[l]     = a_data;
            lk_tx_mask[l]     = '1;
        end
    end

    wire [63:0]    off   = lk_rx_addr[pick] - RAM_BASE;
    wire           here  = lk_rx_addr[pick] >= RAM_BASE && off < 64'(LINES) * 64'd64;
    wire [AB-1:0]  ln    = off[6 +: AB];
    wire [511:0]   rq    = mem[ln];
    wire           asked = here && off[5:0] == 6'd0;
    wire [LB-1:0]  via   = LB'(rq[64 +: 2]);

    always_ff @(posedge clk)
        if (pick_any && !lk_rx_doorbell[pick] && here)
            for (int b = 0; b < 64; b++)
                if (lk_rx_mask[pick][b]) mem[ln][8*b +: 8] <= lk_rx_data[pick][8*b +: 8];

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            last_pick <= '0;
            ast       <= A_IDLE;
            a_link    <= '0;
            a_addr    <= '0;
            a_data    <= '0;
            doorbells <= '0;
            writes    <= '0;
        end else begin
            if (ast != A_IDLE && lk_tx_ready[a_link]) ast <= (ast == A_LINE) ? A_BELL : A_IDLE;
            if (pick_any) begin
                last_pick <= pick;
                if (!lk_rx_doorbell[pick]) writes <= writes + 64'd1;
                else begin
                    doorbells <= doorbells + 64'd1;
                    if (asked) begin
                        ast    <= A_LINE;
                        a_link <= rq[72] ? via : pick;
                        a_addr <= rq[63:0];
                        a_data[127:0] <= rq[255:128];
                        a_data[255:128] <= '0;
                        for (int d = 4; d < 8; d++) a_data[64*d +: 64] <= rq[64*d +: 64] + 64'd1;
                    end
                end
            end
        end
    end
endmodule : die_stub
