// BriansBonerCores die-to-die links: the packets of the transaction layer.
//
// Two channels each way. Requests are delivered and performed in order, so
// a doorbell sent after data arrives after the data. Completions have their
// own channel, which the receiver always drains, so requests that wait for
// completions can never block them.
package die_link_pkg;
    localparam int unsigned ND = 4;                   // dies in a package
    /* verilator lint_off UNUSEDPARAM */              // a die names only some of its peers
    localparam int unsigned HTW = 3;                  // tag on the dies' memory channels: an L3 slice's miss slot
    localparam logic [1:0] DIE_CPU = 2'd0, DIE_AGI = 2'd1, DIE_SC = 2'd2, DIE_ARCH = 2'd3;
    /* verilator lint_on UNUSEDPARAM */

    typedef enum logic [2:0] {
        LK_MEM_WR = 3'd0,     // write up to 64 bytes of a line of the peer's memory (posted)
        LK_MEM_RD = 3'd1,     // read a line
        LK_REG_WR = 3'd2,     // write 8 bytes of the peer's accelerator registers (posted)
        LK_REG_RD = 3'd3,     // read 8 bytes of them
        LK_MSG    = 3'd4,     // doorbell with a 64-bit payload (posted)
        LK_FLUSH  = 3'd5      // answered once every earlier write is in memory; err: one was refused
    } lk_op_e;

    typedef struct packed {
        lk_op_e       op;
        logic [7:0]   tag;    // returned with the completion
        logic [63:0]  addr;
        logic [63:0]  mask;   // byte mask (register accesses: bits 7:0)
        logic [511:0] data;
    } link_req_t;

    typedef struct packed {
        logic [7:0]   tag;
        logic         err;    // the peer has nothing at that address
        logic [511:0] data;
    } link_cpl_t;
endpackage : die_link_pkg
