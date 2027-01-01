// The DRAM side of a memory controller (mem_ctrl.sv): the commands and data
// one HBM pseudo-channel's PHY carries per controller cycle, as on a DFI
// interface. HBM has separate row and column command buses, so one of each
// can go out per cycle.
//
// A 64-byte line is two bursts of 32 bytes (BL8 on a 32-bit pseudo-channel): one
// RD or WR here stands for both, and moves 32 bytes in each of two cycles.
package mem_pkg;
    localparam int unsigned BKB = 4;           // 16 banks, bank group = bank[1:0]
    localparam int unsigned COB = 4;           // 16 lines per 1 KB page
    localparam int unsigned RWB = 24;          // row bits carried; a channel uses fewer

    typedef enum logic [2:0] { ROW_NOP = 3'd0, ROW_ACT = 3'd1, ROW_PRE = 3'd2, ROW_PREA = 3'd3, ROW_REF = 3'd4 } row_cmd_e;
    typedef enum logic [1:0] { COL_NOP = 2'd0, COL_RD = 2'd1, COL_WR = 2'd2 } col_cmd_e;

    typedef struct packed {
        row_cmd_e       rcmd;
        logic [BKB-1:0] rbank;
        logic [RWB-1:0] row;
        col_cmd_e       ccmd;
        logic [BKB-1:0] cbank;
        logic [COB-1:0] col;
        logic           wvalid;                // write data, WL cycles after its WR
        logic [31:0]    wmask;                 // 1: write this byte
        logic [255:0]   wdata;
    } dram_cmd_t;
endpackage : mem_pkg
