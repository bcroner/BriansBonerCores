package brians_arch_pkg;

    // ADDR_WIDTH, INST_WIDTH and CACHE_BITS document the architecture; the types below use them literally.
    /* verilator lint_off UNUSEDPARAM */
    localparam int unsigned ADDR_WIDTH      = 64;
    localparam int unsigned INST_WIDTH      = 320; // 5 x 64-bit fields
    localparam int unsigned CACHE_BITS      = 16;  // 16 bits per memory block
    /* verilator lint_on UNUSEDPARAM */
    localparam int unsigned UNIT_NAND_COUNT = 256; // 128->64->32->16->8->4->2->1 + root feedback
    localparam int unsigned UNIT_IO_WIDTH   = 256; // 256-bit bidirectional I/O port per unit
    localparam int unsigned TILE_ROWS       = 16;  // 16 horizontal lanes (16 RISC-V lane cores)
    localparam int unsigned TILE_COLS       = 16;  // 16 vertical NAND units per lane

    // 320-bit uniform NAND dataflow instruction packet
    typedef struct packed {
        logic [63:0] pid;            // Process ID (isolated silicon/OS space)
        logic [63:0] l_addr;         // Left NAND operand bit-address
        logic [63:0] r_addr;         // Right NAND operand bit-address
        logic [63:0] wb_addr;        // Write-back destination bit-address
        logic [63:0] cond_branch_ip; // Conditional branch IP taken if NAND output == 1
    } nand_inst_t;

    // 16-bit local memory block with Clean/Dirty & Read-Ack dependency bits
    typedef struct packed {
        logic [63:0] tag_block_addr; // Block-aligned base bit address (addr[63:4])
        logic [63:0] pid;            // Owning Process ID
        logic [15:0] data;           // 16 individual data bits
        logic [15:0] clean;          // 1 = CLEAN (written & valid to read), 0 = DIRTY (pending write)
        logic [15:0] read_ack;       // 1 = Consumed by downstream reader (safe to overwrite)
    } cache_block16_t;

    // Single-line serial protocol states between RISC-V StripperOS core and 256-NAND unit
    typedef enum logic [2:0] {
        PROTO_IDLE       = 3'd0,
        PROTO_LOAD_INST  = 3'd1,
        PROTO_LOAD_CACHE = 3'd2,
        PROTO_EXEC_TREE  = 3'd3,
        PROTO_DRAIN_IO   = 3'd4
    } unit_proto_state_t;

endpackage : brians_arch_pkg
