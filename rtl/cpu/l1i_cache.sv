// BriansChip L1 instruction cache: direct-mapped, 64-byte lines.
//
// Fetch side: the words from fetch_addr_i to the end of its line (at most
// DECODE_WIDTH + 1 of them), combinationally, with ready_o = hit. A second
// port reads one word at fetch2_addr_i: the upper half of a 32-bit instruction
// that runs into the next line or page (looked up once the first hits). On a miss the
// line is requested on the tile bus (held until granted) and installed when it
// arrives; fetch retries. Every address is cacheable (the boot ROM too).
//
// Coherence: a store snoop or a line invalidation to a cached line removes
// it, and a refill that such a write touches while in flight is not installed.
// So code written by a store (or by DMA) is fetched fresh afterwards.
//
// A refill that is not installed is still what memory held when it was asked
// for, and the fetch that waited for it may use it: it is kept aside for the
// next fetch only (two lines: an instruction can lie across two). Otherwise
// cores whose lines keep taking each other's place in the directory
// (cpu_xbar.sv) could wait for ever. Not after a
// pipeline flush, though: FENCE.I is one, and what is fetched after it has to
// be what memory holds then.
/* verilator lint_off UNUSEDSIGNAL */   // low address bits of the line-granular inputs
module l1i_cache
    import riscv_mclass_pkg::*;
#(
    parameter int unsigned LINES   = 512,       // 32 KB
    parameter int unsigned SNOOP_K = 1,         // store snoops per cycle
    parameter int unsigned INV_K   = 1          // line invalidations per cycle
)(
    input  logic                    clk,
    input  logic                    rst_n,

    input  logic [XLEN-1:0]         fetch_addr_i,
    input  logic                    fetch_en_i,      // fetch_addr_i is a valid physical address
    output logic [31:0]             rdata_o  [DECODE_WIDTH+1],
    output logic                    ready_o,
    output logic [$clog2(DECODE_WIDTH+2)-1:0] count_o,
    input  logic [XLEN-1:0]         fetch2_addr_i,
    input  logic                    fetch2_en_i,
    output logic [31:0]             rdata2_o,
    output logic                    ready2_o,

    output logic                    bus_req_o,
    output logic [63:0]             bus_addr_o,
    input  logic                    bus_gnt_i,
    input  logic [511:0]            bus_rline_i,

    input  logic [SNOOP_K-1:0]       snoop_valid_i,
    input  logic [SNOOP_K-1:0][63:0] snoop_addr_i,
    input  logic [INV_K-1:0]         inval_valid_i,
    input  logic [INV_K-1:0][63:0]   inval_addr_i,
    input  logic                     flush_i          // the pipeline starts over
);
    localparam int unsigned IB = $clog2(LINES);
    localparam int unsigned TB = 64 - 6 - IB;
    localparam int unsigned CW = $clog2(DECODE_WIDTH + 2);

    logic [LINES-1:0] valid;
    logic [TB-1:0]    tag  [LINES];
    logic [511:0]     data [LINES];

    wire [IB-1:0] idx = fetch_addr_i[6 +: IB];
    wire [TB-1:0] atg = fetch_addr_i[63 -: TB];
    // the lines kept aside: 0 for the fetch's own line, 1 for another
    logic [1:0]        tb_v;
    logic [1:0][57:0]  tb_l;
    logic [1:0][511:0] tb_d;
    wire  [1:0]   tb1  = {tb_v[1] && tb_l[1] == fetch_addr_i[63:6],  tb_v[0] && tb_l[0] == fetch_addr_i[63:6]};
    wire  [1:0]   tb2  = {tb_v[1] && tb_l[1] == fetch2_addr_i[63:6], tb_v[0] && tb_l[0] == fetch2_addr_i[63:6]};
    wire          tbm  = tb1 != '0;
    wire          tbm2 = tb2 != '0;
    wire          hit = (valid[idx] && tag[idx] == atg) || tbm;
    wire [IB-1:0] idx2 = fetch2_addr_i[6 +: IB];
    wire          hit2 = (valid[idx2] && tag[idx2] == fetch2_addr_i[63 -: TB]) || tbm2;
    wire  [511:0] line1 = tb1[0] ? tb_d[0] : tb1[1] ? tb_d[1] : data[idx];
    wire  [511:0] line2 = tb2[0] ? tb_d[0] : tb2[1] ? tb_d[1] : data[idx2];
    assign ready2_o = hit2;
    assign rdata2_o = line2[32 * 32'(fetch2_addr_i[5:2]) +: 32];

    always_comb begin
        int unsigned w0, left;
        w0   = 32'(fetch_addr_i[5:2]);          // first 32-bit word in the line
        left = 16 - w0;
        count_o = CW'(left < DECODE_WIDTH + 1 ? left : DECODE_WIDTH + 1);
        for (int i = 0; i < int'(DECODE_WIDTH) + 1; i++)
            rdata_o[i] = (w0 + 32'(i) < 16) ? line1[(w0 + 32'(i)) * 32 +: 32] : 32'h0000_0013;   // nop past the line
    end
    assign ready_o = hit;

    // refill in flight
    logic        pend, poison, nouse;             // nouse: asked for before a flush
    logic [63:0] p_addr;
    wire         miss1 = fetch_en_i && !hit;
    wire         miss2 = fetch_en_i && hit && fetch2_en_i && !hit2;
    wire  [63:0] miss_addr = miss2 ? {fetch2_addr_i[63:6], 6'd0} : {fetch_addr_i[63:6], 6'd0};
    assign bus_req_o  = pend || miss1 || miss2;
    assign bus_addr_o = pend ? p_addr : miss_addr;
    logic touch;
    always_comb begin
        touch = 1'b0;
        for (int k = 0; k < int'(INV_K); k++)
            if (inval_valid_i[k] && inval_addr_i[k][63:6] == bus_addr_o[63:6]) touch = 1'b1;
        for (int k = 0; k < int'(SNOOP_K); k++)
            if (snoop_valid_i[k] && snoop_addr_i[k][63:6] == bus_addr_o[63:6]) touch = 1'b1;
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            valid  <= '0;
            pend   <= 1'b0;
            poison <= 1'b0;
            nouse  <= 1'b0;
            tb_v   <= '0;
            p_addr <= '0;
        end else begin
            // the lines kept aside serve one fetch
            if (flush_i || (fetch_en_i && !miss1 && !miss2)) tb_v <= '0;
            if (bus_req_o && bus_gnt_i) begin
                pend   <= 1'b0;
                poison <= 1'b0;
                nouse  <= 1'b0;
                if (!(pend && poison) && !touch) begin
                    valid[bus_addr_o[6 +: IB]] <= 1'b1;
                    tag[bus_addr_o[6 +: IB]]   <= bus_addr_o[63 -: TB];
                    data[bus_addr_o[6 +: IB]]  <= bus_rline_i;
                end else if (!(pend && nouse) && !flush_i) begin
                    tb_v[bus_addr_o[63:6] != fetch_addr_i[63:6]] <= 1'b1;
                    tb_l[bus_addr_o[63:6] != fetch_addr_i[63:6]] <= bus_addr_o[63:6];
                    tb_d[bus_addr_o[63:6] != fetch_addr_i[63:6]] <= bus_rline_i;
                end
            end else if (bus_req_o) begin
                if (flush_i) nouse <= 1'b1;
                if (!pend) begin
                    pend   <= 1'b1;
                    p_addr <= miss_addr;
                end
                if (touch) poison <= 1'b1;
            end
            for (int k = 0; k < int'(SNOOP_K); k++)
                if (snoop_valid_i[k] && valid[snoop_addr_i[k][6 +: IB]] &&
                    tag[snoop_addr_i[k][6 +: IB]] == snoop_addr_i[k][63 -: TB])
                    valid[snoop_addr_i[k][6 +: IB]] <= 1'b0;
            for (int k = 0; k < int'(INV_K); k++)
                if (inval_valid_i[k] && valid[inval_addr_i[k][6 +: IB]] && tag[inval_addr_i[k][6 +: IB]] == inval_addr_i[k][63 -: TB])
                    valid[inval_addr_i[k][6 +: IB]] <= 1'b0;
        end
    end
endmodule : l1i_cache
/* verilator lint_on UNUSEDSIGNAL */
