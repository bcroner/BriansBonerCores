// BriansAGIOptimizer accelerator registers (64-bit, at REGS + offset):
//   0x000  INFO (read): [15:0] MAXN, [23:16] firing buffers, [31:24] RZN lanes,
//          [63:32] graph engine seen-map entries
//   0x010  IRQ_EN: bit 0 RZN engine done, bit 1 graph engine done
//   0x018  IRQ_PEND: write 1 to clear
//   0x020  HART_IRQ: harts that receive the interrupt (MEIP)
//   RZN engine (rzn_engine.sv)
//   0x100  DESC: address of the layer descriptors     0x108  NLAYERS
//   0x110  AMT (REINFORCE, signed)                   0x118  CYCLE (DECAY)
//   0x120  CMD: write 1 forward, 2 reinforce, 3 decay; read bit 0 busy, bit 1 done
//   0x128  FIRESEL: buffer read at 0x200
//   0x200 + 8w  write: input bits 64w..64w+63 (buffer 0); read: buffer FIRESEL
//   Graph engine (graph_engine.sv)
//   0x800  BUCKETS  0x808 PRIME  0x810 ENTRIES  0x818 START  0x820 GOAL  0x828 PATH
//   0x830  CMD: write 1 search; read bit 0 busy, 1 done, 2 found, 3 overflow
//   0x838  LEN (states in the path)   0x840  VISITED (states seen)
module agi_ctrl #(
    parameter int unsigned NUM_HARTS = 4,
    parameter int unsigned LANES     = 4,
    parameter int unsigned MAXN      = 1024,
    parameter int unsigned NB        = 32,
    parameter int unsigned VCAP      = 4096,
    parameter logic [63:0] REGS      = 64'h2000_0000,
    localparam int unsigned NL       = LANES + 1          // RZN lanes, then the graph engine's port
)(
    input  logic                  clk,
    input  logic                  rst_n,
    input  logic                  gm_req,
    input  logic                  gm_we,
    input  logic [63:0]           gm_addr,
    input  logic [63:0]           gm_wdata,
    input  logic [7:0]            gm_wmask,
    output logic                  gm_ack,
    output logic [63:0]           gm_rdata,
    // fabric ports
    output logic [NL-1:0]         l_req,
    output logic [NL-1:0]         l_we,
    output logic [NL-1:0]         l_line,
    output logic [NL-1:0][63:0]   l_addr,
    output logic [NL-1:0][63:0]   l_wdata,
    output logic [NL-1:0][7:0]    l_wmask,
    output logic [NL-1:0][511:0]  l_wline,
    output logic [NL-1:0][63:0]   l_lmask,
    input  logic [NL-1:0]         l_gnt,
    input  logic [NL-1:0][63:0]   l_rdata,
    input  logic [NL-1:0][511:0]  l_rline,
    output logic [NUM_HARTS-1:0]  irq_meip
);
    localparam int unsigned NBB = $clog2(NB);
    localparam int unsigned NIB = $clog2(MAXN);

    wire [63:0] off = gm_addr - REGS;
    wire        wr  = gm_req && gm_we;
    assign gm_ack = gm_req;

    logic [1:0]           irq_en, irq_pend;
    logic [NUM_HARTS-1:0] hart_irq;
    // RZN
    logic [63:0] r_desc;
    logic [31:0] r_n, r_amt, r_cyc;
    logic [NBB-1:0] r_sel;
    logic        r_start, r_busy, r_done, r_dsticky;
    logic [1:0]  r_cmd;
    logic [63:0] r_fire;
    // graph
    logic [63:0] g_buckets, g_entries, g_path;
    logic [31:0] g_prime, g_start_s, g_goal, g_len, g_vis;
    logic        g_start, g_busy, g_done, g_found, g_ovf, g_dsticky;

    rzn_engine #(.LANES(LANES), .MAXN(MAXN), .NB(NB)) u_rzn (
        .clk(clk), .rst_n(rst_n),
        .start(r_start), .cmd(r_cmd), .desc_addr(r_desc), .nlayers(r_n), .amt(r_amt), .cyc(r_cyc),
        .busy(r_busy), .done_pulse(r_done),
        .in_we(wr && off >= 64'h200 && off < 64'h200 + 64'(MAXN) / 64'd8),
        .in_word((NIB-6)'((off - 64'h200) >> 3)), .in_data(gm_wdata),
        .rd_buf(r_sel), .rd_word((NIB-6)'((off - 64'h200) >> 3)), .rd_data(r_fire),
        .l_req(l_req[LANES-1:0]), .l_we(l_we[LANES-1:0]), .l_line(l_line[LANES-1:0]), .l_addr(l_addr[LANES-1:0]),
        .l_wline(l_wline[LANES-1:0]), .l_lmask(l_lmask[LANES-1:0]), .l_gnt(l_gnt[LANES-1:0]),
        .l_rline(l_rline[LANES-1:0])
    );
    assign l_wdata[LANES-1:0] = '0;
    assign l_wmask[LANES-1:0] = '0;

    graph_engine #(.VCAP(VCAP)) u_graph (
        .clk(clk), .rst_n(rst_n),
        .start(g_start), .buckets(g_buckets), .prime(g_prime), .entries(g_entries),
        .start_state(g_start_s), .goal(g_goal), .path(g_path),
        .busy(g_busy), .done_pulse(g_done), .found(g_found), .overflow(g_ovf), .len(g_len), .visited(g_vis),
        .m_req(l_req[LANES]), .m_we(l_we[LANES]), .m_line(l_line[LANES]), .m_addr(l_addr[LANES]),
        .m_wdata(l_wdata[LANES]), .m_wmask(l_wmask[LANES]), .m_gnt(l_gnt[LANES]),
        .m_rdata(l_rdata[LANES]), .m_rline(l_rline[LANES])
    );
    assign l_wline[LANES] = '0;
    assign l_lmask[LANES] = '0;

    always_comb begin
        gm_rdata = '0;
        case (off)
            64'h000: gm_rdata = {32'(VCAP), 8'(LANES), 8'(NB), 16'(MAXN)};
            64'h010: gm_rdata = 64'(irq_en);
            64'h018: gm_rdata = 64'(irq_pend);
            64'h020: gm_rdata = 64'(hart_irq);
            64'h100: gm_rdata = r_desc;
            64'h108: gm_rdata = 64'(r_n);
            64'h120: gm_rdata = {62'd0, r_dsticky, r_busy};
            64'h128: gm_rdata = 64'(r_sel);
            64'h800: gm_rdata = g_buckets;
            64'h808: gm_rdata = 64'(g_prime);
            64'h810: gm_rdata = g_entries;
            64'h830: gm_rdata = {60'd0, g_ovf, g_found, g_dsticky, g_busy};
            64'h838: gm_rdata = 64'(g_len);
            64'h840: gm_rdata = 64'(g_vis);
            default: if (off >= 64'h200 && off < 64'h200 + 64'(MAXN) / 64'd8) gm_rdata = r_fire;
        endcase
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            irq_en <= '0; irq_pend <= '0; hart_irq <= '0;
            r_desc <= '0; r_n <= '0; r_amt <= '0; r_cyc <= '0; r_sel <= '0; r_start <= 1'b0; r_cmd <= '0; r_dsticky <= 1'b0;
            g_buckets <= '0; g_entries <= '0; g_path <= '0; g_prime <= 32'd1; g_start_s <= '0; g_goal <= '0;
            g_start <= 1'b0; g_dsticky <= 1'b0;
        end else begin
            r_start <= 1'b0;
            g_start <= 1'b0;
            if (r_done) begin r_dsticky <= 1'b1; irq_pend[0] <= 1'b1; end
            if (g_done) begin g_dsticky <= 1'b1; irq_pend[1] <= 1'b1; end
            if (wr) begin
                case (off)
                    64'h010: irq_en <= gm_wdata[1:0];
                    64'h018: irq_pend <= irq_pend & ~gm_wdata[1:0];
                    64'h020: hart_irq <= gm_wdata[NUM_HARTS-1:0];
                    64'h100: r_desc <= gm_wdata;
                    64'h108: r_n <= gm_wdata[31:0];
                    64'h110: r_amt <= gm_wdata[31:0];
                    64'h118: r_cyc <= gm_wdata[31:0];
                    64'h120: if (!r_busy && gm_wdata[1:0] != 0) begin r_cmd <= gm_wdata[1:0]; r_start <= 1'b1; r_dsticky <= 1'b0; end
                    64'h128: r_sel <= NBB'(gm_wdata);
                    64'h800: g_buckets <= gm_wdata;
                    64'h808: g_prime <= gm_wdata[31:0];
                    64'h810: g_entries <= gm_wdata;
                    64'h818: g_start_s <= gm_wdata[31:0];
                    64'h820: g_goal <= gm_wdata[31:0];
                    64'h828: g_path <= gm_wdata;
                    64'h830: if (!g_busy && gm_wdata[0]) begin g_start <= 1'b1; g_dsticky <= 1'b0; end
                    default: ;
                endcase
            end
        end
    end

    assign irq_meip = |(irq_pend & irq_en) ? hart_irq : '0;
    wire unused_ok = &{1'b0, gm_wmask, l_rdata[LANES-1:0]};
endmodule : agi_ctrl
