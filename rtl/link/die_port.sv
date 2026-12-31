// A die's port onto the package's links (docs/PACKAGE.md).
//
// One port per die. It holds the die's end of the NLINK links to the other
// dies (3 in a four-die package), gives software a register map to send on
// them, copies whole buffers to another die by itself, and turns what arrives
// into work on this die:
//
//   an arriving write     goes into this die's memory through the port's own
//                         bus master, as the doublewords its mask selects, so
//                         the port needs only the word writes that both the
//                         CPU die's crossbar and the AGI die's fabric offer.
//                         They go through the L3 like any other write; on the
//                         CPU die they ride the store snoop lanes and on the
//                         AGI die they invalidate, so the L1s stay right.
//                         A write outside this die's RAM is dropped and sets
//                         IRQ_PEND bit 9: another die cannot reach this die's
//                         devices.
//   an arriving doorbell  leaves its word in DB_WORD, sets the link's bit in
//                         IRQ_PEND and raises the interrupt. The next doorbell
//                         of that link, and the writes behind it, wait in the
//                         link until software clears the bit, so none is lost.
//
// A link delivers in order, and a doorbell is taken only after every write
// before it has been accepted by memory. So a die sends work by writing the
// payload and then ringing: when the bell is seen, the payload is there.
//
// Registers (REGS + offset; 64-bit accesses only):
//
//   0x000  INFO        read: [7:0] links, [15:8] bytes in a line, [23:16] this die
//   0x008  IRQ_PEND    bit l: a doorbell from link l; bit 8: the copy engine
//                      finished; bit 9: an arriving write was dropped, or a
//                      copy stopped because its source was outside RAM or
//                      its link does not exist (it then does not ring).
//                      Write 1 to clear.
//   0x010  IRQ_EN      which of those interrupt
//   0x018  HART_IRQ    harts 0..63 that take the interrupt (none set: hart 0)
//   0x020 + 8l         DB_WORD: the word of link l's waiting doorbell
//   copy engine: LINES lines from this die's memory to another die's
//   0x080  DMA_SRC     address here, 64-byte aligned
//   0x088  DMA_DST     address on the far die, 64-byte aligned
//   0x090  DMA_LINES   how many; reads back how many are left
//   0x098  DMA_BELL    the word to ring with when the last line has been sent
//   0x0A0  DMA_CMD     write: bit 0 start, bit 1 ring at the end, [9:8] link;
//                      read: bit 0 busy
//   0x100 + 0x40l      link l's send bank, for single lines and doorbells
//     +0x00  TX_ADDR   the far die's address to write (doorbell: the word)
//     +0x08  TX_DATA   write: 8 bytes into the line at TX_OFF
//     +0x10  TX_OFF    byte offset of the next TX_DATA (each one adds 8)
//     +0x18  TX_MASK   byte mask of the line
//     +0x20  TX_CTRL   write 1 to send a line, 2 a doorbell; read bit 0: the
//                      bank still holds the last one, so do not touch it yet
//     +0x28  TX_FLITS  flits sent on this link
//     +0x30  RX_FLITS  flits taken from this link
module die_port #(
    parameter int unsigned NLINK     = 3,         // at most 4
    parameter int unsigned NUM_HARTS = 4,
    parameter int unsigned DIE_ID    = 0,
    parameter logic [63:0] REGS      = 64'h3000_0000,
    parameter logic [63:0] RAM_BASE  = 64'h8000_0000,
    parameter logic [63:0] RAM_BYTES = 64'h10_0000_0000
)(
    input  logic                  clk,
    input  logic                  rst_n,

    // register interface (chip_periph forwards REGS.. to here)
    input  logic                  cfg_req,
    input  logic                  cfg_we,
    input  logic [63:0]           cfg_addr,
    input  logic [63:0]           cfg_wdata,
    output logic                  cfg_ack,
    output logic [63:0]           cfg_rdata,

    // this die's end of each link
    output logic [NLINK-1:0]        tx_valid,
    input  logic [NLINK-1:0]        tx_ready,
    output logic [NLINK-1:0]        tx_doorbell,
    output logic [NLINK-1:0][63:0]  tx_addr,
    output logic [NLINK-1:0][511:0] tx_data,
    output logic [NLINK-1:0][63:0]  tx_mask,
    input  logic [NLINK-1:0]        rx_valid,
    output logic [NLINK-1:0]        rx_ready,
    input  logic [NLINK-1:0]        rx_doorbell,
    input  logic [NLINK-1:0][63:0]  rx_addr,
    input  logic [NLINK-1:0][511:0] rx_data,
    input  logic [NLINK-1:0][63:0]  rx_mask,

    // bus master (tile bus protocol: hold the request until gnt; a line read's
    // data comes in the gnt cycle)
    output logic                  m_req,
    output logic                  m_we,
    output logic                  m_line,
    output logic [63:0]           m_addr,
    output logic [63:0]           m_wdata,
    output logic [7:0]            m_wmask,
    input  logic                  m_gnt,
    input  logic [511:0]          m_rline,

    output logic [NUM_HARTS-1:0]  irq
);
    localparam int unsigned LB = (NLINK > 1) ? $clog2(NLINK) : 1;
    localparam int unsigned IW = 10;               // IRQ_PEND bits
    localparam int unsigned I_DMA = 8, I_ERR = 9;

    function automatic logic in_ram(input logic [63:0] a);
        return a >= RAM_BASE && a - RAM_BASE < RAM_BYTES;
    endfunction

    logic [IW-1:0]          pend, pend_set, pend_clr, en;
    logic [NUM_HARTS-1:0]   hart_irq;
    logic [NLINK-1:0][63:0] db_word, txf, rxf;

    // ---------------- send banks and the copy engine's flits ----------------
    logic [NLINK-1:0][63:0]  s_addr, s_mask;
    logic [NLINK-1:0][511:0] s_data;
    logic [NLINK-1:0][2:0]   s_off;                // in doublewords
    logic [NLINK-1:0]        s_pend, s_bell;

    typedef enum logic [1:0] {D_IDLE, D_READ, D_SEND, D_BELL} dstate_t;
    dstate_t       dst;
    logic [63:0]   d_src, d_dst, d_left, d_bell;
    logic          d_ring;
    logic [LB-1:0] d_link;
    logic [511:0]  d_line;

    wire d_tx   = dst == D_SEND || dst == D_BELL;
    wire d_over = dst == D_READ && !rd && d_left == '0;
    wire d_bad  = dst == D_READ && !rd && d_left != '0 && !in_ram(d_src);
    wire d_sent = d_tx && !s_pend[d_link] && tx_ready[d_link];

    always_comb
        for (int l = 0; l < int'(NLINK); l++) begin        // a send bank goes first
            tx_valid[l]    = s_pend[l] || (d_tx && 32'(d_link) == l);
            tx_doorbell[l] = s_pend[l] ? s_bell[l] : dst == D_BELL;
            tx_addr[l]     = s_pend[l] ? s_addr[l] : (dst == D_BELL ? d_bell : d_dst);
            tx_data[l]     = s_pend[l] ? s_data[l] : d_line;
            tx_mask[l]     = s_pend[l] ? s_mask[l] : '1;
        end

    // ---------------- arriving flits ----------------
    // One at a time, round robin over the links. A doorbell waits in its link
    // while an earlier one from there is still pending; the other links go on.
    logic          r_busy;
    logic [57:0]   r_line;
    logic [63:0]   r_mask;                         // bytes still to write
    logic [511:0]  r_data;
    logic [LB-1:0] last_pick, pick;
    logic          pick_any;
    always_comb begin
        pick_any = 1'b0;
        pick     = '0;
        for (int i = int'(NLINK); i >= 1; i--) begin
            logic [LB-1:0] l;
            l = LB'((32'(last_pick) + 32'(i)) % NLINK);
            if (rx_valid[l] && !(rx_doorbell[l] && pend[4'(l)])) begin
                pick_any = 1'b1;
                pick     = l;
            end
        end
        for (int l = 0; l < int'(NLINK); l++)
            rx_ready[l] = !r_busy && pick_any && 32'(pick) == l;
    end

    logic [2:0] dw;                                // the next doubleword to write
    always_comb begin
        dw = '0;
        for (int d = 7; d >= 0; d--)
            if (|r_mask[8*d +: 8]) dw = 3'(d);
    end
    wire [63:0] r_rest = r_mask & ~(64'hFF << (8 * 32'(dw)));

    // ---------------- bus master: arriving writes and copy reads ----------------
    // They take turns, and a request once made is held until it is granted.
    logic rd;                                      // a copy read has the bus
    assign m_req   = rd || r_busy;
    assign m_we    = !rd;
    assign m_line  = rd;
    assign m_addr  = rd ? {d_src[63:6], 6'd0} : {r_line, dw, 3'd0};
    assign m_wdata = r_data[64 * 32'(dw) +: 64];
    assign m_wmask = r_mask[8 * 32'(dw) +: 8];
    wire   w_gnt   = !rd && r_busy && m_gnt;

    // ---------------- registers ----------------
    /* verilator lint_off UNUSEDSIGNAL */
    wire [63:0]   off  = cfg_addr - REGS;
    wire [63:0]   bank = (off - 64'h100) >> 6;
    /* verilator lint_on UNUSEDSIGNAL */
    wire          wr      = cfg_req && cfg_we;
    wire          in_bank = off >= 64'h100 && off < 64'h100 + 64'h40 * 64'(NLINK);
    wire          in_word = off >= 64'h020 && off < 64'h020 + 64'h8 * 64'(NLINK);
    wire [LB-1:0] bs      = LB'(bank);
    wire [LB-1:0] ws      = LB'((off - 64'h020) >> 3);
    wire          d_start = wr && off == 64'h0A0 && cfg_wdata[0] && dst == D_IDLE;
    wire          d_known = 32'(cfg_wdata[9:8]) < NLINK;
    assign cfg_ack = cfg_req;

    always_comb begin
        cfg_rdata = '0;
        if (in_bank)
            case (off[5:0])
                6'h00: cfg_rdata = s_addr[bs];
                6'h10: cfg_rdata = {58'd0, s_off[bs], 3'd0};
                6'h18: cfg_rdata = s_mask[bs];
                6'h20: cfg_rdata = {63'd0, s_pend[bs]};
                6'h28: cfg_rdata = txf[bs];
                6'h30: cfg_rdata = rxf[bs];
                default: ;
            endcase
        else if (in_word) cfg_rdata = db_word[ws];
        else
            case (off)
                64'h000: cfg_rdata = {40'd0, 8'(DIE_ID), 8'd64, 8'(NLINK)};
                64'h008: cfg_rdata = 64'(pend);
                64'h010: cfg_rdata = 64'(en);
                64'h018: cfg_rdata = 64'(hart_irq);
                64'h080: cfg_rdata = d_src;
                64'h088: cfg_rdata = d_dst;
                64'h090: cfg_rdata = d_left;
                64'h098: cfg_rdata = d_bell;
                64'h0A0: cfg_rdata = {63'd0, dst != D_IDLE};
                default: ;
            endcase
    end

    // a bit that is set and cleared in the same cycle stays set
    always_comb begin
        pend_set = '0;
        pend_clr = (wr && off == 64'h008) ? cfg_wdata[IW-1:0] : '0;
        if (!r_busy && pick_any) begin
            if (rx_doorbell[pick])          pend_set[4'(pick)] = 1'b1;
            else if (!in_ram(rx_addr[pick])) pend_set[I_ERR]   = 1'b1;
        end
        if (d_bad || (d_start && !d_known)) begin
            pend_set[I_ERR] = 1'b1;
            pend_set[I_DMA] = 1'b1;
        end
        if ((dst == D_BELL && d_sent) || (d_over && !d_ring)) pend_set[I_DMA] = 1'b1;
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pend      <= '0;
            en        <= '0;
            hart_irq  <= '0;
            s_pend    <= '0;
            s_bell    <= '0;
            s_off     <= '0;
            s_addr    <= '0;
            s_mask    <= '0;
            s_data    <= '0;
            r_busy    <= 1'b0;
            r_line    <= '0;
            r_mask    <= '0;
            r_data    <= '0;
            last_pick <= '0;
            db_word   <= '0;
            txf       <= '0;
            rxf       <= '0;
            dst       <= D_IDLE;
            rd        <= 1'b0;
            d_src     <= '0;
            d_dst     <= '0;
            d_left    <= '0;
            d_bell    <= '0;
            d_ring    <= 1'b0;
            d_link    <= '0;
            d_line    <= '0;
        end else begin
            pend <= (pend & ~pend_clr) | pend_set;
            for (int l = 0; l < int'(NLINK); l++) begin
                if (tx_valid[l] && tx_ready[l]) txf[l] <= txf[l] + 64'd1;
                if (rx_valid[l] && rx_ready[l]) rxf[l] <= rxf[l] + 64'd1;
                if (s_pend[l] && tx_ready[l]) s_pend[l] <= 1'b0;
            end

            // arriving flits
            if (!r_busy && pick_any) begin
                last_pick <= pick;
                if (rx_doorbell[pick]) db_word[pick] <= rx_addr[pick];
                else begin
                    r_busy <= in_ram(rx_addr[pick]) && rx_mask[pick] != '0;
                    r_line <= rx_addr[pick][63:6];
                    r_mask <= rx_mask[pick];
                    r_data <= rx_data[pick];
                end
            end
            if (w_gnt) begin
                r_mask <= r_rest;
                if (r_rest == '0) r_busy <= 1'b0;
            end

            // copy engine
            case (dst)
                D_IDLE: if (d_start && d_known) begin
                    dst    <= D_READ;
                    d_link <= LB'(cfg_wdata[9:8]);
                    d_ring <= cfg_wdata[1];
                end
                D_READ:
                    if (rd) begin
                        if (m_gnt) begin
                            rd     <= 1'b0;
                            d_line <= m_rline;
                            dst    <= D_SEND;
                        end
                    end else if (d_bad) begin      // DMA_LINES says how many were not sent
                        dst <= D_IDLE;
                    end else if (d_over) begin
                        dst <= d_ring ? D_BELL : D_IDLE;
                    end else if (!r_busy || m_gnt) begin
                        rd <= 1'b1;
                    end
                D_SEND: if (d_sent) begin
                    d_src  <= d_src + 64'd64;
                    d_dst  <= d_dst + 64'd64;
                    d_left <= d_left - 64'd1;
                    dst    <= D_READ;
                end
                D_BELL: if (d_sent) dst <= D_IDLE;
                default: dst <= D_IDLE;
            endcase

            // register writes
            if (wr) begin
                if (in_bank) begin
                    if (!s_pend[bs])
                        case (off[5:0])
                            6'h00: s_addr[bs] <= cfg_wdata;
                            6'h08: begin
                                s_data[bs][64 * 32'(s_off[bs]) +: 64] <= cfg_wdata;
                                s_off[bs] <= s_off[bs] + 3'd1;
                            end
                            6'h10: s_off[bs]  <= cfg_wdata[5:3];
                            6'h18: s_mask[bs] <= cfg_wdata;
                            6'h20: if (cfg_wdata[1:0] != 2'd0) begin
                                s_pend[bs] <= 1'b1;
                                s_bell[bs] <= cfg_wdata[1];
                            end
                            default: ;
                        endcase
                end else begin
                    case (off)
                        64'h010: en       <= cfg_wdata[IW-1:0];
                        64'h018: hart_irq <= NUM_HARTS'(cfg_wdata);
                        64'h080: if (dst == D_IDLE) d_src  <= cfg_wdata;
                        64'h088: if (dst == D_IDLE) d_dst  <= cfg_wdata;
                        64'h090: if (dst == D_IDLE) d_left <= cfg_wdata;
                        64'h098: if (dst == D_IDLE) d_bell <= cfg_wdata;
                        default: ;
                    endcase
                end
            end
        end
    end

    assign irq = |(pend & en) ? (hart_irq == '0 ? NUM_HARTS'(1) : hart_irq) : '0;
endmodule : die_port
