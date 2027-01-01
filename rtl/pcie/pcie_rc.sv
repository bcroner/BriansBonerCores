// PCI Express root port for one device, the NVMe drive: x4, transaction layer
// and data link layer (pcie_dl.sv). The physical layer is bought (its
// interface is in pcie_dl.sv).
//
// Seen from the cores (offsets in the port's 256 MB window):
//   0x000_0000  registers
//       0x00  STATUS   [0] link up, [1] in L0, [7:4] INTA..INTD asserted
//       0x08  ERR      write 1 to clear: [0] an access from here got no answer or
//                      an error, [1] a device access outside the DMA window,
//                      [2] a request this port does not support
//       0x10  MSI_PEND write 1 to clear, 32 vectors
//       0x18  MSI_EN
//       0x20  DMA_BASE, 0x28 DMA_LIMIT: the memory the device may reach
//             (64-byte lines); all of it after reset
//       0x30  COUNTS   [31:0] damaged packets, [63:32] replays
//   0x010_0000  ECAM of bus 0. The device is device 0; the rest reads all ones
//   0x800_0000  128 MB: memory requests to the device, address = bus address
// A write to the device is posted; a read, and any configuration access, waits
// for its completion. No link, no answer or an error reads all ones.
//
// Seen from the device: memory at its physical addresses, through the die's
// coherent crossbar, so no cache needs flushing. Requests are handled in
// order: a read, an MSI or an interrupt message sees every write before it
// done. Reads of up to 4 KB are answered in completions of up to 128 bytes, up to
// 8 of them being fetched at a time. MSI: a write of a vector number to
// MSI_ADDR.
module pcie_rc
    import pcie_pkg::*;
#(
    parameter logic [63:0] RAM_BASE  = 64'h8000_0000,
    parameter logic [63:0] RAM_BYTES = 64'h8_0000_0000,
    parameter logic [63:0] MSI_ADDR  = 64'h2000_1000,
    parameter int unsigned TIMEOUT   = 1 << 20                 // cycles a completion may take
)(
    input  logic         clk,
    input  logic         rst_n,
    // from the cores: one access at a time, held until ack
    input  logic         s_req,
    input  logic         s_we,
    input  logic [27:0]  s_off,
    input  logic [63:0]  s_wdata,
    input  logic [7:0]   s_wmask,                              // on reads: the bytes wanted
    output logic         s_ack,
    output logic [63:0]  s_rdata,
    output logic         irq,                                  // any enabled MSI vector, or INTx
    output logic [3:0]   intx,
    // memory: 64-byte lines, as in die_port.sv
    output logic         m_req,
    output logic         m_we,
    output logic [5:0]   m_id,
    output logic [63:0]  m_addr,
    output logic [511:0] m_wline,
    output logic [63:0]  m_lmask,
    input  logic         m_acc,
    input  logic         m_rsp_valid,
    input  logic [5:0]   m_rsp_id,
    input  logic [511:0] m_rsp_line,
    // PHY (pcie_dl.sv)
    input  logic         phy_up,
    input  logic         phy_l0,
    output logic         phy_recover,
    output logic [127:0] phy_tx,
    input  logic         phy_rx_valid,
    input  logic [127:0] phy_rx
);
    logic        up, tx_valid, tx_ready, rx_valid, rx_ready;
    tlp_t        tx, rx;
    logic [31:0] n_bad, n_replay;
    pcie_dl u_dl (
        .clk(clk), .rst_n(rst_n), .dl_up(up),
        .tx_valid(tx_valid), .tx_ready(tx_ready), .tx(tx), .rx_valid(rx_valid), .rx_ready(rx_ready), .rx(rx),
        .phy_up(phy_up), .phy_l0(phy_l0), .phy_recover(phy_recover), .phy_tx(phy_tx),
        .phy_rx_valid(phy_rx_valid), .phy_rx(phy_rx), .n_bad(n_bad), .n_replay(n_replay)
    );

    // ================ accesses from the cores ================
    logic [31:0] msi_pend, msi_en;
    logic [57:0] dma_base, dma_limit;
    logic [2:0]  err;
    assign irq = (msi_pend & msi_en) != '0 || intx != '0;
    wire   is_reg = s_off[27:20] == 8'h00;
    wire   is_cfg = s_off[27:20] == 8'h01;
    wire   is_mem = s_off[27];
    wire   to_dev = s_req && ((is_cfg && s_off[19:15] == '0) || is_mem);
    wire   lo     = s_wmask[3:0] != '0;
    wire   hi     = s_wmask[7:4] != '0;

    typedef enum logic [2:0] { H_IDLE, H_SEND, H_WAIT, H_ACK } hst_e;
    hst_e        hs;
    logic [7:0]  h_tag;
    logic [31:0] h_time;
    logic [63:0] h_data;
    logic        h_bad;                                        // the completion that is here carries an error
    logic        c_here;
    tlp_t        h_tlp;
    always_comb begin
        h_tlp      = '0;
        h_tlp.data = s_we;
        if (is_cfg) begin                                      // one DW
            h_tlp.len  = s_we ? 6'd1 : 6'd0;
            h_tlp.h[0] = {s_we ? T_CFGWR0 : T_CFGRD0, 14'd0, 10'd1};
            h_tlp.h[1] = {16'd0, h_tag, 4'd0, lo ? s_wmask[3:0] : s_wmask[7:4]};
            h_tlp.h[2] = {8'd0, s_off[19:12], 4'd0, s_off[11:3], !lo, 2'b00};
            h_tlp.d[0] = lo ? s_wdata[31:0] : s_wdata[63:32];
        end else begin
            h_tlp.len  = !s_we ? 6'd0 : (lo && hi) ? 6'd2 : 6'd1;
            h_tlp.h[0] = {s_we ? T_MWR32 : T_MRD32, 14'd0, (lo && hi) ? 10'd2 : 10'd1};
            h_tlp.h[1] = {16'd0, h_tag, (lo && hi) ? s_wmask[7:4] : 4'd0, lo ? s_wmask[3:0] : s_wmask[7:4]};
            h_tlp.h[2] = {4'h2, s_off[27:3], !lo, 2'b00};       // the window is at 0x2000_0000 on both sides
            h_tlp.d[0] = lo ? s_wdata[31:0] : s_wdata[63:32];
            h_tlp.d[1] = s_wdata[63:32];
        end
    end
    wire h_posted = is_mem && s_we;
    assign s_ack  = s_req && (to_dev ? hs == H_ACK : 1'b1);

    always_comb begin
        s_rdata = '1;
        if (to_dev) s_rdata = h_data;
        else if (is_reg)
            case (s_off[19:0])
                20'h00:  s_rdata = {56'd0, intx, 2'd0, phy_l0, up};
                20'h08:  s_rdata = 64'(err);
                20'h10:  s_rdata = 64'(msi_pend);
                20'h18:  s_rdata = 64'(msi_en);
                20'h20:  s_rdata = {dma_base, 6'd0};
                20'h28:  s_rdata = {dma_limit, 6'd0};
                20'h30:  s_rdata = {n_replay, n_bad};
                default: s_rdata = '0;
            endcase
    end

    // ================ TLPs from the device ================
    wire [7:0]  ft    = rx.h[0][31:24];
    wire        i_mwr = rx_valid && (ft == T_MWR32 || ft == T_MWR64);
    wire        i_mrd = rx_valid && (ft == T_MRD32 || ft == T_MRD64);
    wire        i_cpl = rx_valid && fc_class(ft) == FC_CPL;
    wire        i_msg = rx_valid && ft[4:3] == 2'b10;
    wire        i_np  = rx_valid && !i_mrd && fc_class(ft) == FC_NP;      // not supported
    wire [61:0] i_dw  = rx.four ? {rx.h[2], rx.h[3][31:2]} : {32'd0, rx.h[2][31:2]};      // DW address
    wire [10:0] i_len = {rx.h[0][9:0] == '0, rx.h[0][9:0]};               // DWs; 0 means 1024
    wire [3:0]  i_fbe = rx.h[1][3:0];
    wire [3:0]  i_lbe = i_len == 11'd1 ? rx.h[1][3:0] : rx.h[1][7:4];
    wire [61:0] i_end = i_dw + 62'(i_len) - 62'd1;                        // last DW
    wire        i_msi = i_mwr && i_dw == MSI_ADDR[63:2];
    wire        in_win = i_dw[61:4] >= dma_base && i_end[61:4] < dma_limit;

    // writes, line by line
    logic [1:0]  w_k;                                          // line of the packet
    wire  [57:0] w_line = i_dw[61:4] + 58'(w_k);
    wire         w_last = w_line == i_end[61:4];
    logic [511:0] w_data;
    logic [63:0]  w_mask;
    always_comb begin
        w_data = '0;
        w_mask = '0;
        for (int i = 0; i < 16; i++) begin                     // DW i of the line is DW j of the payload
            logic [6:0] j;
            j = {1'b0, w_k, 4'(i)} - {3'd0, i_dw[3:0]};
            if (!j[6] && 11'(j) < i_len) begin
                w_data[32 * i +: 32] = rx.d[j[4:0]];
                w_mask[4 * i +: 4]   = j == '0 ? i_fbe : 11'(j) == i_len - 11'd1 ? i_lbe : 4'hF;
            end
        end
    end

    // reads, completion by completion: a ring of NS, each at most two lines
    localparam int unsigned NS = 8, NB = 3;
    typedef struct packed {
        logic        ur;                                       // refused: a completion without data
        logic [23:0] who;                                      // requester and tag, as they go into the header
        logic [12:0] bytes;                                    // still to come, this one included
        logic [6:0]  low;                                      // address of the first byte
        logic [5:0]  len;
    } cpl_t;
    cpl_t [NS-1:0]          cs;
    logic [NS-1:0][1:0]     need, got;                         // lines wanted, lines here
    logic [NS-1:0][1:0][511:0] cl;
    logic [NB-1:0]          c_h, c_t;
    logic [NB:0]            c_n;
    logic [10:0]            r_done;                            // DWs of the request at the head that have a slot
    logic                   f_act;                             // a slot's lines are being asked for
    logic [NB-1:0]          f_s;
    logic [56:0]            f_blk;                             // 128-byte block
    logic [1:0]             f_need;
    wire  [61:0] r_dw    = i_dw + 62'(r_done);
    wire  [10:0] r_left  = i_len - r_done;
    wire  [5:0]  r_room  = 6'd32 - {1'b0, r_dw[4:0]};
    wire  [5:0]  r_n     = r_left > 11'(r_room) ? r_room : r_left[5:0];
    wire         r_refuse = !in_win || !i_mrd;
    function automatic logic [1:0] skip_lo(input logic [3:0] be);          // bytes not wanted at the start
        return be[0] ? 2'd0 : be[1] ? 2'd1 : be[2] ? 2'd2 : be[3] ? 2'd3 : 2'd0;
    endfunction
    function automatic logic [1:0] skip_hi(input logic [3:0] be);          // and at the end
        return be[3] ? 2'd0 : be[2] ? 2'd1 : be[1] ? 2'd2 : be[0] ? 2'd3 : 2'd0;
    endfunction
    wire  [12:0] i_bytes = (i_len == 11'd1 && i_fbe == '0) ? 13'd1
                         : {i_len, 2'b00} - 13'(skip_lo(i_fbe)) - 13'(skip_hi(i_lbe));
    wire         c_free  = !c_n[NB];
    wire         c_put   = (i_mrd || i_np) && c_free && !f_act;
    wire         c_last  = r_refuse || r_left == 11'(r_n);

    // memory port: a read slot's lines, else a write
    wire         w_go = i_mwr && !i_msi && in_win && !f_act;
    assign m_req   = f_act || w_go;
    assign m_we    = !f_act;
    assign m_id    = {2'd0, f_s, !f_need[0]};
    assign m_addr  = f_act ? {f_blk, !f_need[0], 6'd0} : {w_line, 6'd0};
    assign m_wline = w_data;
    assign m_lmask = w_mask;

    // the completion at the head
    tlp_t        c_tlp;
    wire         c_rdy = c_n != '0 && got[c_h] == need[c_h] && !(f_act && f_s == c_h);
    always_comb begin
        c_tlp      = '0;
        c_tlp.data = !cs[c_h].ur;
        c_tlp.len  = cs[c_h].ur ? 6'd0 : cs[c_h].len;
        c_tlp.h[0] = {cs[c_h].ur ? T_CPL : T_CPLD, 14'd0, cs[c_h].ur ? 10'd0 : 10'(cs[c_h].len)};
        c_tlp.h[1] = {16'd0, cs[c_h].ur ? 3'b001 : 3'b000, 1'b0, cs[c_h].bytes[11:0]};    // 4096 bytes are written as 0
        c_tlp.h[2] = {cs[c_h].who, 1'b0, cs[c_h].low};
        for (int i = 0; i < 32; i++) begin
            logic [5:0] j;
            j = 6'(i) + {1'b0, cs[c_h].low[6:2]};
            if (i < 32'(cs[c_h].len) && !j[5]) c_tlp.d[i] = cl[c_h][j[4]][32 * 32'(j[3:0]) +: 32];
        end
    end
    assign tx_valid = c_rdy || hs == H_SEND;
    assign tx       = c_rdy ? c_tlp : h_tlp;
    wire   c_get    = c_rdy && tx_ready;

    // the packet at the head of the receive queue is finished with
    wire   w_drop   = i_mwr && !i_msi && !in_win;
    assign rx_ready = i_msi || i_msg || i_cpl || w_drop || (w_go && m_acc && w_last) || (c_put && c_last);
    assign c_here   = i_cpl && hs == H_WAIT && rx.h[2][15:8] == h_tag;
    assign h_bad    = rx.h[1][15:13] != 3'b000 || rx.data != (!s_we);

    always_ff @(posedge clk) begin
        if (m_rsp_valid) cl[m_rsp_id[NB:1]][m_rsp_id[0]] <= m_rsp_line;
        if (c_put) begin
            cs[c_t].ur    <= r_refuse;
            cs[c_t].who   <= rx.h[1][31:8];
            cs[c_t].bytes <= i_bytes - (r_done == '0 ? 13'd0 : {r_done, 2'b00} - 13'(skip_lo(i_fbe)));
            cs[c_t].low   <= {r_dw[4:0], r_done == '0 ? skip_lo(i_fbe) : 2'd0};
            cs[c_t].len   <= r_n;
        end
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            hs <= H_IDLE; h_tag <= '0; h_time <= '0; h_data <= '0;
            msi_pend <= '0; msi_en <= '0; err <= '0; intx <= '0;
            dma_base <= RAM_BASE[63:6]; dma_limit <= 58'((RAM_BASE + RAM_BYTES) >> 6);
            w_k <= '0; need <= '0; got <= '0; c_h <= '0; c_t <= '0; c_n <= '0; r_done <= '0;
            f_act <= 1'b0; f_s <= '0; f_blk <= '0; f_need <= '0;
        end else begin
            // registers
            if (s_req && s_we && is_reg)
                case (s_off[19:0])
                    20'h08: if (s_wmask[0]) err <= err & ~s_wdata[2:0];
                    20'h10: for (int b = 0; b < 32; b++) if (s_wdata[b] && s_wmask[b / 8]) msi_pend[b] <= 1'b0;
                    20'h18: for (int b = 0; b < 32; b++) if (s_wmask[b / 8]) msi_en[b] <= s_wdata[b];
                    20'h20: if (&s_wmask) dma_base  <= s_wdata[63:6];
                    20'h28: if (&s_wmask) dma_limit <= s_wdata[63:6];
                    default: ;
                endcase

            // accesses to the device
            case (hs)
                H_IDLE: if (to_dev) begin
                    h_data <= '1;
                    h_time <= '0;
                    hs     <= (up && s_wmask != '0) ? H_SEND : H_ACK;
                end
                H_SEND: begin
                    h_time <= h_time + 32'd1;
                    if (tx_ready && !c_rdy) hs <= h_posted ? H_ACK : H_WAIT;
                    else if (!up || h_time >= TIMEOUT) begin hs <= H_ACK; err[0] <= 1'b1; end
                end
                H_WAIT: begin
                    h_time <= h_time + 32'd1;
                    if (c_here && is_cfg && rx.h[1][15:13] == 3'b010) hs <= H_SEND;       // not ready yet: ask again
                    else if (c_here) begin
                        hs <= H_ACK;
                        if (h_bad) err[0] <= 1'b1;
                        else if (!s_we) h_data <= !lo ? {rx.d[0], 32'd0} : is_cfg || !hi ? {32'd0, rx.d[0]} : {rx.d[1], rx.d[0]};
                    end else if (!up || h_time >= TIMEOUT) begin hs <= H_ACK; err[0] <= 1'b1; end
                end
                default: begin hs <= H_IDLE; h_tag <= h_tag + 8'd1; end
            endcase

            // writes and messages
            if (i_msi && rx.data) msi_pend[rx.d[0][4:0]] <= 1'b1;
            if (w_go && m_acc) w_k <= w_last ? '0 : w_k + 2'd1;
            if (i_msg && rx.h[1][7:3] == 5'b00100) intx[rx.h[1][1:0]] <= !rx.h[1][2];     // Assert, Deassert INTx
            if (w_drop || (c_put && i_mrd && r_refuse)) err[1] <= 1'b1;
            if (c_put && i_np) err[2] <= 1'b1;

            // reads
            if (c_put) begin
                r_done   <= c_last ? '0 : r_done + 11'(r_n);
                c_t      <= c_t + NB'(1);
                got[c_t] <= '0;
                need[c_t] <= r_refuse ? 2'b00 : {32'(r_dw[4:0]) + 32'(r_n) > 16, !r_dw[4]};
                f_act    <= !r_refuse;
                f_s      <= c_t;
                f_blk    <= r_dw[61:5];
                f_need   <= {32'(r_dw[4:0]) + 32'(r_n) > 16, !r_dw[4]};
            end
            if (f_act && m_acc) begin
                if (f_need == 2'b11) f_need <= 2'b10;
                else                 f_act  <= 1'b0;
            end
            if (m_rsp_valid) got[m_rsp_id[NB:1]][m_rsp_id[0]] <= 1'b1;
            if (c_get) c_h <= c_h + NB'(1);
            c_n <= c_n + (NB+1)'(c_put) - (NB+1)'(c_get);
            if (!up) intx <= '0;
        end
    end
    wire unused_ok = &{1'b0, m_rsp_id[5:4], rx, i_end[3:0]};
endmodule : pcie_rc
