// BriansChip memory-mapped devices (the fabric's MMIO slave).
//
//   0x0000_1000  boot ROM (4 KB): every hart jumps to RAM_BASE
//   0x0010_0000  test status (simulation and bring-up): write 0x5555 = pass,
//                (code << 16) | 0x3333 = fail
//   0x0200_0000  CLINT: msip (4 bytes per hart), mtimecmp at +0x4000 (8 bytes
//                per hart), mtime at +0xBFF8
//   0x0C00_0000  PLIC (plic.sv): contexts 2h (M) and 2h+1 (S) of every hart;
//                source 1 is the UART, sources 2.. come from ext_irq_i
//   0x1000_0000  UART (16550-style): byte 0 transmit holding / receive buffer
//                (16-byte receive FIFO), byte 1 interrupt enable (bit 0
//                received data, bit 1 transmitter empty), byte 2 interrupt
//                identification / FIFO control (bit 1 empties the receive
//                FIFO), byte 3 line control (with DLAB set, bytes 0 and 1 are
//                the divisor latch), byte 4 modem control, byte 5 line status
//                (bit 0 data ready, transmitter always empty),
//                byte 6 modem status (CTS, DSR and DCD on), byte 7 scratch
//   0x2000_0000  GPU controller registers  } forwarded to gpu_ctrl
//   GPU_WIN      GPU group windows         }
//   On the CPU die GPU_WIN is the PCIe root port: 0x2000_0000 - 0x2FFF_FFFF
//   (pcie_rc.sv).
//   0x3000_0000  package link registers    } forwarded to the die's link
//   0x4000_0000 - 0x7FFF_FFFF  windows onto the other dies } port (die_port.sv)
// Anything else reads 0 and ignores writes.
module chip_periph #(
    parameter int unsigned NUM_HARTS = 4,
    parameter logic [63:0] RAM_BASE  = 64'h8000_0000,
    parameter logic [63:0] GPU_REGS  = 64'h2000_0000,
    parameter logic [63:0] GPU_WIN   = 64'h100_0000_0000,
    parameter logic [63:0] GPU_WIN_BYTES = 64'h100_0000_0000,
    parameter int unsigned NSRC      = 32
)(
    input  logic                 clk,
    input  logic                 rst_n,
    // from the fabric
    input  logic                 io_req,
    input  logic                 io_we,
    input  logic                 io_line,
    input  logic [63:0]          io_addr,
    input  logic [63:0]          io_wdata,
    input  logic [7:0]           io_wmask,
    output logic                 io_busy,
    output logic                 io_ack,
    output logic [63:0]          io_rdata,
    output logic [511:0]         io_rline,
    // to the GPU controller
    output logic                 gm_req,
    output logic                 gm_we,
    output logic [63:0]          gm_addr,
    output logic [63:0]          gm_wdata,
    output logic [7:0]           gm_wmask,
    input  logic                 gm_ack,
    input  logic [63:0]          gm_rdata,
    // to the package link port (die_port)
    output logic                 lk_req,
    input  logic                 lk_ack,
    input  logic [63:0]          lk_rdata,
    // interrupts
    output logic [NUM_HARTS-1:0] irq_msip,
    output logic [NUM_HARTS-1:0] irq_mtip,
    output logic [NUM_HARTS-1:0] irq_meip,      // PLIC, M-mode contexts
    output logic [NUM_HARTS-1:0] irq_seip,      // PLIC, S-mode contexts
    input  logic [NSRC-1:0]      ext_irq_i,     // PLIC sources 2.. (bits 0 and 1 unused)
    output logic [63:0]          mtime_o,
    // devices
    output logic                 uart_tx_valid,
    output logic [7:0]           uart_tx_data,
    input  logic                 uart_rx_valid,
    output logic                 uart_rx_ready,
    input  logic [7:0]           uart_rx_data,
    output logic                 exit_valid,
    output logic [63:0]          exit_code
);
    localparam logic [63:0] BOOT     = 64'h0000_1000;
    localparam logic [63:0] FINISHER = 64'h0010_0000;
    localparam logic [63:0] CLINT    = 64'h0200_0000;
    localparam logic [63:0] UART     = 64'h1000_0000;
    localparam logic [63:0] PLIC     = 64'h0C00_0000;

    // boot ROM, for RAM_BASE = 0x8000_0000: addi t0, x0, 1 ; slli t0, t0, 31 ; jr t0
    localparam logic [31:0] ROM0 = 32'h0010_0293;   // addi t0, zero, 1
    localparam logic [31:0] ROM1 = 32'h01F2_9293;   // slli t0, t0, 31
    localparam logic [31:0] ROM2 = 32'h0002_8067;   // jalr zero, 0(t0)
    localparam logic [31:0] NOP  = 32'h0000_0013;
    wire [511:0] rom_line = {{13{NOP}}, ROM2, ROM1, ROM0};

    logic [63:0] mtime;
    assign mtime_o = mtime;

    // UART: receive FIFO; interrupts for received data and transmitter empty
    logic [7:0] uart_ier, uart_lcr, uart_dll, uart_dlm, uart_mcr, uart_scr;
    logic [15:0][7:0] rxf;
    logic [3:0] rx_h, rx_t;
    logic [4:0] rx_n;
    logic       uart_fe;
    wire        dlab     = uart_lcr[7];
    wire        rx_some  = rx_n != '0;
    wire        rx_irq   = uart_ier[0] && rx_some;
    wire        uart_irq = rx_irq || uart_ier[1];
    wire        is_uart  = io_addr >= UART && io_addr < UART + 64'h100 && io_addr[7:3] == 5'd0;
    wire        rx_pop   = io_req && !io_we && !io_line && is_uart && io_wmask[0] && !dlab && rx_some;
    wire        rx_clr   = io_req && io_we && !io_line && is_uart && io_wmask[2] && io_wdata[17];
    assign      uart_rx_ready = !rx_n[4];
    wire        rx_push  = uart_rx_valid && uart_rx_ready;

    // PLIC
    wire          is_plic = io_addr >= PLIC && io_addr < PLIC + 64'h400_0000;
    logic [63:0]  plic_rdata;
    logic [2*NUM_HARTS-1:0] plic_irq;
    /* verilator lint_off UNUSEDSIGNAL */
    wire  [63:0]  poff = io_addr - PLIC;     // the window is 64 MB
    /* verilator lint_on UNUSEDSIGNAL */
    plic #(.NCTX(2 * NUM_HARTS), .NSRC(NSRC)) u_plic (
        .clk(clk), .rst_n(rst_n),
        .src_i((ext_irq_i & ~NSRC'(3)) | (NSRC'(uart_irq) << 1)),
        .req_i(io_req && is_plic && !io_line), .we_i(io_we), .off_i(poff[25:0]),
        .wdata_i(io_wdata), .wmask_i(io_wmask), .rdata_o(plic_rdata), .irq_o(plic_irq)
    );
    always_comb
        for (int h = 0; h < int'(NUM_HARTS); h++) begin
            irq_meip[h] = plic_irq[2*h];
            irq_seip[h] = plic_irq[2*h + 1];
        end
    logic [NUM_HARTS-1:0][63:0] mtimecmp;
    localparam int unsigned HB = (NUM_HARTS > 1) ? $clog2(NUM_HARTS) : 1;
    // the hart a mtimecmp offset names, and whether it exists
    wire  [63:0]  mtc_off = io_addr - CLINT - 64'h4000;
    wire          mtc_ok  = (mtc_off >> 3) < 64'(NUM_HARTS);
    wire  [HB-1:0] mtc_h  = HB'(mtc_off >> 3);

    // accelerator registers, and (when GPU_WIN_BYTES is not 0) the GPU windows
    wire  in_win = GPU_WIN_BYTES != 0 && io_addr - GPU_WIN < GPU_WIN_BYTES;
    wire  is_gpu = (io_addr >= GPU_REGS && io_addr < GPU_REGS + 64'h1_0000) || in_win;
    wire  [63:0] coff = io_addr - CLINT;

    assign io_busy  = 1'b0;
    assign gm_req   = io_req && is_gpu && !io_line;
    assign gm_we    = io_we;
    assign gm_addr  = io_addr;
    assign gm_wdata = io_wdata;
    assign gm_wmask = io_wmask;
    // a line read is an instruction fetch gone astray: it never reaches the link
    wire  is_link   = io_addr[63:16] == 48'h3000 || io_addr[63:30] == 34'd1;
    assign lk_req   = io_req && is_link && !io_line;
    assign io_ack   = io_req && ((!gm_req || gm_ack) && (!lk_req || lk_ack));

    always_comb begin
        io_rline = '0;
        io_rdata = '0;
        if (io_addr >= BOOT && io_addr < BOOT + 64'h1000) begin
            io_rline = (io_addr[11:6] == 6'd0) ? rom_line : {16{NOP}};
            io_rdata = io_rline[64 * 32'(io_addr[5:3]) +: 64];
        end else if (io_addr >= CLINT && io_addr < CLINT + 64'h1_0000) begin
            if (coff < 64'h4000) begin
                for (int h = 0; h < int'(NUM_HARTS); h++)
                    if (64'(h) / 64'd2 == (coff >> 3)) io_rdata[(h % 2) * 32] = irq_msip[h];
            end else if (coff == 64'hBFF8) io_rdata = mtime;
            else if (coff < 64'hBFF8 && mtc_ok) io_rdata = mtimecmp[mtc_h];
        end else if (is_uart) begin
            io_rdata = (64'(uart_scr) << 56) | (64'hB0 << 48) |          // scratch, modem status
                       ({56'd0, 7'h30, rx_some} << 40) |                 // line status: transmitter empty
                       (64'(uart_mcr) << 32) |
                       (64'(uart_lcr) << 24) |
                       ({56'd0, {2{uart_fe}}, 2'd0, rx_irq ? 4'h4 : uart_ier[1] ? 4'h2 : 4'h1} << 16) |        // interrupt identification
                       ({56'd0, dlab ? uart_dlm : uart_ier} << 8) |
                       {56'd0, dlab ? uart_dll : rx_some ? rxf[rx_h] : 8'h00};
        end else if (is_plic) begin
            io_rdata = plic_rdata;
        end else if (is_gpu) begin
            io_rdata = gm_rdata;
        end else if (lk_req) begin
            io_rdata = lk_rdata;
        end
    end

    always_comb
        for (int h = 0; h < int'(NUM_HARTS); h++) irq_mtip[h] = mtime >= mtimecmp[h];

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            mtime         <= '0;
            irq_msip      <= '0;
            uart_tx_valid <= 1'b0;
            uart_tx_data  <= '0;
            uart_ier      <= '0;
            uart_lcr      <= '0;
            uart_dll      <= '0;
            uart_dlm      <= '0;
            uart_mcr      <= '0;
            uart_scr      <= '0;
            uart_fe       <= 1'b0;
            rx_h          <= '0;
            rx_t          <= '0;
            rx_n          <= '0;
            exit_valid    <= 1'b0;
            exit_code     <= '0;
            /* verilator lint_off WIDTHCONCAT */   // 64 bits per hart
            mtimecmp      <= '1;
            /* verilator lint_on WIDTHCONCAT */
        end else begin
            mtime         <= mtime + 64'd1;
            uart_tx_valid <= 1'b0;
            exit_valid    <= 1'b0;
            if (rx_clr) begin
                rx_h <= '0;
                rx_t <= '0;
                rx_n <= '0;
            end else begin
                if (rx_push) begin rxf[rx_t] <= uart_rx_data; rx_t <= rx_t + 4'd1; end
                if (rx_pop)  rx_h <= rx_h + 4'd1;
                rx_n <= rx_n + 5'(rx_push) - 5'(rx_pop);
            end
            if (io_req && io_we && !is_gpu && !io_line) begin
                if (io_addr >= CLINT && io_addr < CLINT + 64'h1_0000) begin
                    if (coff < 64'h4000) begin
                        for (int h = 0; h < int'(NUM_HARTS); h++)
                            if (64'(h) / 64'd2 == (coff >> 3) && io_wmask[(h % 2) * 4]) irq_msip[h] <= io_wdata[(h % 2) * 32];
                    end else if (coff < 64'hBFF8 && mtc_ok) begin
                        for (int b = 0; b < 8; b++)
                            if (io_wmask[b]) mtimecmp[mtc_h][b*8 +: 8] <= io_wdata[b*8 +: 8];
                    end
                end else if (io_addr == UART && (|io_wmask)) begin
                    if (io_wmask[0]) begin
                        if (dlab) uart_dll <= io_wdata[7:0];
                        else begin
                            uart_tx_valid <= 1'b1;
                            uart_tx_data  <= io_wdata[7:0];
                        end
                    end
                    if (io_wmask[1]) begin
                        if (dlab) uart_dlm <= io_wdata[15:8];
                        else      uart_ier <= io_wdata[15:8] & 8'h0F;
                    end
                    if (io_wmask[2]) uart_fe  <= io_wdata[16];
                    if (io_wmask[3]) uart_lcr <= io_wdata[31:24];
                    if (io_wmask[4]) uart_mcr <= io_wdata[39:32];
                    if (io_wmask[7]) uart_scr <= io_wdata[63:56];
                end else if (io_addr == FINISHER && io_wmask[0]) begin
                    if (io_wdata[15:0] == 16'h5555 || io_wdata[15:0] == 16'h3333) begin
                        exit_valid <= 1'b1;
                        exit_code  <= (io_wdata[15:0] == 16'h5555) ? 64'd0 : {48'd0, io_wdata[31:16]};
                    end
                end
            end
        end
    end

    wire unused_ok = &{1'b0, RAM_BASE[0]};
endmodule : chip_periph
