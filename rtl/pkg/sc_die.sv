// The Supercompute die as this repository builds it: the BonerCore 3SAT
// accelerator (boner_omnibus_mmio) behind the package links. The 65,536-worker
// die is bcroner/BriansSupercompute.
//
// The other dies see its AXI4-Lite registers (docs/INTEGRATION.md) at offset 0 of
// this die's window; an 8-byte access becomes one 32-bit access per word its
// byte mask touches. The die has no CPU here, so hardware rings the CPU die's
// doorbell when a CDCL solve or a clause DMA ends: payload [0] DMA done,
// [1] satisfiable, [2] unsatisfiable.
module sc_die
    import die_link_pkg::*;
(
    input  logic               clk,
    input  logic               rst_n,
    input  logic [ND-1:0]      link_up,
    output logic [ND-1:0]      treq_valid,
    input  logic [ND-1:0]      treq_ready,
    output link_req_t          treq,
    output logic [ND-1:0]      tcpl_valid,
    input  logic [ND-1:0]      tcpl_ready,
    output link_cpl_t          tcpl,
    input  logic [ND-1:0]      rreq_valid,
    output logic [ND-1:0]      rreq_ready,
    input  link_req_t [ND-1:0] rreq,
    input  logic [ND-1:0]      rcpl_valid,
    output logic [ND-1:0]      rcpl_ready,
    input  link_cpl_t [ND-1:0] rcpl
);
    logic rst_sync_n;
    reset_sync u_rst (.clk(clk), .rst_n_in(rst_n), .rst_n_out(rst_sync_n));

    logic         t_req, t_we, t_ack, hdb_valid, hdb_ready;
    logic [63:0]  t_off, t_wdata, t_rdata, hdb_data;
    logic [7:0]   t_wmask;
    logic         s_ack, m_req, m_we, irq;
    logic [63:0]  s_rdata, m_addr, m_lmask;
    logic [511:0] m_wline;
    die_port #(.SELF(DIE_SC), .MEM_BYTES(64'h0), .REG_BYTES(64'h100)) u_port (
        .clk(clk), .rst_n(rst_sync_n), .link_up(link_up),
        .treq_valid(treq_valid), .treq_ready(treq_ready), .treq(treq),
        .tcpl_valid(tcpl_valid), .tcpl_ready(tcpl_ready), .tcpl(tcpl),
        .rreq_valid(rreq_valid), .rreq_ready(rreq_ready), .rreq(rreq),
        .rcpl_valid(rcpl_valid), .rcpl_ready(rcpl_ready), .rcpl(rcpl),
        .s_req(1'b0), .s_we(1'b0), .s_addr('0), .s_wdata('0), .s_wmask('0), .s_ack(s_ack), .s_rdata(s_rdata),
        .m_req(m_req), .m_we(m_we), .m_addr(m_addr), .m_wline(m_wline), .m_lmask(m_lmask),
        .m_gnt(1'b0), .m_rline('0),
        .t_req(t_req), .t_we(t_we), .t_off(t_off), .t_wdata(t_wdata), .t_wmask(t_wmask),
        .t_ack(t_ack), .t_rdata(t_rdata),
        .hdb_valid(hdb_valid), .hdb_ready(hdb_ready), .hdb_data(hdb_data), .irq(irq)
    );

    // ---------------- 8-byte register access -> AXI4-Lite ----------------
    typedef enum logic [1:0] { A_IDLE, A_ADDR, A_RESP, A_DONE } ast_e;
    ast_e        as;
    logic        hi;                      // the upper word
    logic [63:0] rd;
    wire         need_hi = |t_wmask[7:4];
    wire  [7:0]  addr    = {t_off[7:3], hi, 2'b00};
    logic        awready, wready, arready, bvalid, rvalid;
    logic [1:0]  bresp, rresp;
    logic [31:0] rdata;
    wire         accept  = t_we ? (awready && wready) : arready;
    wire         resp    = t_we ? bvalid : rvalid;
    logic        ev_dma, ev_sat, ev_unsat;
    boner_omnibus_mmio u_bbc (
        .aclk(clk), .aresetn(rst_sync_n),
        .s_axi_awaddr(addr), .s_axi_awvalid(as == A_ADDR && t_we), .s_axi_awready(awready),
        .s_axi_wdata(hi ? t_wdata[63:32] : t_wdata[31:0]), .s_axi_wstrb(hi ? t_wmask[7:4] : t_wmask[3:0]),
        .s_axi_wvalid(as == A_ADDR && t_we), .s_axi_wready(wready),
        .s_axi_bresp(bresp), .s_axi_bvalid(bvalid), .s_axi_bready(1'b1),
        .s_axi_araddr(addr), .s_axi_arvalid(as == A_ADDR && !t_we), .s_axi_arready(arready),
        .s_axi_rdata(rdata), .s_axi_rresp(rresp), .s_axi_rvalid(rvalid), .s_axi_rready(1'b1),
        .ev_dma_done(ev_dma), .ev_sat(ev_sat), .ev_unsat(ev_unsat)
    );
    assign t_ack   = as == A_DONE;
    assign t_rdata = rd;
    always_ff @(posedge clk or negedge rst_sync_n) begin
        if (!rst_sync_n) begin
            as <= A_IDLE;
            hi <= 1'b0;
            rd <= '0;
        end else
            case (as)
                A_IDLE: if (t_req) begin
                    rd <= '0;
                    hi <= t_wmask[3:0] == '0;
                    as <= (t_wmask == '0) ? A_DONE : A_ADDR;
                end
                A_ADDR: if (accept) as <= A_RESP;
                A_RESP: if (resp) begin
                    if (hi) rd[63:32] <= rdata; else rd[31:0] <= rdata;
                    if (!hi && need_hi) begin hi <= 1'b1; as <= A_ADDR; end
                    else as <= A_DONE;
                end
                default: as <= A_IDLE;
            endcase
    end

    // ---------------- events -> doorbell ----------------
    logic [2:0] ev, ev_q, owed;
    assign ev        = {ev_unsat, ev_sat, ev_dma};
    assign hdb_valid = owed != '0;
    assign hdb_data  = 64'(owed);
    always_ff @(posedge clk or negedge rst_sync_n) begin
        if (!rst_sync_n) begin
            ev_q <= '0;
            owed <= '0;
        end else begin
            ev_q <= ev;
            owed <= (hdb_ready ? 3'd0 : owed) | (ev & ~ev_q);
        end
    end

    wire unused_ok = &{1'b0, s_ack, s_rdata, m_req, m_we, m_addr, m_wline, m_lmask, irq, t_off[63:8], t_off[2:0],
                       bresp, rresp};
endmodule : sc_die
