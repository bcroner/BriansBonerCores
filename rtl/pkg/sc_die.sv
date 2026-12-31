// The Supercompute die: 3SAT acceleration for getfactors.
//
//   Lanes   NL lanes of 16 RV64IMAC workers with a shared 32 KB cache each,
//           from bcroner/BriansSupercompute (rtl/sc): 16 lanes here are 256
//           workers, one partition of the search space each
//   CDCL    the BonerCore block (boner_omnibus_mmio), whose clause streamer can
//           read its beats from the die's memory
//   Memory  die_memory: L3 slices and NCH pseudo-channels, shared by all of
//           them and the link port
//
// The die has no controllers here: the CPU die plays that part over the link,
// through this window (bcroner/BriansSupercompute has the 65,536-worker die,
// where 16 + 1 controllers per unit run their own Linux).
//
//   0x00000 - 0x000FF  BonerCore's AXI4-Lite registers (docs/INTEGRATION.md); an
//                      8-byte access becomes one 32-bit access per word its byte
//                      mask touches. CDCL_CTRL bit 1: clause beats come from
//                      memory at 0x8000_0000 + 64 * CDCL_BASE_ADDR
//   0x00100            INFO: [15:0] lanes, [31:16] workers per lane
//   0x00108            lanes with a doorbell pending
//   0x10000 + 4096 k   lane k's control registers (rtl/sc/lane.sv). To start a lane:
//                      RUN = 0, load the memory, RESET_PC, CMD = 4 (empty its
//                      cache), RUN. In this order: workers held in reset already
//                      ask for their first line, so the cache may hold it
//
// Doorbells to the CPU die: payload [0] clause DMA done, [1] satisfiable,
// [2] unsatisfiable, [16 + k] lane k has a new doorbell.
module sc_die
    import die_link_pkg::*;
#(
    parameter int unsigned NL        = 16,            // 1 to 16
    parameter int unsigned NCH       = 128,
    parameter int unsigned L3_SETS   = 4096,
    parameter int unsigned L3_WAYS   = 16,
    parameter logic [63:0] RAM_BASE  = 64'h8000_0000,
    parameter logic [63:0] RAM_BYTES = 64'h8_0000_0000,
    localparam int unsigned CAW      = $clog2(RAM_BYTES / 64'd64 / 64'(NCH))
)(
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
    input  link_cpl_t [ND-1:0] rcpl,
    output logic [NCH-1:0]          hbm_req_valid,
    input  logic [NCH-1:0]          hbm_req_ready,
    output logic [NCH-1:0]          hbm_req_we,
    output logic [NCH-1:0][CAW-1:0] hbm_req_addr,
    output logic [NCH-1:0][511:0]   hbm_req_wdata,
    output logic [NCH-1:0][63:0]    hbm_req_wmask,
    output logic [NCH-1:0][HTW-1:0] hbm_req_tag,
    input  logic [NCH-1:0]          hbm_rsp_valid,
    input  logic [NCH-1:0][HTW-1:0] hbm_rsp_tag,
    input  logic [NCH-1:0][511:0]   hbm_rsp_rdata
);
    logic rst_sync_n;
    reset_sync u_rst (.clk(clk), .rst_n_in(rst_n), .rst_n_out(rst_sync_n));

    logic         t_req, t_we, t_ack, hdb_valid, hdb_ready;
    logic [63:0]  t_off, t_wdata, t_rdata, hdb_data;
    logic [7:0]   t_wmask;
    logic         s_ack, x_req, x_we, x_acc, x_rsp_valid, irq;
    logic [5:0]   x_id, x_rsp_id;
    logic [63:0]  s_rdata, x_addr, x_lmask;
    logic [511:0] x_wline, x_rsp_line;
    die_port #(.SELF(DIE_SC), .MEM_BASE(RAM_BASE), .MEM_BYTES(RAM_BYTES), .REG_BYTES(64'h2_0000),
               .RESET_PEERS(4'b0001)) u_port (
        .clk(clk), .rst_n(rst_sync_n), .link_up(link_up),
        .treq_valid(treq_valid), .treq_ready(treq_ready), .treq(treq),
        .tcpl_valid(tcpl_valid), .tcpl_ready(tcpl_ready), .tcpl(tcpl),
        .rreq_valid(rreq_valid), .rreq_ready(rreq_ready), .rreq(rreq),
        .rcpl_valid(rcpl_valid), .rcpl_ready(rcpl_ready), .rcpl(rcpl),
        .s_req(1'b0), .s_we(1'b0), .s_addr('0), .s_wdata('0), .s_wmask('0), .s_ack(s_ack), .s_rdata(s_rdata),
        .m_req(x_req), .m_we(x_we), .m_id(x_id), .m_addr(x_addr), .m_wline(x_wline), .m_lmask(x_lmask),
        .m_acc(x_acc), .m_rsp_valid(x_rsp_valid), .m_rsp_id(x_rsp_id), .m_rsp_line(x_rsp_line),
        .t_req(t_req), .t_we(t_we), .t_off(t_off), .t_wdata(t_wdata), .t_wmask(t_wmask),
        .t_ack(t_ack), .t_rdata(t_rdata),
        .hdb_valid(hdb_valid), .hdb_ready(hdb_ready), .hdb_data(hdb_data), .irq(irq)
    );

    // ---------------- memory: master k is lane k, master NL the clause streamer ----------------
    logic [NL:0]         m_req, m_we, m_gnt;
    logic [NL:0][63:0]   m_addr, m_lmask;
    logic [NL:0][511:0]  m_wline, m_rline;
    die_memory #(.NM(NL + 1), .NCH(NCH), .L3_SETS(L3_SETS), .L3_WAYS(L3_WAYS), .RAM_BASE(RAM_BASE),
                 .RAM_BYTES(RAM_BYTES)) u_mem (
        .clk(clk), .rst_n(rst_sync_n),
        .m_req(m_req), .m_we(m_we), .m_addr(m_addr), .m_wline(m_wline), .m_lmask(m_lmask), .m_gnt(m_gnt),
        .m_rline(m_rline),
        .x_req(x_req), .x_we(x_we), .x_id(x_id), .x_addr(x_addr), .x_wline(x_wline), .x_lmask(x_lmask),
        .x_acc(x_acc), .x_rsp_valid(x_rsp_valid), .x_rsp_id(x_rsp_id), .x_rsp_line(x_rsp_line),
        .hbm_req_valid(hbm_req_valid), .hbm_req_ready(hbm_req_ready), .hbm_req_we(hbm_req_we),
        .hbm_req_addr(hbm_req_addr), .hbm_req_wdata(hbm_req_wdata), .hbm_req_wmask(hbm_req_wmask), .hbm_req_tag(hbm_req_tag),
        .hbm_rsp_valid(hbm_rsp_valid), .hbm_rsp_tag(hbm_rsp_tag), .hbm_rsp_rdata(hbm_rsp_rdata)
    );

    // ---------------- lanes ----------------
    logic [63:0]         mtime;
    logic [NL-1:0]       lane_irq;
    logic [NL-1:0][63:0] lane_rdata;
    wire  is_lane = t_off[63:16] == 48'd1;
    wire  [3:0] ln = t_off[15:12];
    /* verilator lint_off PINCONNECTEMPTY */            // retire traces are for the lane's own testbench
    for (genvar k = 0; k < int'(NL); k++) begin : gen_lane
        logic          q_req, q_we, q_ready, q_err;
        logic [63:0]   q_addr;
        logic [1023:0] q_wdata, q_rdata;
        logic [127:0]  q_wmask;
        lane #(.HART_BASE(64'(16 * k)), .RAM_BASE(RAM_BASE), .RAM_BYTES(RAM_BYTES), .HBM_BYTES(64'h0)) u_lane (
            .clk(clk), .rst_n(rst_sync_n), .mtime_i(mtime),
            .mem_req_o(q_req), .mem_we_o(q_we), .mem_addr_o(q_addr), .mem_wdata_o(q_wdata), .mem_wmask_o(q_wmask),
            .mem_ready_i(q_ready), .mem_rdata_i(q_rdata), .mem_err_i(q_err),
            .ctl_req_i(t_req && is_lane && 32'(ln) == k), .ctl_we_i(t_we), .ctl_addr_i(t_off[11:0]),
            .ctl_wdata_i(t_wdata), .ctl_rdata_o(lane_rdata[k]), .ctl_irq_o(lane_irq[k]),
            .rvfi_valid_o(), .rvfi_pc_o(), .rvfi_insn_o(), .rvfi_trap_o(), .rvfi_irq_o(), .rvfi_cause_o(),
            .rvfi_tval_o(), .rvfi_rd_o(), .rvfi_rd_wdata_o(), .rvfi_mem_addr_o(), .rvfi_mem_wmask_o(),
            .rvfi_mem_wdata_o(), .rvfi_mem_amo_o(), .sleep_o()
        );
        lane_mem #(.RAM_BASE(RAM_BASE), .RAM_BYTES(RAM_BYTES)) u_lmem (
            .clk(clk), .rst_n(rst_sync_n),
            .l_req(q_req), .l_we(q_we), .l_addr(q_addr), .l_wdata(q_wdata), .l_wmask(q_wmask),
            .l_ready(q_ready), .l_rdata(q_rdata), .l_err(q_err),
            .m_req(m_req[k]), .m_we(m_we[k]), .m_addr(m_addr[k]), .m_wline(m_wline[k]), .m_lmask(m_lmask[k]),
            .m_gnt(m_gnt[k]), .m_rline(m_rline[k])
        );
    end
    /* verilator lint_on PINCONNECTEMPTY */

    // ---------------- BonerCore: 8-byte register access -> AXI4-Lite ----------------
    typedef enum logic [1:0] { A_IDLE, A_ADDR, A_RESP, A_DONE } ast_e;
    ast_e        as;
    logic        hi;                      // the upper word
    logic [63:0] rd;
    wire         is_bbc  = t_off[63:8] == '0;
    wire         need_hi = |t_wmask[7:4];
    wire  [7:0]  addr    = {t_off[7:3], hi, 2'b00};
    logic        awready, wready, arready, bvalid, rvalid;
    logic [1:0]  bresp, rresp;
    logic [31:0] rdata;
    wire         accept  = t_we ? (awready && wready) : arready;
    wire         resp    = t_we ? bvalid : rvalid;
    logic        ev_dma, ev_sat, ev_unsat, c_valid, c_rsp;
    logic [27:0] c_addr;
    boner_omnibus_mmio u_bbc (
        .aclk(clk), .aresetn(rst_sync_n),
        .s_axi_awaddr(addr), .s_axi_awvalid(as == A_ADDR && t_we), .s_axi_awready(awready),
        .s_axi_wdata(hi ? t_wdata[63:32] : t_wdata[31:0]), .s_axi_wstrb(hi ? t_wmask[7:4] : t_wmask[3:0]),
        .s_axi_wvalid(as == A_ADDR && t_we), .s_axi_wready(wready),
        .s_axi_bresp(bresp), .s_axi_bvalid(bvalid), .s_axi_bready(1'b1),
        .s_axi_araddr(addr), .s_axi_arvalid(as == A_ADDR && !t_we), .s_axi_arready(arready),
        .s_axi_rdata(rdata), .s_axi_rresp(rresp), .s_axi_rvalid(rvalid), .s_axi_rready(1'b1),
        .ev_dma_done(ev_dma), .ev_sat(ev_sat), .ev_unsat(ev_unsat),
        .ext_req_valid(c_valid), .ext_req_ready(c_rsp), .ext_req_addr(c_addr), .ext_rsp_valid(c_rsp),
        .ext_rsp_rdata(m_rline[NL])
    );
    // a beat that was asked for is waited for even if the block is reset meanwhile
    logic        c_busy;
    logic [27:0] c_line;
    assign m_req[NL]   = c_busy;
    assign m_we[NL]    = 1'b0;
    assign m_addr[NL]  = RAM_BASE + {30'd0, c_line, 6'd0};
    assign m_wline[NL] = '0;
    assign m_lmask[NL] = '0;
    assign c_rsp       = c_busy && m_gnt[NL] && c_valid && c_addr == c_line;
    always_ff @(posedge clk or negedge rst_sync_n)
        if (!rst_sync_n)     begin c_busy <= 1'b0; c_line <= '0; end
        else if (!c_busy)    begin c_busy <= c_valid; c_line <= c_addr; end
        else if (m_gnt[NL])  c_busy <= 1'b0;

    // ---------------- register window ----------------
    always_comb begin
        t_ack   = 1'b0;
        t_rdata = '0;
        if (is_bbc) begin
            t_ack   = as == A_DONE;
            t_rdata = rd;
        end else begin
            t_ack = t_req;
            if (t_off == 64'h100) t_rdata = {32'd0, 16'd16, 16'(NL)};
            if (t_off == 64'h108) t_rdata = 64'(lane_irq);
            for (int k = 0; k < int'(NL); k++)
                if (is_lane && 32'(ln) == 32'(k)) t_rdata = lane_rdata[k];
        end
    end
    always_ff @(posedge clk or negedge rst_sync_n) begin
        if (!rst_sync_n) begin
            as    <= A_IDLE;
            hi    <= 1'b0;
            rd    <= '0;
            mtime <= '0;
        end else begin
            mtime <= mtime + 64'd1;
            case (as)
                A_IDLE: if (t_req && is_bbc) begin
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
    end

    // ---------------- events -> doorbell ----------------
    logic [31:0] ev, ev_q, owed;
    assign ev        = {16'(lane_irq), 13'd0, ev_unsat, ev_sat, ev_dma};
    assign hdb_valid = owed != '0;
    assign hdb_data  = 64'(owed);
    always_ff @(posedge clk or negedge rst_sync_n) begin
        if (!rst_sync_n) begin
            ev_q <= '0;
            owed <= '0;
        end else begin
            ev_q <= ev;
            owed <= (hdb_ready ? 32'd0 : owed) | (ev & ~ev_q);
        end
    end

    wire unused_ok = &{1'b0, s_ack, s_rdata, irq, t_off[2:0], bresp, rresp};
endmodule : sc_die
