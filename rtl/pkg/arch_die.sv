// The BriansArch die as this repository builds it: one NAND compute tile and
// its PCIe bridge (rtl/arch, from bcroner/BriansArch) behind the package links.
//
// Memory writes load programs. A unit takes 16 KB (512 beats of 32 bytes:
// 256 instructions, then 256 cache blocks), in order, at
//     unit * 0x4000,      unit = row * 16 + column
// so one 16 KB DMA push loads and starts a unit. Whole lines only. A push to a
// unit that is still running waits until its result has been taken.
//
// When a unit finishes, its 256-bit result is kept here and the CPU die's
// doorbell is rung. Memory reads return it:
//     0x0100_0000 + unit * 64: [255:0] result, [256] valid
// Registers (through this die's window):
//     0x00         INFO: [7:0] rows, [15:8] columns
//     0x08 .. 0x20 valid bits of units 0..255, write 1 to clear
module arch_die
    import die_link_pkg::*;
    import brians_arch_pkg::*;
#(
    parameter int unsigned ROWS = TILE_ROWS,
    parameter int unsigned COLS = TILE_COLS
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
    input  link_cpl_t [ND-1:0] rcpl
);
    logic rst_sync_n;
    reset_sync u_rst (.clk(clk), .rst_n_in(rst_n), .rst_n_out(rst_sync_n));

    logic         t_req, t_we, hdb_ready;
    logic [63:0]  t_off, t_wdata, t_rdata;
    logic [7:0]   t_wmask;
    logic         s_ack, m_req, m_we, m_gnt, irq;
    logic [63:0]  s_rdata, m_addr, m_lmask;
    logic [511:0] m_wline, m_rline;
    logic [255:0] valid, tell;                    // results held; results not yet announced
    logic [7:0]   first;
    die_port #(.SELF(DIE_ARCH), .MEM_BASE(64'h0), .MEM_BYTES(64'h200_0000), .REG_BYTES(64'h100)) u_port (
        .clk(clk), .rst_n(rst_sync_n), .link_up(link_up),
        .treq_valid(treq_valid), .treq_ready(treq_ready), .treq(treq),
        .tcpl_valid(tcpl_valid), .tcpl_ready(tcpl_ready), .tcpl(tcpl),
        .rreq_valid(rreq_valid), .rreq_ready(rreq_ready), .rreq(rreq),
        .rcpl_valid(rcpl_valid), .rcpl_ready(rcpl_ready), .rcpl(rcpl),
        .s_req(1'b0), .s_we(1'b0), .s_addr('0), .s_wdata('0), .s_wmask('0), .s_ack(s_ack), .s_rdata(s_rdata),
        .m_req(m_req), .m_we(m_we), .m_addr(m_addr), .m_wline(m_wline), .m_lmask(m_lmask),
        .m_gnt(m_gnt), .m_rline(m_rline),
        .t_req(t_req), .t_we(t_we), .t_off(t_off), .t_wdata(t_wdata), .t_wmask(t_wmask),
        .t_ack(t_req), .t_rdata(t_rdata),
        .hdb_valid(tell != '0), .hdb_ready(hdb_ready), .hdb_data(64'(first)), .irq(irq)
    );

    // ---------------- the tile and its bridge ----------------
    localparam logic [31:0] TILE_ID = 32'd1;
    logic         s_valid, s_ready, half, r_valid, r_last;
    logic [319:0] r_data;
    logic [ROWS-1:0]          row_lane_sel, lane_single_line, lane_io_write_en;
    logic [3:0]               col_unit_sel     [ROWS];
    logic [UNIT_IO_WIDTH-1:0] lane_io_data_in  [ROWS];
    logic [UNIT_IO_WIDTH-1:0] lane_io_data_out [ROWS];
    logic [ROWS-1:0]          lane_unit_busy, lane_unit_accept, lane_unit_done;
    logic [3:0]               lane_done_col    [ROWS];
    wire          is_res = m_addr[24];
    wire  [7:0]   lu     = m_addr[21:14];         // unit being loaded
    wire          lu_ok  = 32'(lu[7:4]) < ROWS && 32'(lu[3:0]) < COLS && m_addr[23:22] == 2'd0;
    assign s_valid = m_req && m_we && !is_res && lu_ok;
    pcie_tile_bridge #(.TILE_ID(TILE_ID), .ROWS(ROWS)) u_bridge (
        .clk(clk), .rst_n(rst_sync_n),
        .s_axis_tdata({TILE_ID, lu, 88'd0, half ? m_wline[511:256] : m_wline[255:0]}),
        .s_axis_tvalid(s_valid), .s_axis_tlast(1'b0), .s_axis_tready(s_ready),
        .m_axis_tdata(r_data), .m_axis_tvalid(r_valid), .m_axis_tlast(r_last), .m_axis_tready(1'b1),
        .row_lane_sel(row_lane_sel), .col_unit_sel(col_unit_sel), .lane_single_line(lane_single_line),
        .lane_io_write_en(lane_io_write_en), .lane_io_data_in(lane_io_data_in),
        .lane_io_data_out(lane_io_data_out), .lane_unit_busy(lane_unit_busy),
        .lane_unit_accept(lane_unit_accept), .lane_unit_done(lane_unit_done), .lane_done_col(lane_done_col)
    );
    compute_tile_16x16 #(.ROWS(ROWS), .COLS(COLS)) u_tile (
        .clk(clk), .rst_n(rst_sync_n),
        .row_lane_sel(row_lane_sel), .col_unit_sel(col_unit_sel), .lane_single_line(lane_single_line),
        .lane_io_write_en(lane_io_write_en), .lane_io_data_in(lane_io_data_in),
        .lane_io_data_out(lane_io_data_out), .lane_unit_busy(lane_unit_busy),
        .lane_unit_accept(lane_unit_accept), .lane_unit_done(lane_unit_done), .lane_done_col(lane_done_col)
    );

    // ---------------- results ----------------
    logic [255:0] res [256];
    wire  [7:0]   ru = r_data[287:280];
    wire  [7:0]   mu = m_addr[13:6];
    wire          loading = s_valid && s_ready;
    assign m_gnt   = m_req && (!s_valid || (s_ready && half));
    assign m_rline = is_res ? {255'd0, valid[mu], res[mu]} : '1;
    always_comb begin
        first = '0;
        for (int k = 255; k >= 0; k--) if (tell[k]) first = 8'(k);
        t_rdata = '0;
        if (t_off == 64'h0) t_rdata = {48'd0, 8'(COLS), 8'(ROWS)};
        for (int k = 0; k < 4; k++) if (t_off == 64'(8 + 8*k)) t_rdata = valid[64*k +: 64];
    end
    always_ff @(posedge clk)
        if (r_valid) res[ru] <= r_data[255:0];
    always_ff @(posedge clk or negedge rst_sync_n) begin
        if (!rst_sync_n) begin
            half  <= 1'b0;
            valid <= '0;
            tell  <= '0;
        end else begin
            if (loading) half <= !half;
            for (int k = 0; k < 4; k++)
                if (t_req && t_we && t_off == 64'(8 + 8*k))
                    for (int b = 0; b < 64; b++)
                        if (t_wdata[b] && t_wmask[b / 8]) valid[64*k + b] <= 1'b0;
            if (hdb_ready) tell[first] <= 1'b0;
            if (r_valid) begin
                valid[ru] <= 1'b1;
                tell[ru]  <= 1'b1;
            end
        end
    end

    wire unused_ok = &{1'b0, s_ack, s_rdata, m_addr[63:25], m_addr[5:0], m_lmask, irq, r_last, r_data[319:288],
                       r_data[279:256]};
endmodule : arch_die
