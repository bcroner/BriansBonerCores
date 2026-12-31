// The BriansArch die: NAND programs, from bcroner/BriansArch (rtl/arch).
//
//   Tile    ROWS x COLS tree units of 256 NAND gates (16 x 16)
//   Group   GROUP_UNITS crossbar units of 256 NAND gates behind a Benes network
//           (256 units: 65,536 gates that can all work on one program)
//   Memory  die_memory: L3 slices and NCH pseudo-channels
//   Loader  runs programs that lie in the die's memory, and leaves their
//           results there
//
// Tile programs are 16 KB (512 beats of 32 bytes: 256 instructions, then 256
// cache blocks) and produce 256 bits. Two ways to run one on unit row * 16 +
// column:
//   * from memory: write JOB_SRC, JOB_DST, then the unit to JOB_GO (up to 8 jobs
//     wait in a queue). The result line is written to JOB_DST
//   * straight from a peer: push the 16 KB to unit * 0x4000 on the link
// Either way the result is also kept here, readable over the link at
// 0x0100_0000 + unit * 64 ([255:0] result, [256] valid), and the CPU die's
// doorbell is rung with the unit number.
//
// Group programs are a list of {address, data} pairs of 32-bit words, the
// output of the group compiler (tools/gen_group.cpp). GRP_CTRL loads them
// (after a reset of the group), runs them and stores every gate's output:
// 32 bytes per unit. Doorbell 0x100.
//
// Registers (through this die's window):
//     0x00         INFO: [7:0] rows, [15:8] columns, [31:16] group units
//     0x08 .. 0x20 valid bits of units 0..255, write 1 to clear
//     0x40 JOB_SRC  0x48 JOB_DST (64-byte aligned, in this die's memory)
//     0x50 JOB_GO: write the unit; read [3:0] jobs waiting, [8] loader busy
//     0x80 GRP_SRC  0x88 GRP_COUNT (pairs)  0x90 GRP_PID  0x98 GRP_DST
//     0xA0 GRP_CTRL: write [0] load, [1] run, [2] store (in that order), [3] load
//          on top of what is there (new inputs for the same program);
//          read [0] busy, [63:32] cycles of the last run
module arch_die
    import die_link_pkg::*;
    import brians_arch_pkg::*;
#(
    parameter int unsigned ROWS        = TILE_ROWS,
    parameter int unsigned COLS        = TILE_COLS,
    parameter int unsigned GROUP_UNITS = 256,
    parameter int unsigned NCH         = 128,
    parameter int unsigned L3_SETS     = 4096,
    parameter int unsigned L3_WAYS     = 16,
    parameter logic [63:0] RAM_BASE    = 64'h8000_0000,
    parameter logic [63:0] RAM_BYTES   = 64'h8_0000_0000,
    localparam int unsigned CAW        = $clog2(RAM_BYTES / 64'd64 / 64'(NCH))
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

    logic         t_req, t_we, hdb_ready;
    logic [63:0]  t_off, t_wdata, t_rdata;
    logic [7:0]   t_wmask;
    logic         s_ack, p_req, p_we, p_acc, p_rsp_valid, irq;
    logic [5:0]   p_id, p_rsp_id;
    logic [63:0]  s_rdata, p_addr, p_lmask;
    logic [511:0] p_wline, p_rsp_line;
    logic [255:0] valid, tell;                    // results held; results not yet announced
    logic         g_tell;                         // the group's
    logic [7:0]   first;
    // one region covers the tile's window (from 0) and the memory
    die_port #(.SELF(DIE_ARCH), .MEM_BASE(64'h0), .MEM_BYTES(RAM_BASE + RAM_BYTES), .REG_BYTES(64'h100),
               .RESET_PEERS(4'b0001)) u_port (
        .clk(clk), .rst_n(rst_sync_n), .link_up(link_up),
        .treq_valid(treq_valid), .treq_ready(treq_ready), .treq(treq),
        .tcpl_valid(tcpl_valid), .tcpl_ready(tcpl_ready), .tcpl(tcpl),
        .rreq_valid(rreq_valid), .rreq_ready(rreq_ready), .rreq(rreq),
        .rcpl_valid(rcpl_valid), .rcpl_ready(rcpl_ready), .rcpl(rcpl),
        .s_req(1'b0), .s_we(1'b0), .s_addr('0), .s_wdata('0), .s_wmask('0), .s_ack(s_ack), .s_rdata(s_rdata),
        .m_req(p_req), .m_we(p_we), .m_id(p_id), .m_addr(p_addr), .m_wline(p_wline), .m_lmask(p_lmask),
        .m_acc(p_acc), .m_rsp_valid(p_rsp_valid), .m_rsp_id(p_rsp_id), .m_rsp_line(p_rsp_line),
        .t_req(t_req), .t_we(t_we), .t_off(t_off), .t_wdata(t_wdata), .t_wmask(t_wmask),
        .t_ack(t_req), .t_rdata(t_rdata),
        .hdb_valid(tell != '0 || g_tell), .hdb_ready(hdb_ready),
        .hdb_data(tell != '0 ? 64'(first) : 64'h100), .irq(irq)
    );
    wire wr = t_req && t_we;

    // ---------------- memory: master 0 the loader, 1 results, 2 the group ----------------
    logic [2:0]        m_req, m_we, m_gnt;
    logic [2:0][63:0]  m_addr, m_lmask;
    logic [2:0][511:0] m_wline, m_rline;
    logic              x_acc, x_rsp_valid;
    logic [5:0]        x_rsp_id;
    logic [511:0]      x_rsp_line;
    wire               p_mem = p_addr >= RAM_BASE;
    die_memory #(.NM(3), .NCH(NCH), .L3_SETS(L3_SETS), .L3_WAYS(L3_WAYS), .RAM_BASE(RAM_BASE), .RAM_BYTES(RAM_BYTES)) u_mem (
        .clk(clk), .rst_n(rst_sync_n),
        .m_req(m_req), .m_we(m_we), .m_addr(m_addr), .m_wline(m_wline), .m_lmask(m_lmask), .m_gnt(m_gnt),
        .m_rline(m_rline),
        .x_req(p_req && p_mem), .x_we(p_we), .x_id(p_id), .x_addr(p_addr), .x_wline(p_wline), .x_lmask(p_lmask),
        .x_acc(x_acc), .x_rsp_valid(x_rsp_valid), .x_rsp_id(x_rsp_id), .x_rsp_line(x_rsp_line),
        .hbm_req_valid(hbm_req_valid), .hbm_req_ready(hbm_req_ready), .hbm_req_we(hbm_req_we),
        .hbm_req_addr(hbm_req_addr), .hbm_req_wdata(hbm_req_wdata), .hbm_req_wmask(hbm_req_wmask), .hbm_req_tag(hbm_req_tag),
        .hbm_rsp_valid(hbm_rsp_valid), .hbm_rsp_tag(hbm_rsp_tag), .hbm_rsp_rdata(hbm_rsp_rdata)
    );
    function automatic logic in_mem(input logic [63:0] a);
        return a >= RAM_BASE && a - RAM_BASE < RAM_BYTES;
    endfunction

    // ---------------- the tile and its bridge; beats from a peer's push and from the loader ----------------
    localparam logic [31:0] TILE_ID = 32'd1;
    logic         s_ready, half, r_valid, r_last, turn;
    logic         j_valid, j_half;                 // the loader's beat
    logic [7:0]   j_unit;
    logic [511:0] j_line;
    logic [319:0] r_data;
    logic [ROWS-1:0]          row_lane_sel, lane_single_line, lane_io_write_en;
    logic [3:0]               col_unit_sel     [ROWS];
    logic [UNIT_IO_WIDTH-1:0] lane_io_data_in  [ROWS];
    logic [UNIT_IO_WIDTH-1:0] lane_io_data_out [ROWS];
    logic [ROWS-1:0]          lane_unit_busy, lane_unit_accept, lane_unit_done;
    logic [3:0]               lane_done_col    [ROWS];
    function automatic logic unit_ok(input logic [7:0] u);
        return 32'(u[7:4]) < ROWS && 32'(u[3:0]) < COLS;
    endfunction
    wire          is_res = p_addr[24];
    wire  [7:0]   lu     = p_addr[21:14];         // unit being pushed to
    wire          w_valid = p_req && !p_mem && p_we && !is_res && p_addr[23:22] == 2'd0 && unit_ok(lu);
    wire          pick_j  = j_valid && (!w_valid || turn);
    wire  [255:0] beat    = pick_j ? (j_half ? j_line[511:256] : j_line[255:0]) : (half ? p_wline[511:256] : p_wline[255:0]);
    pcie_tile_bridge #(.TILE_ID(TILE_ID), .ROWS(ROWS)) u_bridge (
        .clk(clk), .rst_n(rst_sync_n),
        .s_axis_tdata({TILE_ID, pick_j ? j_unit : lu, 88'd0, beat}),
        .s_axis_tvalid(w_valid || j_valid), .s_axis_tlast(1'b0), .s_axis_tready(s_ready),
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

    // ---------------- results; the link port's window onto them ----------------
    logic [255:0] res [256];
    logic [57:0]  dst [256];                       // where a job's result goes
    logic [255:0] store;                           // the unit runs a job
    logic [255:0] owe;                             // its result is still to be written
    wire  [7:0]   ru = r_data[287:280];
    wire  [7:0]   mu = p_addr[13:6];
    logic         q_valid;                         // a window read's answer waits for a free cycle
    logic [5:0]   q_id;
    logic [511:0] q_line;
    wire          win_rd = p_req && !p_mem && !p_we && !q_valid;
    assign p_acc = p_mem ? x_acc : p_we ? (!w_valid || (!pick_j && s_ready && half)) : win_rd;
    assign p_rsp_valid = x_rsp_valid || q_valid;
    assign p_rsp_id    = x_rsp_valid ? x_rsp_id : q_id;
    assign p_rsp_line  = x_rsp_valid ? x_rsp_line : q_line;
    logic [7:0]   ow;                              // the next result to write
    always_comb begin
        first = '0;
        ow    = '0;
        for (int k = 255; k >= 0; k--) begin
            if (tell[k]) first = 8'(k);
            if (owe[k])  ow    = 8'(k);
        end
    end
    assign m_req[1]   = owe != '0;
    assign m_we[1]    = 1'b1;
    assign m_addr[1]  = {dst[ow], 6'd0};
    assign m_wline[1] = {256'd1, res[ow]};
    assign m_lmask[1] = '1;

    // ---------------- tile jobs from memory ----------------
    logic [57:0]     job_src, job_dst;
    logic [7:0][57:0] jq_src, jq_dst;
    logic [7:0][7:0] jq_unit;
    logic [2:0]      jq_h, jq_t;
    logic [3:0]      jq_n;
    typedef enum logic [1:0] { J_IDLE, J_READ, J_BEATS } jst_e;
    jst_e            js;
    logic [57:0]     j_src;
    logic [7:0]      j_idx;
    wire             jq_put = wr && t_off == 64'h50 && !jq_n[3] && unit_ok(t_wdata[7:0]) &&
                              in_mem({job_src, 6'd0}) && in_mem({job_src + 58'd255, 6'd0}) && in_mem({job_dst, 6'd0});
    // a unit takes one job at a time: its last result must be on its way out
    wire             j_go   = js == J_IDLE && jq_n != '0 && !store[jq_unit[jq_h]] && !owe[jq_unit[jq_h]];
    assign m_req[0]   = js == J_READ;
    assign m_we[0]    = 1'b0;
    assign m_addr[0]  = {j_src + 58'(j_idx), 6'd0};
    assign m_wline[0] = '0;
    assign m_lmask[0] = '0;
    assign j_valid    = js == J_BEATS;

    always_ff @(posedge clk) begin
        if (r_valid) res[ru] <= r_data[255:0];
        if (j_go)    dst[jq_unit[jq_h]] <= jq_dst[jq_h];
        if (win_rd) begin
            q_id   <= p_id;
            q_line <= is_res ? {255'd0, valid[mu], res[mu]} : '1;
        end
        if (js == J_READ && m_gnt[0]) j_line <= m_rline[0];
    end

    // ---------------- the gate group ----------------
    typedef enum logic [3:0] { G_IDLE, G_RESET, G_CLAIM, G_READ, G_WRITE, G_GO, G_CLEAR, G_RUN, G_GATHER, G_STORE } gst_e;
    gst_e         gs;
    logic [57:0]  grp_src, grp_dst;
    logic [31:0]  grp_count, g_left, g_cycles;
    logic [15:0]  grp_pid, g_pid;
    logic [1:0]   g_todo;                          // run, store
    logic [57:0]  g_line_no;
    logic [511:0] g_line;
    logic [3:0]   g_word;                          // pair of the line; or word of the store line
    logic [15:0]  g_unit;                          // unit pair being stored
    logic         c_we, g_done;
    logic [31:0]  c_addr, c_data, g_rd_addr, g_rd;
    logic [15:0]  c_pid;
    always_comb begin
        c_we   = 1'b0;
        c_addr = {8'd1, 8'd0, 16'hFF00};
        c_data = 32'(grp_pid);
        c_pid  = grp_pid;
        case (gs)
            G_CLAIM: begin c_we = 1'b1; c_pid = '0; end
            G_WRITE: begin
                c_we   = 1'b1;
                c_addr = g_line[64 * 32'(g_word[2:0]) +: 32];
                c_data = g_line[64 * 32'(g_word[2:0]) + 32 +: 32];
            end
            G_GO: begin c_we = 1'b1; c_addr = {8'd1, 8'd0, 16'hFF01}; c_data = 32'd1; end
            default: ;
        endcase
        g_rd_addr = {8'd0, 8'(g_unit + 16'(g_word[3])), 16'h0200 + 16'(g_word[2:0])};
    end
    nand_group #(.UNITS(GROUP_UNITS)) u_group (
        .clk(clk), .rst_n(rst_sync_n && gs != G_RESET),
        .cfg_we(c_we), .cfg_addr(c_addr), .cfg_data(c_data), .cfg_pid(c_pid),
        .rd_addr(g_rd_addr), .rd_data(g_rd), .done(g_done), .pid(g_pid)
    );
    assign m_req[2]   = gs == G_READ || gs == G_STORE;
    assign m_we[2]    = gs == G_STORE;
    assign m_addr[2]  = {g_line_no, 6'd0};
    assign m_wline[2] = g_line;
    assign m_lmask[2] = '1;
    wire   g_start    = wr && t_off == 64'hA0 && gs == G_IDLE && t_wdata[2:0] != '0;
    function automatic gst_e after(input logic [1:0] todo);    // the next step after load, or after run
        return todo[0] ? G_GO : todo[1] ? G_GATHER : G_IDLE;
    endfunction

    // ---------------- registers ----------------
    always_comb begin
        t_rdata = '0;
        case (t_off)
            64'h00:  t_rdata = {32'd0, 16'(GROUP_UNITS), 8'(COLS), 8'(ROWS)};
            64'h08, 64'h10, 64'h18, 64'h20: t_rdata = valid[64 * 32'(2'(t_off[5:3] - 3'd1)) +: 64];
            64'h40:  t_rdata = {job_src, 6'd0};
            64'h48:  t_rdata = {job_dst, 6'd0};
            64'h50:  t_rdata = {55'd0, js != J_IDLE, 4'd0, jq_n};
            64'h80:  t_rdata = {grp_src, 6'd0};
            64'h88:  t_rdata = 64'(grp_count);
            64'h90:  t_rdata = {32'd0, g_pid, grp_pid};
            64'h98:  t_rdata = {grp_dst, 6'd0};
            64'hA0:  t_rdata = {g_cycles, 31'd0, gs != G_IDLE};
            default: ;
        endcase
    end

    always_ff @(posedge clk or negedge rst_sync_n) begin
        if (!rst_sync_n) begin
            half <= 1'b0; turn <= 1'b0; valid <= '0; tell <= '0; g_tell <= 1'b0; q_valid <= 1'b0;
            store <= '0; owe <= '0;
            job_src <= '0; job_dst <= '0; jq_src <= '0; jq_dst <= '0; jq_unit <= '0; jq_h <= '0; jq_t <= '0; jq_n <= '0;
            js <= J_IDLE; j_src <= '0; j_idx <= '0; j_unit <= '0; j_half <= 1'b0;
            gs <= G_IDLE; grp_src <= '0; grp_dst <= '0; grp_count <= '0; grp_pid <= 16'd1; g_left <= '0; g_cycles <= '0;
            g_todo <= '0; g_line_no <= '0; g_line <= '0; g_word <= '0; g_unit <= '0;
        end else begin
            // beats into the bridge
            turn <= !turn;
            if (w_valid && !pick_j && s_ready) half <= !half;
            if (win_rd) q_valid <= 1'b1;
            else if (!x_rsp_valid) q_valid <= 1'b0;

            // registers
            if (wr)
                case (t_off)
                    64'h08, 64'h10, 64'h18, 64'h20:
                        for (int b = 0; b < 64; b++)
                            if (t_wdata[b] && t_wmask[b / 8]) valid[64 * 32'(2'(t_off[5:3] - 3'd1)) + b] <= 1'b0;
                    64'h40: job_src   <= t_wdata[63:6];
                    64'h48: job_dst   <= t_wdata[63:6];
                    64'h80: if (gs == G_IDLE) grp_src   <= t_wdata[63:6];
                    64'h88: if (gs == G_IDLE) grp_count <= t_wdata[31:0];
                    64'h90: if (gs == G_IDLE) grp_pid   <= t_wdata[15:0];
                    64'h98: if (gs == G_IDLE) grp_dst   <= t_wdata[63:6];
                    default: ;
                endcase

            // doorbells
            if (hdb_ready) begin
                if (tell != '0) tell[first] <= 1'b0;
                else            g_tell      <= 1'b0;
            end

            // results: announced once they can be read, a job's after it is in memory
            if (r_valid) begin
                if (store[ru]) owe[ru] <= 1'b1;
                else begin
                    valid[ru] <= 1'b1;
                    tell[ru]  <= 1'b1;
                end
                store[ru] <= 1'b0;
            end
            if (m_gnt[1]) begin
                owe[ow]   <= 1'b0;
                valid[ow] <= 1'b1;
                tell[ow]  <= 1'b1;
            end

            // tile jobs
            if (jq_put) begin
                jq_src[jq_t]  <= job_src;
                jq_dst[jq_t]  <= job_dst;
                jq_unit[jq_t] <= t_wdata[7:0];
                jq_t          <= jq_t + 3'd1;
            end
            jq_n <= jq_n + 4'(jq_put) - 4'(j_go);
            case (js)
                J_IDLE: if (j_go) begin
                    js     <= J_READ;
                    j_src  <= jq_src[jq_h];
                    j_unit <= jq_unit[jq_h];
                    j_idx  <= '0;
                    store[jq_unit[jq_h]] <= 1'b1;
                    jq_h   <= jq_h + 3'd1;
                end
                J_READ: if (m_gnt[0]) begin js <= J_BEATS; j_half <= 1'b0; end
                default: if (pick_j && s_ready) begin
                    j_half <= !j_half;
                    if (j_half) begin
                        j_idx <= j_idx + 8'd1;
                        js    <= (j_idx == 8'hFF) ? J_IDLE : J_READ;
                    end
                end
            endcase

            // the group
            case (gs)
                G_IDLE: if (g_start) begin
                    g_todo    <= t_wdata[2:1];
                    g_left    <= grp_count;
                    g_line_no <= grp_src;
                    g_unit    <= '0;
                    g_word    <= '0;
                    gs        <= t_wdata[0] ? (t_wdata[3] ? G_CLAIM : G_RESET) : after(t_wdata[2:1]);
                end
                G_RESET: gs <= G_CLAIM;
                G_CLAIM: gs <= (g_left != '0 && in_mem({g_line_no, 6'd0})) ? G_READ : after(g_todo);
                G_READ: if (m_gnt[2]) begin g_line <= m_rline[2]; g_word <= '0; gs <= G_WRITE; end
                G_WRITE: begin
                    g_left <= g_left - 32'd1;
                    g_word <= g_word + 4'd1;
                    if (g_left == 32'd1) begin g_word <= '0; gs <= after(g_todo); end
                    else if (g_word[2:0] == 3'd7) begin
                        g_line_no <= g_line_no + 58'd1;
                        gs        <= in_mem({g_line_no + 58'd1, 6'd0}) ? G_READ : after(g_todo);
                    end
                end
                G_GO:    begin g_cycles <= '0; gs <= G_CLEAR; end          // the group registers go,
                G_CLEAR: gs <= G_RUN;                                      // clears its fired flags,
                G_RUN: begin                                               // and the gates fire
                    if (!g_done || g_cycles == '0) g_cycles <= g_cycles + 32'd1;
                    if (g_done && g_cycles != '0) begin
                        g_word <= '0;
                        gs     <= after({g_todo[1], 1'b0});
                        if (!g_todo[1]) g_tell <= 1'b1;
                    end
                end
                G_GATHER: begin
                    g_line[32 * 32'(g_word) +: 32] <= g_rd;
                    g_word <= g_word + 4'd1;
                    if (g_word == 4'd15) begin
                        g_line_no <= grp_dst + {43'd0, g_unit[15:1]};
                        gs        <= in_mem({grp_dst + {43'd0, g_unit[15:1]}, 6'd0}) ? G_STORE : G_IDLE;
                    end
                end
                default: if (m_gnt[2]) begin
                    g_unit <= g_unit + 16'd2;
                    if (32'(g_unit) + 2 >= GROUP_UNITS) begin gs <= G_IDLE; g_tell <= 1'b1; end
                    else gs <= G_GATHER;
                end
            endcase
        end
    end

    wire unused_ok = &{1'b0, s_ack, s_rdata, p_addr[63:25], p_addr[5:0], irq, r_last, r_data[319:288],
                       r_data[279:256], m_rline[1], t_off[2:0]};
endmodule : arch_die
