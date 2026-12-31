// The bridge and compute_tile_16x16 are separate top-level blocks, connected
// at the chip or chiplet level (see tb/tb_tile.sv for one connection).
/* verilator lint_off MULTITOP */
module pcie_tile_bridge
    import brians_arch_pkg::*;
#(
    parameter logic [31:0] TILE_ID = 32'h0000_0001,
    parameter int unsigned ROWS    = TILE_ROWS
)(
    // The bridge is combinational; clk and rst_n are kept for a registered variant.
    /* verilator lint_off UNUSEDSIGNAL */
    input  logic                     clk,
    input  logic                     rst_n,
    /* verilator lint_on UNUSEDSIGNAL */

    // AXI4-Stream Slave (Host PCIe DMA / Chiplet Interconnect -> BriansArch Tile)
    // Beat format: [383:352]=tile_id, [351:348]=row_lane, [347:344]=col_unit,
    //              [343:256]=reserved, [255:0]=256-bit unit load beat
    // A unit takes 512 beats: 256 instruction beats, then 256 cache beats (see nand_unit_256).
    /* verilator lint_off UNUSEDSIGNAL */
    input  logic [383:0]             s_axis_tdata,
    input  logic                     s_axis_tvalid,
    input  logic                     s_axis_tlast,
    /* verilator lint_on UNUSEDSIGNAL */
    output logic                     s_axis_tready,

    // AXI4-Stream Master (BriansArch Tile -> Host PCIe DMA / Chiplet Interconnect)
    // Beat format: [319:288]=tile_id, [287:284]=row_lane, [283:280]=col_unit, [255:0]=256-bit NAND result
    output logic [319:0]             m_axis_tdata,
    output logic                     m_axis_tvalid,
    output logic                     m_axis_tlast,
    input  logic                     m_axis_tready,

    // Direct hardware interface to compute_tile_16x16
    output logic [ROWS-1:0]          row_lane_sel,
    output logic [3:0]               col_unit_sel      [ROWS],
    output logic [ROWS-1:0]          lane_single_line,
    output logic [ROWS-1:0]          lane_io_write_en,
    output logic [UNIT_IO_WIDTH-1:0] lane_io_data_in   [ROWS],

    input  logic [UNIT_IO_WIDTH-1:0] lane_io_data_out  [ROWS],
    /* verilator lint_off UNUSEDSIGNAL */
    input  logic [ROWS-1:0]          lane_unit_busy,
    /* verilator lint_on UNUSEDSIGNAL */
    input  logic [ROWS-1:0]          lane_unit_accept,
    input  logic [ROWS-1:0]          lane_unit_done,
    input  logic [3:0]               lane_done_col     [ROWS]
);

    wire [31:0] target_tile = s_axis_tdata[383:352];
    wire [3:0]  target_row  = s_axis_tdata[351:348];
    wire [3:0]  target_col  = s_axis_tdata[347:344];
    wire        tile_match  = (target_tile == TILE_ID);
    wire        row_valid   = (32'(target_row) < ROWS);

    // Priority encoder: the lowest lane holding a finished result is drained first
    logic [3:0] drain_row;
    logic       any_done;
    always_comb begin
        drain_row = 4'd0;
        any_done  = 1'b0;
        for (int r = ROWS - 1; r >= 0; r--) begin
            if (lane_unit_done[r]) begin
                drain_row = 4'(r);
                any_done  = 1'b1;
            end
        end
    end

    // An incoming beat for the lane being drained waits one handshake, because the
    // lane's column select is pointing at the finished unit.
    wire in_beat     = s_axis_tvalid && tile_match && row_valid;
    wire lane_conflict = any_done && (target_row == drain_row);
    wire in_steer    = in_beat && !lane_conflict;           // point the lane at the target unit
    wire in_accept   = in_steer && lane_unit_accept[target_row[$clog2(ROWS > 1 ? ROWS : 2)-1:0]];
    wire drain_fire  = any_done && m_axis_tready;            // result handed to the host this cycle

    // Beats for another tile, or for a lane this tile does not have, are dropped.
    assign s_axis_tready = !(s_axis_tvalid && tile_match && row_valid) || in_accept;

    // Drive 2-phase addressing and 256-bit I/O bus to the selected lanes
    always_comb begin
        row_lane_sel     = '0;
        lane_single_line = '0;
        lane_io_write_en = '0;
        for (int r = 0; r < ROWS; r++) begin
            col_unit_sel[r]    = 4'd0;
            lane_io_data_in[r] = '0;
        end

        if (any_done) begin
            // Point the draining lane at the finished unit; on the handshake, select it
            // with the single line low, which returns the unit to IDLE.
            col_unit_sel[drain_row] = lane_done_col[drain_row];
            if (drain_fire) row_lane_sel[drain_row] = 1'b1;
        end

        if (in_steer) begin
            col_unit_sel[target_row] = target_col;
            if (in_accept) begin
                row_lane_sel[target_row]     = 1'b1;
                lane_single_line[target_row] = 1'b1;
                lane_io_write_en[target_row] = 1'b1;
                lane_io_data_in[target_row]  = s_axis_tdata[255:0];
            end
        end
    end

    assign m_axis_tvalid = any_done;
    assign m_axis_tlast  = any_done;
    assign m_axis_tdata  = {TILE_ID, drain_row, lane_done_col[drain_row], 24'd0, lane_io_data_out[drain_row]};

endmodule : pcie_tile_bridge
