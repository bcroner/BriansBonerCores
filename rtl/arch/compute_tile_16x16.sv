module compute_tile_16x16
    import brians_arch_pkg::*;
#(
    // Lanes and units per lane; 16 x 16 in the architecture. Smaller values build
    // a smaller tile with the same behavior (used by the testbench).
    parameter int unsigned ROWS = TILE_ROWS,
    parameter int unsigned COLS = TILE_COLS
)(
    input  logic                     clk,
    input  logic                     rst_n,

    // Two-phase addressing from 17-core StripperOS RISC-V Controller:
    // Phase 1: row_lane_sel[15:0] selects horizontal lane (1 dedicated RISC-V core per lane)
    // Phase 2: col_unit_sel[16][3:0] selects vertical 256-NAND unit [0..15] within each lane
    input  logic [ROWS-1:0]          row_lane_sel,
    input  logic [3:0]               col_unit_sel      [ROWS],
    input  logic [ROWS-1:0]          lane_single_line,
    input  logic [ROWS-1:0]          lane_io_write_en,
    input  logic [UNIT_IO_WIDTH-1:0] lane_io_data_in   [ROWS],

    output logic [UNIT_IO_WIDTH-1:0] lane_io_data_out  [ROWS],  // from the selected unit
    output logic [ROWS-1:0]          lane_unit_busy,            // selected unit is busy
    output logic [ROWS-1:0]          lane_unit_accept,          // selected unit takes load beats
    output logic [ROWS-1:0]          lane_unit_done,            // some unit in the lane holds a result
    output logic [3:0]               lane_done_col     [ROWS]   // lowest such unit
);

    genvar r, c;
    generate
        for (r = 0; r < ROWS; r++) begin : gen_row_lane
            logic [UNIT_IO_WIDTH-1:0] col_out  [COLS];
            logic [COLS-1:0]          col_busy;
            logic [COLS-1:0]          col_accept;
            logic [COLS-1:0]          col_done;

            for (c = 0; c < COLS; c++) begin : gen_col_unit
                wire is_selected = row_lane_sel[r] && (col_unit_sel[r] == 4'(c));

                nand_unit_256 u_unit (
                    .clk             (clk),
                    .rst_n           (rst_n),
                    .unit_selected   (is_selected),
                    .single_line_sig (lane_single_line[r]),
                    .io_data_in      (lane_io_data_in[r]),
                    .io_write_en     (lane_io_write_en[r]),
                    .io_data_out     (col_out[c]),
                    .unit_busy       (col_busy[c]),
                    .unit_done       (col_done[c]),
                    .unit_accept     (col_accept[c])
                );
            end

            // Mux selected vertical unit's 256-bit I/O back to this lane's RISC-V core
            wire [3:0] sel = col_unit_sel[r];
            assign lane_io_data_out[r] = (32'(sel) < COLS) ? col_out[sel]    : '0;
            assign lane_unit_busy[r]   = (32'(sel) < COLS) ? col_busy[sel]   : 1'b0;
            assign lane_unit_accept[r] = (32'(sel) < COLS) ? col_accept[sel] : 1'b0;

            // Report the lowest-numbered unit of the lane that holds a finished result
            always_comb begin
                lane_unit_done[r] = 1'b0;
                lane_done_col[r]  = 4'd0;
                for (int k = COLS - 1; k >= 0; k--) begin
                    if (col_done[k]) begin
                        lane_unit_done[r] = 1'b1;
                        lane_done_col[r]  = 4'(k);
                    end
                end
            end
        end
    endgenerate

endmodule : compute_tile_16x16
