// A package link, both ways: two die_link_dir instances (see die_link_dir.sv).
module die_link #(
    parameter int unsigned WIDTH   = 16,
    parameter int unsigned LAT     = 8,
    parameter int unsigned CREDITS = 8
)(
    input  logic         clk,
    input  logic         rst_n,
    // A side
    input  logic         a_tx_valid,
    output logic         a_tx_ready,
    input  logic         a_tx_doorbell,
    input  logic [63:0]  a_tx_addr,
    input  logic [511:0] a_tx_data,
    input  logic [63:0]  a_tx_mask,
    output logic         a_rx_valid,
    input  logic         a_rx_ready,
    output logic         a_rx_doorbell,
    output logic [63:0]  a_rx_addr,
    output logic [511:0] a_rx_data,
    output logic [63:0]  a_rx_mask,
    // B side
    input  logic         b_tx_valid,
    output logic         b_tx_ready,
    input  logic         b_tx_doorbell,
    input  logic [63:0]  b_tx_addr,
    input  logic [511:0] b_tx_data,
    input  logic [63:0]  b_tx_mask,
    output logic         b_rx_valid,
    input  logic         b_rx_ready,
    output logic         b_rx_doorbell,
    output logic [63:0]  b_rx_addr,
    output logic [511:0] b_rx_data,
    output logic [63:0]  b_rx_mask,
    // flits carried each way
    output logic [63:0]  a_to_b_flits,
    output logic [63:0]  b_to_a_flits
);
    die_link_dir #(.WIDTH(WIDTH), .LAT(LAT), .CREDITS(CREDITS)) u_ab (
        .clk(clk), .rst_n(rst_n),
        .tx_valid(a_tx_valid), .tx_ready(a_tx_ready), .tx_doorbell(a_tx_doorbell),
        .tx_addr(a_tx_addr), .tx_data(a_tx_data), .tx_mask(a_tx_mask),
        .rx_valid(b_rx_valid), .rx_ready(b_rx_ready), .rx_doorbell(b_rx_doorbell),
        .rx_addr(b_rx_addr), .rx_data(b_rx_data), .rx_mask(b_rx_mask),
        .flits(a_to_b_flits)
    );
    die_link_dir #(.WIDTH(WIDTH), .LAT(LAT), .CREDITS(CREDITS)) u_ba (
        .clk(clk), .rst_n(rst_n),
        .tx_valid(b_tx_valid), .tx_ready(b_tx_ready), .tx_doorbell(b_tx_doorbell),
        .tx_addr(b_tx_addr), .tx_data(b_tx_data), .tx_mask(b_tx_mask),
        .rx_valid(a_rx_valid), .rx_ready(a_rx_ready), .rx_doorbell(a_rx_doorbell),
        .rx_addr(a_rx_addr), .rx_data(a_rx_data), .rx_mask(a_rx_mask),
        .flits(b_to_a_flits)
    );
endmodule : die_link
