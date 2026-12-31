// One direction of a die-to-die link of a BriansBonerCores package
// (docs/PACKAGE.md).
//
// Every die has a PCIe x16 link to each of the other three, so a package has
// six links. The PHYs and controllers are IP; what this RTL describes is the
// logical link the dies see: a credited, in-order pipe carrying two kinds of
// flit between two dies.
//
//   doorbell  one 64-bit word (in the address field): die A rings die B
//   write     a 64-byte line and its byte mask, for the far die's memory
//
// WIDTH bytes cross the wire per cycle, so a flit takes 64/WIDTH cycles to
// serialize, and LAT is the serializer, wire and deserializer delay. Several
// flits are in flight at once, and they arrive in the order they were sent.
//
// Credits: the receiver has a buffer of CREDITS flits, and a sender may have
// that many sent and not yet taken by the far die. A credit comes back over
// the wire, LAT cycles after the far die takes a flit. A sender with no
// credit is not ready, which is the link's back pressure: no flit is ever
// dropped, and none can arrive to a full buffer. To run at full rate CREDITS
// must cover the round trip, about 2 * LAT + 8 cycles at 64/WIDTH cycles a
// flit; the default covers the default WIDTH and LAT.
module die_link_dir #(
    parameter int unsigned WIDTH   = 16,          // bytes per cycle, at most 64
    parameter int unsigned LAT     = 8,           // cycles, at least 1
    parameter int unsigned CREDITS = 8,           // power of 2
    localparam int unsigned BEATS  = (64 + WIDTH - 1) / WIDTH,
    localparam int unsigned BB     = $clog2(BEATS + 1),
    localparam int unsigned PB     = (CREDITS > 1) ? $clog2(CREDITS) : 1,
    localparam int unsigned CB     = $clog2(CREDITS + 1),
    localparam int unsigned FW     = 1 + 64 + 512 + 64
)(
    input  logic         clk,
    input  logic         rst_n,
    // sending die
    input  logic         tx_valid,
    output logic         tx_ready,
    input  logic         tx_doorbell,
    input  logic [63:0]  tx_addr,
    input  logic [511:0] tx_data,
    input  logic [63:0]  tx_mask,
    // receiving die
    output logic         rx_valid,
    input  logic         rx_ready,
    output logic         rx_doorbell,
    output logic [63:0]  rx_addr,
    output logic [511:0] rx_data,
    output logic [63:0]  rx_mask,
    // flits that have crossed
    output logic [63:0]  flits
);
    logic [FW-1:0]  s_flit;                       // the flit being serialized
    logic           s_busy;
    logic [BB-1:0]  s_beat;
    logic [LAT-1:0] w_v;                          // the wire
    logic [FW-1:0]  w_flit [LAT];
    logic [LAT-1:0] cr_v;                         // credits on their way back
    logic [CB-1:0]  credit;
    logic [FW-1:0]  buf_q [CREDITS];              // the receiver's buffer
    logic [PB-1:0]  wp, rp;
    logic [CB-1:0]  cnt;

    wire last_beat = s_busy && s_beat == BB'(BEATS - 1);
    wire send      = tx_valid && tx_ready;
    wire arrive    = w_v[LAT-1];
    wire take      = rx_valid && rx_ready;

    assign tx_ready = (!s_busy || last_beat) && credit != '0;
    assign rx_valid = cnt != '0;
    assign {rx_doorbell, rx_addr, rx_data, rx_mask} = buf_q[rp];

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s_busy <= 1'b0;
            s_beat <= '0;
            w_v    <= '0;
            cr_v   <= '0;
            credit <= CB'(CREDITS);
            wp     <= '0;
            rp     <= '0;
            cnt    <= '0;
            flits  <= '0;
        end else begin
            credit <= credit - CB'(send) + CB'(cr_v[LAT-1]);
            if (send) begin
                s_busy <= 1'b1;
                s_beat <= '0;
            end else if (last_beat) begin
                s_busy <= 1'b0;
            end else if (s_busy) begin
                s_beat <= s_beat + BB'(1);
            end
            w_v  <= LAT'({w_v, last_beat});
            cr_v <= LAT'({cr_v, take});
            cnt  <= cnt + CB'(arrive) - CB'(take);
            if (arrive) begin
                wp    <= (32'(wp) == CREDITS - 1) ? '0 : wp + PB'(1);
                flits <= flits + 64'd1;
            end
            if (take) rp <= (32'(rp) == CREDITS - 1) ? '0 : rp + PB'(1);
`ifndef SYNTHESIS
            if (arrive && 32'(cnt) == CREDITS)
                $fatal(1, "die_link: a flit arrived to a full buffer");
`endif
        end
    end

    // payloads need no reset: each has a valid bit or a count above
    always_ff @(posedge clk) begin
        if (send) s_flit <= {tx_doorbell, tx_addr, tx_data, tx_mask};
        w_flit[0] <= s_flit;
        for (int i = 1; i < int'(LAT); i++) w_flit[i] <= w_flit[i-1];
        if (arrive) buf_q[wp] <= w_flit[LAT-1];
    end
endmodule : die_link_dir
