// What a link controller hands its PHY every cycle: one flit.
//
// A flit always goes out, with or without a packet in it, and always carries
// the state of the receiving direction: the last sequence number received in
// order, and how many packets of each channel have left the receive buffers.
// Those are running counts, so a lost flit loses nothing that the next one
// does not repeat.
package link_phy_pkg;
    import die_link_pkg::*;
    localparam int unsigned PKB = $bits(link_req_t);           // the larger packet

    typedef enum logic [2:0] {
        FL_IDLE = 3'd0,       // no packet
        FL_REQ  = 3'd1,       // a request
        FL_CPL  = 3'd2,       // a completion
        FL_TS1  = 3'd3,       // training: "I am here"
        FL_TS2  = 3'd4        // training: "I hear you"
    } fl_kind_e;

    typedef struct packed {
        fl_kind_e       kind;
        logic [7:0]     seq;       // of the packet
        logic [7:0]     ack;       // last packet received in order
        logic           nak;       // packets after ack were lost: send them again
        logic [7:0]     cr_req;    // requests, completions taken out of the receive buffers
        logic [7:0]     cr_cpl;
        logic [15:0]    hcrc;      // CRC-16 of the fields above
        logic [31:0]    pcrc;      // CRC-32 of the sequence number and the packet
        logic [PKB-1:0] pkt;
    } flit_t;
    localparam int unsigned HB = 36;                           // bits the header CRC covers

    // CRC-16-CCITT and CRC-32 (IEEE 802.3), bit by bit from the top; synthesis
    // unrolls them into XOR trees
    function automatic logic [15:0] crc16(input logic [HB-1:0] d);
        logic [15:0] c;
        c = '1;
        for (int i = int'(HB) - 1; i >= 0; i--) c = {c[14:0], 1'b0} ^ ((c[15] ^ d[i]) ? 16'h1021 : 16'h0);
        return c;
    endfunction
    function automatic logic [31:0] crc32(input logic [PKB+7:0] d);
        logic [31:0] c;
        c = '1;
        for (int i = int'(PKB) + 7; i >= 0; i--) c = {c[30:0], 1'b0} ^ ((c[31] ^ d[i]) ? 32'h04C1_1DB7 : 32'h0);
        return c;
    endfunction
endpackage : link_phy_pkg
