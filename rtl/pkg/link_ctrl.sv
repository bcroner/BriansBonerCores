// The controller at one end of a die-to-die link: the link layer between a
// die port's packets and a PHY that carries one flit per cycle each way and may
// corrupt or lose some.
//
//   Training   the ends exchange TS1 until each has heard the other, then TS2;
//              up means both ends know that both can hear. A link that brings
//              no good flit for SILENCE cycles, or a TS1, goes down and trains
//              again; packets in flight are lost then (the die ports time out
//              or see the link go down)
//   Integrity  every packet has a sequence number and a CRC-32, every flit's
//              header a CRC-16. The receiver takes packets strictly in order;
//              on a bad or missing one it asks for everything after the last
//              good one, and the sender goes back and repeats it from its
//              replay buffer. An acknowledgement that does not come within
//              REPLAY cycles has the same effect
//   Flow       credits: a packet is sent only if the receiver has a free buffer
//              for its channel, so nothing is ever dropped for lack of room and
//              a full channel does not hold up the other
//
// In a PCIe controller this is the data link layer plus link training. The
// formats here are this package's own, not PCIe's: both ends are ours. The
// two channels take turns when both have packets.
module link_ctrl
    import die_link_pkg::*;
    import link_phy_pkg::*;
#(
    parameter int unsigned DEPTH   = 64,              // receive buffers per channel, and replay buffer (power of 2, <= 64)
    parameter int unsigned REPLAY  = 512,
    parameter int unsigned SILENCE = 256
)(
    input  logic      clk,
    input  logic      rst_n,
    output logic      up,
    // packets out, packets in
    input  logic      treq_valid, output logic treq_ready, input  link_req_t treq,
    input  logic      tcpl_valid, output logic tcpl_ready, input  link_cpl_t tcpl,
    output logic      rreq_valid, input  logic rreq_ready, output link_req_t rreq,
    output logic      rcpl_valid, input  logic rcpl_ready, output link_cpl_t rcpl,
    // PHY
    output flit_t     tx,
    input  logic      rx_valid,
    input  flit_t     rx,
    // telemetry
    output logic [31:0] n_bad,                        // flits or packets that failed a check
    output logic [31:0] n_replay                      // times the sender went back
);
    localparam int unsigned DB = $clog2(DEPTH);

    // ---------------- receive: registered, then checked ----------------
    flit_t r;
    logic  rv;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) rv <= 1'b0;
        else        rv <= rx_valid;
    always_ff @(posedge clk)
        if (rx_valid) r <= rx;
    logic h_ok, is_pkt, p_ok;
    always_comb begin
        h_ok   = rv && crc16({r.kind, r.seq, r.ack, r.nak, r.cr_req, r.cr_cpl}) == r.hcrc;
        is_pkt = h_ok && (r.kind == FL_REQ || r.kind == FL_CPL);
        p_ok   = 1'b0;
        if (is_pkt) p_ok = crc32({r.seq, r.pkt}) == r.pcrc;
    end

    // ---------------- training ----------------
    typedef enum logic [1:0] { L_TS1, L_TS2, L_UP } lst_e;
    lst_e        ls;
    logic [3:0]  heard;
    logic [31:0] quiet;
    assign up = ls == L_UP;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ls <= L_TS1; heard <= '0; quiet <= '0;
        end else begin
            quiet <= h_ok ? '0 : quiet + 32'd1;
            case (ls)
                L_TS1: if (h_ok) begin                         // 8 good training flits in a row
                    heard <= (r.kind == FL_TS1 || r.kind == FL_TS2) ? heard + 4'd1 : '0;
                    if (heard == 4'd7) begin ls <= L_TS2; heard <= '0; end
                end else if (rv) heard <= '0;
                L_TS2: if (h_ok) begin                         // and 8 that say the peer hears us
                    if (r.kind == FL_TS2) heard <= heard + 4'd1;
                    if (heard == 4'd7 || (r.kind != FL_TS1 && r.kind != FL_TS2)) begin ls <= L_UP; heard <= '0; end
                end
                default: if (h_ok && r.kind == FL_TS1) begin ls <= L_TS1; heard <= '0; end
            endcase
            if (quiet >= SILENCE) begin ls <= L_TS1; heard <= '0; quiet <= '0; end
        end
    end

    // ---------------- receive side: in order, into a buffer per channel ----------------
    logic [7:0]    got;                               // last packet taken
    logic          lost;                              // something after it was lost
    logic [7:0]    out_req, out_cpl;                  // running counts of packets taken out
    logic [DB:0]   nq, nc;
    logic [DB-1:0] qh, qt, ch, ct;
    link_req_t     qbuf [DEPTH];
    link_cpl_t     cbuf [DEPTH];
    wire           take = up && p_ok && r.seq == got + 8'd1;
    wire           q_put = take && r.kind == FL_REQ, c_put = take && r.kind == FL_CPL;
    assign rreq_valid = nq != '0;
    assign rcpl_valid = nc != '0;
    assign rreq       = qbuf[qh];
    assign rcpl       = cbuf[ch];
    wire           q_get = rreq_valid && rreq_ready, c_get = rcpl_valid && rcpl_ready;
    always_ff @(posedge clk) begin
        if (q_put) qbuf[qt] <= r.pkt;
        if (c_put) cbuf[ct] <= r.pkt[$bits(link_cpl_t)-1:0];
    end

    // ---------------- send side ----------------
    // Packets go into the replay buffer and out on the link in the same cycle; when
    // the sender goes back, the buffer is read again from the oldest one the
    // peer does not have.
    logic [7:0]     nxt, ackd, cur;                   // next new number; last acknowledged; next to send
    logic [7:0]     sent_req, sent_cpl;               // running counts
    logic [7:0]     cr_req, cr_cpl;                   // the peer's
    logic [PKB:0]   rbuf [DEPTH];                     // {completion, packet}
    logic [31:0]    wait_ack;
    logic           turn, quiet_nak;
    wire            replaying = cur != nxt;
    wire            room  = nxt - ackd - 8'd1 < 8'(DEPTH);
    wire            req_ok = up && !replaying && room && sent_req - cr_req < 8'(DEPTH);
    wire            cpl_ok = up && !replaying && room && sent_cpl - cr_cpl < 8'(DEPTH);
    // two entries at the door of each channel, so that ready depends on nothing
    // the die port does in the same cycle
    link_req_t [1:0] iq;
    link_cpl_t [1:0] ic;
    logic [1:0]      iqn, icn;
    assign treq_ready = up && !iqn[1];
    assign tcpl_ready = up && !icn[1];
    wire            new_c = icn != '0 && cpl_ok && (turn || !(iqn != '0 && req_ok));
    wire            new_q = iqn != '0 && req_ok && !new_c;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) begin iqn <= '0; icn <= '0; end
        else if (!up) begin iqn <= '0; icn <= '0; end
        else begin
            iqn <= iqn + 2'(treq_valid && treq_ready) - 2'(new_q);
            icn <= icn + 2'(tcpl_valid && tcpl_ready) - 2'(new_c);
        end
    always_ff @(posedge clk) begin
        if (new_q) iq[0] <= iq[1];
        if (new_c) ic[0] <= ic[1];
        if (treq_valid && treq_ready) iq[iqn[0] && !new_q] <= treq;
        if (tcpl_valid && tcpl_ready) ic[icn[0] && !new_c] <= tcpl;
    end
    logic [PKB:0]   p;
    always_comb begin
        p = rbuf[cur[DB-1:0]];
        if (new_c)      p = {1'b1, (PKB)'(ic[0])};
        else if (new_q) p = {1'b0, iq[0]};
    end
    wire            send = up && (replaying || new_c || new_q);
    // the peer's word on what it has: only numbers that were sent count
    wire            ack_new = up && h_ok && r.kind != FL_TS1 && r.kind != FL_TS2 && (r.ack - ackd) != '0 &&
                              (r.ack - ackd) < (nxt - ackd);
    wire            ack_now = up && h_ok && r.kind != FL_TS1 && r.kind != FL_TS2 && (r.ack == ackd || ack_new);

    // the flit, registered; its CRCs belong to the stage after
    logic [PKB-1:0] s_pkt;
    fl_kind_e       s_kind;
    logic [7:0]     s_seq, s_ack, s_crq, s_crc;
    logic           s_nak;
    always_comb begin
        tx.kind   = s_kind;
        tx.seq    = s_seq;
        tx.ack    = s_ack;
        tx.nak    = s_nak;
        tx.cr_req = s_crq;
        tx.cr_cpl = s_crc;
        tx.pkt    = s_pkt;
        tx.hcrc   = crc16({s_kind, s_seq, s_ack, s_nak, s_crq, s_crc});
        tx.pcrc   = '0;
        if (s_kind == FL_REQ || s_kind == FL_CPL) tx.pcrc = crc32({s_seq, s_pkt});
    end
    always_ff @(posedge clk) begin
        if (new_c || new_q) rbuf[cur[DB-1:0]] <= p;
        if (send) s_pkt <= p[PKB-1:0];
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            got <= '1; lost <= 1'b0; out_req <= '0; out_cpl <= '0;
            nq <= '0; nc <= '0; qh <= '0; qt <= '0; ch <= '0; ct <= '0;
            nxt <= '0; ackd <= '1; cur <= '0; sent_req <= '0; sent_cpl <= '0; cr_req <= '0; cr_cpl <= '0;
            wait_ack <= '0; turn <= 1'b0; quiet_nak <= 1'b0;
            s_kind <= FL_TS1; s_seq <= '0; s_ack <= '1; s_nak <= 1'b0; s_crq <= '0; s_crc <= '0;
            n_bad <= '0; n_replay <= '0;
        end else begin
            if (rv && (!h_ok || (is_pkt && !p_ok))) n_bad <= n_bad + 32'd1;
            s_kind <= ls == L_TS1 ? FL_TS1 : ls == L_TS2 ? FL_TS2 : !send ? FL_IDLE : p[PKB] ? FL_CPL : FL_REQ;
            s_seq  <= cur;
            s_ack  <= got;
            s_nak  <= lost;
            s_crq  <= out_req;
            s_crc  <= out_cpl;
            if (!up) begin
                got <= '1; lost <= 1'b0; out_req <= '0; out_cpl <= '0;
                nq <= '0; nc <= '0; qh <= '0; qt <= '0; ch <= '0; ct <= '0;
                nxt <= '0; ackd <= '1; cur <= '0; sent_req <= '0; sent_cpl <= '0; cr_req <= '0; cr_cpl <= '0;
                wait_ack <= '0; quiet_nak <= 1'b0;
            end else begin
                // receive
                if (take) begin got <= got + 8'd1; lost <= 1'b0; end
                else if (rv && (!h_ok || (is_pkt && (!p_ok || (r.seq - got - 8'd1) < 8'd128)))) lost <= 1'b1;
                nq <= nq + (DB+1)'(q_put) - (DB+1)'(q_get);
                nc <= nc + (DB+1)'(c_put) - (DB+1)'(c_get);
                if (q_put) qt <= qt + 1'b1;
                if (c_put) ct <= ct + 1'b1;
                if (q_get) begin qh <= qh + 1'b1; out_req <= out_req + 8'd1; end
                if (c_get) begin ch <= ch + 1'b1; out_cpl <= out_cpl + 8'd1; end

                // send
                turn <= new_q ? 1'b1 : new_c ? 1'b0 : turn;
                if (new_c || new_q) nxt <= nxt + 8'd1;
                if (new_q) sent_req <= sent_req + 8'd1;
                if (new_c) sent_cpl <= sent_cpl + 8'd1;
                if (send)  cur <= cur + 8'd1;
                if (ack_now) begin cr_req <= r.cr_req; cr_cpl <= r.cr_cpl; end
                if (ack_new) ackd <= r.ack;
                wait_ack <= (ack_new || ackd + 8'd1 == nxt) ? '0 : wait_ack + 32'd1;
                // go back: once per request to do so (the repeated packets take a
                // round trip to clear the peer's nak), or when no answer comes
                if (!(ack_now && r.nak) && h_ok) quiet_nak <= 1'b0;
                if ((ack_now && r.nak && !quiet_nak) || wait_ack >= REPLAY) begin
                    cur       <= (ack_new ? r.ack : ackd) + 8'd1;
                    if ((ack_new ? r.ack : ackd) + 8'd1 != nxt || new_c || new_q) n_replay <= n_replay + 32'd1;
                    quiet_nak <= 1'b1;
                    wait_ack  <= '0;
                end
            end
        end
    end
endmodule : link_ctrl
