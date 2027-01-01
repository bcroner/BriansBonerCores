// PCI Express data link layer of a x4 port, with the framing of 8 GT/s and
// faster links.
//
//   Sending    TLPs get a sequence number and an LCRC and stay in a retry buffer
//              until they are acknowledged; a Nak, or no answer for REPLAY
//              cycles, sends them again. Four replays in a row without progress
//              ask the PHY for a recovery
//   Receiving  only the next TLP in sequence with a good LCRC is taken; others
//              are answered with a Nak, repeated ones with an Ack
//   Flow       credits per class (posted, non-posted, completion) as in the
//              specification; completions are advertised as unlimited, which a
//              root port must do: it never has more reads out than it has room for
//
// The physical layer (SerDes, encoding, scrambling, lane deskew and the training
// state machine) is not here; it is bought. It hands over one beat per cycle of
// the unscrambled data stream:
//   phy_up    the link is trained; if it falls, everything here starts over
//   phy_l0    data flows; low during a recovery, after which both ends start
//             with a new token and TLPs that were cut off are sent again
//   recover   this end lost the framing, or gets nowhere: go through recovery
module pcie_dl
    import pcie_pkg::*;
#(
    parameter int unsigned RETRY  = 16,                        // TLPs in the retry buffer, power of 2
    parameter int unsigned RXQ    = 32,                        // received TLPs, power of 2
    parameter int unsigned PH     = 12,                        // credits advertised: posted, non-posted headers;
    parameter int unsigned NPH    = 12,                        // every one with room for a whole payload
    parameter int unsigned REPLAY = 1024,
    parameter int unsigned FCUPD  = 4096                       // repeat the credits at least this often
)(
    input  logic         clk,
    input  logic         rst_n,
    output logic         dl_up,
    // TLPs to send
    input  logic         tx_valid,
    output logic         tx_ready,
    input  tlp_t         tx,
    // TLPs received
    output logic         rx_valid,
    input  logic         rx_ready,
    output tlp_t         rx,
    // PHY
    input  logic         phy_up,
    input  logic         phy_l0,
    output logic         phy_recover,
    output logic [127:0] phy_tx,
    input  logic         phy_rx_valid,
    input  logic [127:0] phy_rx,
    // telemetry
    output logic [31:0]  n_bad,                                // TLPs and DLLPs that failed a check
    output logic [31:0]  n_replay
);
    localparam int unsigned TB = $clog2(RETRY), QB = $clog2(RXQ);

    // ================ receive ================
    typedef enum logic [1:0] { P_IDLE, P_TLP, P_SDP2, P_LOST } ps_e;
    ps_e          ps, ps_n;
    logic [5:0]   r_left, r_left_n, r_idx, r_idx_n;            // DWs to come, LCRC included; DWs taken
    logic [11:0]  r_seq, r_seq_n;
    logic [31:0]  r_crc, r_crc_n;
    logic [15:0]  r_sdp, r_sdp_n;
    logic [36:0][31:0] r_buf, r_buf_n, t_buf;                  // header and payload; those of a TLP that ends
    logic         t_end, t_good, frame_err;
    logic [1:0]   n_dbad;
    logic [1:0]   d_ok;                                        // up to two DLLPs end in a beat
    logic [1:0][31:0] d_w;
    always_comb begin
        ps_n = ps; r_left_n = r_left; r_idx_n = r_idx; r_seq_n = r_seq; r_crc_n = r_crc; r_sdp_n = r_sdp; r_buf_n = r_buf;
        t_end = 1'b0; t_good = 1'b0; frame_err = 1'b0; n_dbad = '0; d_ok = '0; d_w = '0; t_buf = r_buf;
        for (int i = 0; i < 4; i++) begin
            logic [31:0] w;
            w = phy_rx[32 * i +: 32];
            if (phy_rx_valid && phy_l0)
                case (ps_n)
                    P_IDLE:
                        if (w == '0) ;                         // logical idle
                        else if (stp_ok(w) && w[14:8] <= 7'd2 && {w[14:8], w[7:4]} >= 11'd5 && {w[14:8], w[7:4]} <= 11'd38) begin
                            ps_n     = P_TLP;
                            r_left_n = {w[9:8], w[7:4]} - 6'd1;
                            r_idx_n  = '0;
                            r_seq_n  = {w[19:16], w[31:24]};
                            r_crc_n  = crc32_seq(r_seq_n);
                        end else if (w[15:0] == SDP) begin
                            ps_n    = P_SDP2;
                            r_sdp_n = w[31:16];
                        end else begin
                            ps_n      = P_LOST;
                            frame_err = 1'b1;
                        end
                    P_TLP: begin
                        r_left_n = r_left_n - 6'd1;
                        if (r_left_n == '0) begin
                            t_end  = 1'b1;
                            t_good = w == ~r_crc_n;
                            t_buf  = r_buf_n;                  // another may start in this beat
                            ps_n   = P_IDLE;
                        end else begin
                            r_buf_n[r_idx_n] = w;
                            r_idx_n = r_idx_n + 6'd1;
                            r_crc_n = crc32_dw(r_crc_n, w);
                        end
                    end
                    P_SDP2: begin
                        ps_n = P_IDLE;
                        if (crc16_dllp({w[15:0], r_sdp_n}) == w[31:16]) begin
                            d_ok[i / 2] = 1'b1;                // two DLLPs cannot end in the same half
                            d_w[i / 2]  = {w[15:0], r_sdp_n};
                        end else n_dbad = n_dbad + 2'd1;
                    end
                    default: ;
                endcase
        end
        if (!phy_l0 || !phy_up) ps_n = P_IDLE;                 // after a recovery: a new token
    end
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) ps <= P_IDLE;
        else        ps <= ps_n;
    // the received TLP, one cycle after its end
    logic              e_v, e_good;
    logic [11:0]       e_seq;
    logic [5:0]        e_n;
    logic [36:0][31:0] e_buf;
    always_ff @(posedge clk) begin
        r_left <= r_left_n; r_idx <= r_idx_n; r_seq <= r_seq_n; r_crc <= r_crc_n; r_sdp <= r_sdp_n; r_buf <= r_buf_n;
        if (t_end) begin
            e_buf  <= t_buf;
            e_good <= t_good;
        end
        e_seq <= r_seq;
        e_n   <= r_idx;
        if (ps != P_TLP) begin                                 // started in this beat: too short to be whole
            e_seq <= r_seq_n;
            e_n   <= '0;
        end else begin
            for (int i = 0; i < 4; i++) if (32'(r_left) == 32'(i) + 1) e_n <= r_idx + 6'(i);
        end
    end
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) e_v <= 1'b0;
        else        e_v <= t_end;

    // header and payload apart
    tlp_t        e_tlp;
    logic [31:0] e_h0;
    wire  [5:0]  e_hn = e_h0[29] ? 6'd4 : 6'd3;
    assign e_h0 = swap(e_buf[0]);
    always_comb begin
        e_tlp      = '0;
        e_tlp.four = e_h0[29];
        e_tlp.data = e_h0[30];
        e_tlp.len  = e_h0[30] ? e_h0[5:0] : 6'd0;
        for (int i = 0; i < 4; i++) if (i < 32'(e_hn)) e_tlp.h[i] = swap(e_buf[i]);
        for (int i = 0; i < int'(MPS_DW); i++) e_tlp.d[i] = e_h0[29] ? e_buf[i + 4] : e_buf[i + 3];
    end
    // a payload's length in the header must be the length that came (no digest, no prefixes)
    wire         e_shape = !e_h0[31] && !e_h0[15] && (!e_h0[30] || (e_h0[9:6] == '0 && e_h0[5:0] <= 6'(MPS_DW) && e_h0[5:0] != '0)) &&
                           e_n == e_hn + e_tlp.len;

    logic [11:0] nrs;                                          // next sequence number to receive
    logic        nak_sent, want_ack, want_nak;
    logic        link;                                         // credits known both ways
    wire  [11:0] ahead  = e_seq - nrs;
    wire         e_take = e_v && link && e_good && ahead == '0;
    wire         e_dup  = e_v && link && e_good && ahead[11] ;

    tlp_t          rxq [RXQ];
    logic [QB-1:0] qh, qt;
    logic [QB:0]   qn;
    assign rx_valid = qn != '0;
    assign rx       = rxq[qh];
    wire           q_put = e_take && e_shape;                  // a malformed one is dropped, and counted
    wire           q_get = rx_valid && rx_ready;
    always_ff @(posedge clk) if (q_put) rxq[qt] <= e_tlp;

    // ================ flow control ================
    logic [2:0][7:0]  lim_h;                                   // the peer's limits
    logic [2:0][11:0] lim_d;
    logic [2:0]       inf_h, inf_d, fc1, fc2;
    logic [2:0][7:0]  used_h;
    logic [2:0][11:0] used_d;
    logic [1:0][7:0]  al_h;                                    // what we have allowed: posted, non-posted
    logic [1:0][11:0] al_d;
    logic [1:0]       want_fc;
    logic [31:0]      t_fc;
    fc_e              tc;
    assign tc = fc_class(tx.h[0][31:24]);
    wire  [11:0]      need_d = (12'(tx.len) + 12'd3) >> 2;
    wire  [7:0]       after_h = lim_h[tc] - used_h[tc] - 8'd1;
    wire  [11:0]      after_d = lim_d[tc] - used_d[tc] - need_d;
    wire              credit  = (inf_h[tc] || !after_h[7]) && (inf_d[tc] || !after_d[11]);
    fc_e              rc;
    assign rc = fc_class(rx.h[0][31:24]);

    // ================ send ================
    typedef enum logic [1:0] { D_DOWN, D_INIT1, D_INIT2, D_UP } dst_e;
    dst_e        ds;
    assign link  = ds == D_INIT2 || ds == D_UP;
    assign dl_up = ds == D_UP;
    logic [11:0] nxt, ackd, cur;                               // next new; last acknowledged; next to send
    tlp_t        retry [RETRY];
    wire         room = nxt - ackd - 12'd1 < 12'(RETRY);
    assign       tx_ready = dl_up && room && credit;
    wire         t_put = tx_valid && tx_ready;
    always_ff @(posedge clk) if (t_put) retry[nxt[TB-1:0]] <= tx;

    // answers from the peer
    logic        a_ack, a_nak;
    logic [11:0] a_seq;
    always_comb begin
        a_ack = 1'b0;
        a_nak = 1'b0;
        a_seq = ackd;
        for (int i = 0; i < 2; i++)
            if (d_ok[i] && (d_w[i][7:0] == 8'h00 || d_w[i][7:0] == 8'h10)) begin
                if ({d_w[i][19:16], d_w[i][31:24]} - ackd < nxt - ackd) begin     // only numbers that were sent count
                    a_ack = 1'b1;
                    a_nak = d_w[i][4];
                    a_seq = {d_w[i][19:16], d_w[i][31:24]};
                end
            end
    end
    logic [31:0] t_replay;
    logic [2:0]  tries;
    wire         progress   = a_ack && a_seq != ackd;
    wire         time_out   = t_replay >= REPLAY;
    wire         going_back = link && (a_nak || time_out);

    logic        busy;                                         // in the middle of a TLP
    logic [3:0]  beat;
    tlp_t        s;                                            // it
    logic [11:0] s_seq;
    logic [31:0] s_crc, s_crc_n;
    wire  [5:0]  s_n   = 6'd3 + 6'(s.four) + (s.data ? s.len : 6'd0);     // header and payload DWs
    wire  [5:0]  s_end = s_n + 6'd1;                                      // place of the LCRC
    logic [36:0][31:0] s_w;
    always_comb begin
        s_w = '0;
        for (int i = 0; i < 4; i++) s_w[i] = swap(s.h[i]);
        for (int i = 0; i < int'(MPS_DW); i++) if (i < 32'(s.len) && s.data) s_w[(s.four ? 4 : 3) + i] = s.d[i];
    end
    logic [127:0] t_beat;
    always_comb begin
        s_crc_n = beat == '0 ? crc32_seq(s_seq) : s_crc;
        t_beat  = '0;
        for (int i = 0; i < 4; i++) begin
            logic [5:0] k;
            k = {beat, 2'(i)};
            if (k == '0) t_beat[31:0] = stp(11'(s_n) + 11'd2, s_seq);
            else if (k < s_end) begin
                t_beat[32 * i +: 32] = s_w[k - 6'd1];
                s_crc_n = crc32_dw(s_crc_n, s_w[k - 6'd1]);
            end else if (k == s_end) t_beat[32 * i +: 32] = ~s_crc_n;
        end
    end
    wire         last = {beat, 2'd3} >= s_end;

    // DLLPs: credits first during initialization, then Ack / Nak, then credit updates
    logic [1:0]  fc_i;                                         // which class during initialization
    logic        d_send;
    logic [31:0] d_word;
    logic [1:0]  u;
    function automatic logic [31:0] fc_dllp(input logic [1:0] kind, input logic [1:0] c, input logic [7:0] hd, input logic [11:0] dd);
        return {dd[7:0], hd[1:0], 2'b00, dd[11:8], 2'b00, hd[7:2], {kind, c, 4'd0}};
    endfunction
    wire  [7:0]  i_h = fc_i[1] ? 8'd0 : al_h[fc_i[0]];          // completions: 0, unlimited
    wire  [11:0] i_d = fc_i[1] ? 12'd0 : al_d[fc_i[0]];
    always_comb begin
        d_send = 1'b0;
        d_word = '0;
        u      = want_fc[0] ? 2'd0 : 2'd1;
        case (ds)
            D_DOWN:  ;
            D_INIT1: begin d_send = 1'b1; d_word = fc_dllp(2'b01, fc_i, i_h, i_d); end
            D_INIT2: begin d_send = 1'b1; d_word = fc_dllp(2'b11, fc_i, i_h, i_d); end
            default:
                if (want_nak || want_ack) begin
                    d_send = 1'b1;
                    d_word = {nrs[7:0] - 8'd1, 4'd0, 4'((nrs - 12'd1) >> 8), 8'd0, want_nak ? 8'h10 : 8'h00};
                end else if (want_fc != '0) begin
                    d_send = 1'b1;
                    d_word = fc_dllp(2'b10, u, al_h[u[0]], al_d[u[0]]);
                end
        endcase
    end
    wire         d_go = d_send && !busy && phy_l0;
    wire         t_go = !d_go && !busy && phy_l0 && dl_up && cur != nxt && !going_back;

    always_ff @(posedge clk) begin
        s_crc <= s_crc_n;
        if (t_go) begin
            s     <= retry[cur[TB-1:0]];
            s_seq <= cur;
        end
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ds <= D_DOWN; phy_tx <= '0; phy_recover <= 1'b0; busy <= 1'b0; beat <= '0;
            nxt <= '0; ackd <= '1; cur <= '0; nrs <= '0; nak_sent <= 1'b0; want_ack <= 1'b0; want_nak <= 1'b0;
            qh <= '0; qt <= '0; qn <= '0; lim_h <= '0; lim_d <= '0; inf_h <= '0; inf_d <= '0; fc1 <= '0; fc2 <= '0;
            used_h <= '0; used_d <= '0; al_h <= {8'(NPH), 8'(PH)}; al_d <= {12'(8 * NPH), 12'(8 * PH)}; want_fc <= '0; t_fc <= '0; fc_i <= '0;
            t_replay <= '0; tries <= '0; n_bad <= '0; n_replay <= '0;
        end else begin
            n_bad <= n_bad + 32'(n_dbad) + 32'(e_v && (!e_good || !e_shape)) + 32'(frame_err);
            // the beat that goes out
            phy_tx <= d_go ? {64'd0, crc16_dllp(d_word), d_word, SDP} : busy ? t_beat : '0;
            phy_recover <= (phy_recover && phy_l0) || frame_err || (time_out && tries == 3'd3);

            // received TLPs
            if (q_put) qt <= qt + QB'(1);
            if (q_get) qh <= qh + QB'(1);
            qn <= qn + (QB+1)'(q_put) - (QB+1)'(q_get);
            if (d_go && ds == D_UP) begin
                if (want_nak || want_ack) begin want_nak <= 1'b0; want_ack <= 1'b0; end
                else want_fc[u[0]] <= 1'b0;
            end
            if (e_take) begin nrs <= nrs + 12'd1; nak_sent <= 1'b0; end
            if (e_take || e_dup) want_ack <= 1'b1;
            else if (e_v && link && !nak_sent) begin want_nak <= 1'b1; nak_sent <= 1'b1; end
            if (!phy_l0) nak_sent <= 1'b0;

            // credits we give back
            if (q_get && !rc[1]) begin
                al_h[rc[0]]    <= al_h[rc[0]] + 8'd1;
                al_d[rc[0]]    <= al_d[rc[0]] + ((12'(rx.len) + 12'd3) >> 2);
                want_fc[rc[0]] <= 1'b1;
            end
            t_fc <= t_fc + 32'd1;
            if (t_fc >= FCUPD) begin t_fc <= '0; want_fc <= 2'b11; end

            // credits we get
            for (int i = 0; i < 2; i++)
                if (d_ok[i] && d_w[i][7:6] != 2'b00 && d_w[i][5:4] != 2'd3 && d_w[i][3:0] == '0) begin
                    logic [1:0]  c;
                    logic [7:0]  hd;
                    logic [11:0] dd;
                    c  = d_w[i][5:4];
                    hd = {d_w[i][13:8], d_w[i][23:22]};
                    dd = {d_w[i][19:16], d_w[i][31:24]};
                    if (d_w[i][7:6] == 2'b10) begin            // UpdateFC
                        if (ds == D_UP) begin lim_h[c] <= hd; lim_d[c] <= dd; end
                        if (ds == D_INIT2) ds <= D_UP;
                    end else begin
                        if (ds == D_INIT1) begin
                            lim_h[c] <= hd; lim_d[c] <= dd; inf_h[c] <= hd == '0; inf_d[c] <= dd == '0;
                            fc1[c] <= 1'b1;
                        end
                        if (d_w[i][7:6] == 2'b11 && ds == D_INIT2) fc2[c] <= 1'b1;
                    end
                end

            // sending
            if (d_go && (ds == D_INIT1 || ds == D_INIT2)) fc_i <= fc_i == 2'd2 ? 2'd0 : fc_i + 2'd1;
            if (t_put) begin
                nxt        <= nxt + 12'd1;
                used_h[tc] <= used_h[tc] + 8'd1;
                used_d[tc] <= used_d[tc] + need_d;
            end
            if (t_go) begin busy <= 1'b1; beat <= '0; cur <= cur + 12'd1; end
            if (busy) begin
                beat <= beat + 4'd1;
                if (last) busy <= 1'b0;
            end
            if (a_ack) ackd <= a_seq;
            t_replay <= (progress || ackd + 12'd1 == nxt || !phy_l0 || going_back) ? '0 : t_replay + 32'd1;
            if (progress) tries <= '0;
            if (going_back) begin
                cur <= a_seq + 12'd1;
                if (a_seq + 12'd1 != nxt) n_replay <= n_replay + 32'd1;
                if (time_out) tries <= tries == 3'd3 ? 3'd0 : tries + 3'd1;
            end
            if (!phy_l0) begin                                 // recovery: what was cut off goes out again
                busy <= 1'b0;
                cur  <= a_seq + 12'd1;
            end

            case (ds)
                D_DOWN:  if (phy_up && phy_l0) ds <= D_INIT1;
                D_INIT1: if (&fc1) ds <= D_INIT2;
                D_INIT2: if ((&fc2) || e_take) ds <= D_UP;
                default: ;
            endcase
            if (!phy_up) begin                                 // the link is gone: start over
                ds <= D_DOWN; busy <= 1'b0; phy_recover <= 1'b0;
                nxt <= '0; ackd <= '1; cur <= '0; nrs <= '0; nak_sent <= 1'b0; want_ack <= 1'b0; want_nak <= 1'b0;
                qh <= '0; qt <= '0; qn <= '0; fc1 <= '0; fc2 <= '0; used_h <= '0; used_d <= '0;
                al_h <= {8'(NPH), 8'(PH)}; al_d <= {12'(8 * NPH), 12'(8 * PH)}; want_fc <= '0; t_replay <= '0; tries <= '0;
            end
        end
    end
    wire unused_ok = &{1'b0, e_h0, after_h[6:0], after_d[10:0]};
endmodule : pcie_dl
