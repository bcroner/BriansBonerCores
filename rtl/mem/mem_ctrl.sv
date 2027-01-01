// Memory controller for one HBM pseudo-channel.
//
// Takes 64-byte line reads and writes from an L3 slice and turns them into
// DRAM commands that keep the device's timing rules. Reads are answered by tag,
// in the order their data comes back, which need not be the order they were
// asked in; requests to the same line keep their order.
//
//   Queue      QD requests. Oldest-first among row hits, then the oldest
//              request that needs its bank opened or closed (FR-FCFS). Once the
//              oldest request has waited STARVE cycles, only it is served
//   Pages      left open until another row, or a refresh, needs the bank
//   Refresh    all banks, every tREFI on average; put off for up to 8 intervals
//              while there is work, never longer (the JEDEC limit is 9)
//   Address    line address = {row, bank, column, bank group}: lines in sequence
//              go round the four bank groups, whose column commands can follow
//              each other most closely. The bank is hashed with the low row bits,
//              so that rows that follow each other do not land in one bank
//
// The defaults are HBM3-class timings at a 1.2 GHz controller clock (9.6 Gb/s
// pins, 38.4 GB/s per pseudo-channel). Set them from the datasheet of the
// stack that is used. Not here: the PHY and its training (phy_ready says it is
// done), and ECC, which HBM3 also does inside the DRAM.
module mem_ctrl
    import mem_pkg::*;
#(
    parameter int unsigned CAW    = 22,        // line address width: 256 MB per pseudo-channel
    parameter int unsigned TW     = 1,
    parameter int unsigned QD     = 16,        // power of 2
    parameter int unsigned STARVE = 512,
    parameter int unsigned tRCD   = 17,
    parameter int unsigned tRP    = 17,
    parameter int unsigned tRAS   = 34,
    parameter int unsigned tRL    = 20,        // read latency: only for the read-to-write gap
    parameter int unsigned tWL    = 8,
    parameter int unsigned tWR    = 18,        // end of write data to precharge
    parameter int unsigned tRTP   = 5,
    parameter int unsigned tWTR   = 8,         // end of write data to a read
    parameter int unsigned tCCDS  = 2,         // between column commands
    parameter int unsigned tCCDL  = 4,         // in the same bank group
    parameter int unsigned tRRD   = 3,
    parameter int unsigned tFAW   = 16,
    parameter int unsigned tRFC   = 420,
    parameter int unsigned tREFI  = 4680
)(
    input  logic            clk,
    input  logic            rst_n,
    input  logic            phy_ready,
    // from the L3 slice
    input  logic            req_valid,
    output logic            req_ready,
    input  logic            req_we,
    input  logic [CAW-1:0]  req_addr,
    input  logic [511:0]    req_wdata,
    input  logic [63:0]     req_wmask,
    input  logic [TW-1:0]   req_tag,
    output logic            rsp_valid,
    output logic [TW-1:0]   rsp_tag,
    output logic [511:0]    rsp_rdata,
    // to the PHY; read data comes back in command order, 2 beats per line
    output dram_cmd_t       cmd,
    input  logic            rd_valid,
    input  logic [255:0]    rd_data
);
    localparam int unsigned QB = $clog2(QD);
    localparam int unsigned RB = CAW - BKB - COB;
    localparam int unsigned NB = 1 << BKB;
    localparam int unsigned CB = 10;           // bank timers
    localparam int unsigned BL = 2;            // data cycles per line

    // ---------------- queue ----------------
    logic [QD-1:0]          val, sent, we;     // sent: its RD or WR is out, write data still to go
    logic [QD-1:0][RB-1:0]  row;
    logic [QD-1:0][BKB-1:0] bank;
    logic [QD-1:0][COB-1:0] col;
    logic [QD-1:0][TW-1:0]  tag;
    logic [QD-1:0][QD-1:0]  older;             // older[i][j]: j came before i and has not been sent
    logic [511:0]           data [QD];
    logic [63:0]            mask [QD];

    logic [QB-1:0] slot;
    always_comb begin
        slot = '0;
        for (int i = int'(QD) - 1; i >= 0; i--) if (!val[i]) slot = QB'(i);
    end
    assign req_ready = !(&val);
    wire               put   = req_valid && req_ready;
    wire  [RB-1:0]     a_row = req_addr[CAW-1 -: RB];
    wire  [BKB-1:0]    a_bank = {req_addr[COB+2 +: BKB-2], req_addr[1:0]} ^ a_row[BKB-1:0];

    // ---------------- DRAM state ----------------
    logic [NB-1:0]          open;
    logic [NB-1:0][RB-1:0]  orow;
    logic [NB-1:0][CB-1:0]  t_act, t_col, t_pre;   // cycles until the bank may be activated, accessed, precharged
    logic [3:0][3:0]        t_grp;                 // the same for a bank group's column commands
    logic [5:0]             t_rd, t_wr, t_rrd;     // and for any read, write, activate
    logic [tFAW-2:0]        acts;                  // activates in the last tFAW - 1 cycles
    logic [2:0]             n_acts;
    always_comb begin
        n_acts = '0;
        for (int i = 0; i < int'(tFAW) - 1; i++) n_acts = n_acts + 3'(acts[i] && n_acts != 3'd4);
    end

    // ---------------- refresh ----------------
    typedef enum logic [1:0] { R_WAIT, R_RUN, R_CLOSE, R_REF } rst_e;
    rst_e        rs;
    logic [15:0] t_refi, t_rfc;
    logic [3:0]  owed;                         // refreshes due
    logic [15:0] wait_n;                       // cycles since a request was last sent, with one waiting
    wire         idle   = val == '0;
    wire         run    = rs == R_RUN;

    // ---------------- choice ----------------
    logic [QD-1:0] pend, blocked, oldest, hit, col_ok, act_ok, pre_ok, want_open, c_can, a_can, p_can, c_pick, a_pick, p_pick;
    logic          starved;
    logic [NB-1:0] hits;                       // banks whose open row some waiting request wants
    function automatic logic [QD-1:0] first(input logic [QD-1:0] can, input logic [QD-1:0][QD-1:0] old);
        for (int i = 0; i < int'(QD); i++) first[i] = can[i] && (can & old[i]) == '0;
    endfunction
    always_comb begin
        starved = 32'(wait_n) >= STARVE;
        pend    = val & ~sent;
        hits    = '0;
        for (int i = 0; i < int'(QD); i++) begin
            blocked[i] = 1'b0;                 // an older request to the same line
            for (int j = 0; j < int'(QD); j++)
                if (pend[j] && older[i][j] && row[j] == row[i] && bank[j] == bank[i] && col[j] == col[i]) blocked[i] = 1'b1;
            oldest[i] = pend[i] && (pend & older[i]) == '0;
            hit[i]    = open[bank[i]] && orow[bank[i]] == row[i];
            if (pend[i] && hit[i]) hits[bank[i]] = 1'b1;
        end
        for (int i = 0; i < int'(QD); i++) begin
            col_ok[i]    = t_col[bank[i]] == '0 && t_grp[bank[i][1:0]] == '0 && (we[i] ? t_wr == '0 : t_rd == '0);
            act_ok[i]    = t_act[bank[i]] == '0 && t_rrd == '0 && n_acts < 3'd4;
            pre_ok[i]    = t_pre[bank[i]] == '0;
            want_open[i] = pend[i] && run && (!starved || oldest[i]);
            c_can[i]     = want_open[i] && hit[i] && !blocked[i] && col_ok[i];
            a_can[i]     = want_open[i] && !open[bank[i]];
            p_can[i]     = want_open[i] && open[bank[i]] && !hit[i] && (!hits[bank[i]] || starved);
        end
        c_pick = first(c_can, older);
        a_pick = first(a_can & act_ok, older);
        p_pick = first(p_can & pre_ok, older);
    end
    wire do_col = c_pick != '0;
    wire do_act = a_pick != '0;
    wire do_pre = !do_act && p_pick != '0;
    logic [QB-1:0] ci, ri;
    always_comb begin
        ci = '0;
        ri = '0;
        for (int i = 0; i < int'(QD); i++) begin
            if (c_pick[i]) ci = ci | QB'(i);
            if (do_act ? a_pick[i] : p_pick[i]) ri = ri | QB'(i);
        end
    end
    wire do_prea = rs == R_CLOSE && open != '0 && all_pre;
    wire do_ref  = rs == R_CLOSE && open == '0 && all_act;
    logic all_pre, all_act;
    always_comb begin
        all_pre = 1'b1;
        all_act = 1'b1;
        for (int b = 0; b < int'(NB); b++) begin
            if (open[b] && t_pre[b] != '0) all_pre = 1'b0;
            if (t_act[b] != '0) all_act = 1'b0;
        end
    end

    // ---------------- write data: WL cycles after the command ----------------
    logic [tWL-1:0]         wp_v;
    logic [tWL-1:0][QB-1:0] wp_i;
    logic                   w_hi;
    logic [QB-1:0]          w_i;
    wire                    w_lo = wp_v[tWL-1];
    wire  [QB-1:0]          w_s  = w_hi ? w_i : wp_i[tWL-1];
    row_cmd_e       c_rcmd;
    col_cmd_e       c_ccmd;
    logic [BKB-1:0] c_rbank, c_cbank;
    logic [RB-1:0]  c_row;
    logic [COB-1:0] c_col;
    logic           c_wvalid;
    logic [31:0]    c_wmask;
    logic [255:0]   c_wdata;
    assign cmd = '{rcmd: c_rcmd, rbank: c_rbank, row: RWB'(c_row), ccmd: c_ccmd, cbank: c_cbank, col: c_col,
                   wvalid: c_wvalid, wmask: c_wmask, wdata: c_wdata};
    // commands leave through registers; so does the data, one cycle behind its place in the pipe
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            c_rcmd <= ROW_NOP; c_ccmd <= COL_NOP; c_wvalid <= 1'b0;
            wp_v <= '0; w_hi <= 1'b0;
        end else begin
            c_rcmd     <= do_act ? ROW_ACT : do_pre ? ROW_PRE : do_prea ? ROW_PREA : do_ref ? ROW_REF : ROW_NOP;
            c_ccmd     <= !do_col ? COL_NOP : we[ci] ? COL_WR : COL_RD;
            c_wvalid   <= w_lo || w_hi;
            wp_v       <= tWL'({wp_v, do_col && we[ci]});
            w_hi       <= w_lo;
        end
    end
    always_ff @(posedge clk) begin
        c_rbank   <= bank[ri];
        c_row     <= row[ri];
        c_cbank   <= bank[ci];
        c_col     <= col[ci];
        c_wdata   <= w_hi ? data[w_s][511:256] : data[w_s][255:0];
        c_wmask   <= w_hi ? mask[w_s][63:32]   : mask[w_s][31:0];
        wp_i[0]   <= ci;
        for (int i = 1; i < int'(tWL); i++) wp_i[i] <= wp_i[i-1];
        if (w_lo) w_i <= wp_i[tWL-1];
    end

    // ---------------- read data: tags wait in command order ----------------
    localparam int unsigned RFB = 5;           // more than the reads that fit in RL + the PHY's delay
    logic [TW-1:0]    rf [1 << RFB];
    logic [RFB-1:0]   rf_h, rf_t;
    logic             r_hi;
    logic [255:0]     r_lo;
    wire              do_rd   = do_col && !we[ci];
    wire              rf_full = rf_t + RFB'(1) == rf_h;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rf_h <= '0; rf_t <= '0; r_hi <= 1'b0; rsp_valid <= 1'b0;
        end else begin
            if (do_rd) rf_t <= rf_t + RFB'(1);
            if (rd_valid) r_hi <= !r_hi;
            if (rd_valid && r_hi) rf_h <= rf_h + RFB'(1);
            rsp_valid <= rd_valid && r_hi;
        end
    end
    always_ff @(posedge clk) begin
        if (do_rd) rf[rf_t] <= tag[ci];
        if (rd_valid && !r_hi) r_lo <= rd_data;
        rsp_tag   <= rf[rf_h];
        rsp_rdata <= {rd_data, r_lo};
    end

    // ---------------- queue and timers ----------------
    function automatic logic [CB-1:0] max_dec(input logic [CB-1:0] t, input int unsigned n, input logic set);
        max_dec = t == '0 ? '0 : t - 1'b1;
        if (set && CB'(n - 1) > max_dec) max_dec = CB'(n - 1);
    endfunction
    always_ff @(posedge clk) if (put) begin
        row[slot]  <= a_row;
        bank[slot] <= a_bank;
        col[slot]  <= req_addr[2 +: COB];
        tag[slot]  <= req_tag;
        we[slot]   <= req_we;
        data[slot] <= req_wdata;
        mask[slot] <= req_wmask;
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            val <= '0; sent <= '0; older <= '0;
            open <= '0; orow <= '0; t_act <= '0; t_col <= '0; t_pre <= '0;
            t_grp <= '0; t_rd <= '0; t_wr <= '0; t_rrd <= '0; acts <= '0;
            rs <= R_WAIT; t_refi <= '0; t_rfc <= '0; owed <= 4'd1; wait_n <= '0;
        end else begin
            // queue
            if (put) begin
                val[slot]   <= 1'b1;
                sent[slot]  <= 1'b0;
                older[slot] <= pend;
                for (int i = 0; i < int'(QD); i++) if (i != int'(slot)) older[i][slot] <= 1'b0;
            end
            if (do_col) begin
                sent[ci] <= 1'b1;
                if (!we[ci]) val[ci] <= 1'b0;
            end
            if (w_hi) val[w_i] <= 1'b0;
            wait_n <= (do_col && (c_pick & oldest) != '0) || pend == '0 ? '0 : wait_n + 16'(!starved);

            // timers: the number of cycles until the command is allowed
            for (int b = 0; b < int'(NB); b++) begin
                t_act[b] <= max_dec(t_act[b], tRP, (do_pre && bank[ri] == BKB'(b)) || (do_prea && open[b]));
                t_col[b] <= max_dec(t_col[b], tRCD, do_act && bank[ri] == BKB'(b));
                t_pre[b] <= max_dec(t_pre[b], do_act && bank[ri] == BKB'(b) ? tRAS : (we[ci] ? tWL + BL + tWR : tRTP),
                                    (do_act && bank[ri] == BKB'(b)) || (do_col && bank[ci] == BKB'(b)));
            end
            for (int g = 0; g < 4; g++)
                t_grp[g] <= do_col && bank[ci][1:0] == 2'(g) ? 4'(tCCDL - 1) : t_grp[g] - 4'(t_grp[g] != '0);
            // a read holds writes off until its data is off the bus and the bus has turned
            t_wr  <= do_col ? 6'(we[ci] ? tCCDS - 1 : tRL + BL + 1 - tWL) : t_wr - 6'(t_wr != '0);
            t_rd  <= do_col ? 6'(we[ci] ? tWL + BL + tWTR - 1 : tCCDS - 1) : rf_full && t_rd == '0 ? 6'd1 : t_rd - 6'(t_rd != '0);
            t_rrd <= do_act ? 6'(tRRD - 1) : t_rrd - 6'(t_rrd != '0);
            acts  <= {acts[tFAW-3:0], do_act};

            // pages
            if (do_act)  begin open[bank[ri]] <= 1'b1; orow[bank[ri]] <= row[ri]; end
            if (do_pre)  open[bank[ri]] <= 1'b0;
            if (do_prea) open <= '0;

            // refresh
            t_refi <= 32'(t_refi) == tREFI - 1 ? '0 : t_refi + 16'd1;
            owed   <= owed + 4'(32'(t_refi) == tREFI - 1) - 4'(do_ref);
            case (rs)
                R_WAIT:  if (phy_ready) rs <= R_CLOSE;
                R_RUN:   if (owed >= 4'd8 || (owed != '0 && idle)) rs <= R_CLOSE;
                R_CLOSE: if (do_ref) begin rs <= R_REF; t_rfc <= 16'(tRFC - 1); end
                default: begin
                    t_rfc <= t_rfc - 16'd1;
                    if (t_rfc == 16'd1) rs <= R_RUN;
                end
            endcase
        end
    end
endmodule : mem_ctrl
