// BriansRISCV M-Class core: superscalar out-of-order RV64GC (IMAFDC) + Zicsr + Zifencei, M/S/U modes, Sv39.
//
//   fetch (TAGE + RAS) -> fetch buffer -> decode + rename + dispatch
//     -> issue queue -> NUM_ALU ALU pipes / multiply-divide unit
//        / load unit (L1D, L2; CPU die)
//     -> reorder buffer -> in-order retirement (stores, CSRs, traps; loads not done yet)
module riscv_mclass_top
    import riscv_mclass_pkg::*;
#(
    parameter logic [63:0] RAM_BASE  = 64'h8000_0000,
    parameter logic [63:0] RAM_BYTES = 64'h0080_0000,
    parameter bit          EXT_A     = 1'b1,
    parameter bit          OOO_LOADS = 1'b0,      // loads run out of order (load_unit.sv): needs an L2
    parameter int unsigned SNOOP_K   = 1,
    parameter int unsigned INV_K     = 1
)(
    input  logic                    clk,
    input  logic                    rst_n,
    input  logic [XLEN-1:0]         hart_id_i,

    // Instruction ports: DECODE_WIDTH + 1 words starting at imem_addr_o (word
    // aligned), and one word at imem2_addr_o (the upper half of a 32-bit
    // instruction that crosses a page)
    // (an instruction cache says which words are present, see fetch_10wide)
    output logic [XLEN-1:0]         imem_addr_o,
    output logic                    imem_en_o,       // imem_addr_o is translated and allowed
    input  logic [31:0]             imem_rdata_i   [DECODE_WIDTH+1],
    input  logic                    imem_ready_i,
    input  logic [$clog2(DECODE_WIDTH+2)-1:0] imem_words_i,
    output logic [XLEN-1:0]         imem2_addr_o,
    input  logic [31:0]             imem2_rdata_i,
    output logic                    imem2_req_o,     // needed, translated and allowed
    input  logic                    imem2_ready_i,

    // Data port (to the L1 data cache)
    output logic                    dreq_o,
    output logic                    dwe_o,
    output logic [XLEN-1:0]         daddr_o,
    output logic [1:0]              dsize_o,
    output logic [XLEN-1:0]         dwdata_o,
    output logic [7:0]              dwmask_o,       // not 0: a write of these bytes of a doubleword, in their lanes
    output logic                    damo_o,
    output logic [4:0]              damo_f5_o,
    input  logic                    dready_i,
    input  logic                    dheld_i,        // the L1D holds the line of daddr_o
    input  logic [XLEN-1:0]         drdata_i,
    // Loads that run out of order: L1D lookups, lines from the L2, and the die's writes
    output logic [1:0][63:0]        l1_pa_o,
    input  logic [1:0]              l1_hit_i,
    input  logic [1:0][63:0]        l1_data_i,
    output logic                    sb2_req_o,      // a second store per cycle, straight to the L2
    output logic [63:0]             sb2_addr_o,
    output logic [63:0]             sb2_data_o,
    output logic [7:0]              sb2_mask_o,
    input  logic                    sb2_gnt_i,
    output logic                    own_req_o,      // a line that a store will write
    output logic [63:0]             own_addr_o,
    output logic                    e_req_o,
    output logic [63:0]             e_addr_o,
    input  logic                    e_take_i,
    input  logic                    e_nack_i,
    input  logic [63:0]             e_nack_addr_i,
    input  logic [1:0]              ans_v_i,
    input  logic [1:0]              ans_ok_i,
    input  logic [1:0][63:0]        ans_addr_i,
    input  logic [1:0][511:0]       ans_line_i,
    input  logic [SNOOP_K-1:0]       snoop_valid_i,
    input  logic [SNOOP_K-1:0][63:0] snoop_addr_i,
    input  logic [SNOOP_K-1:0][7:0]  snoop_wmask_i,
    input  logic [INV_K-1:0]         inval_valid_i,
    input  logic [INV_K-1:0][63:0]   inval_addr_i,
    input  logic                    irq_msip_i,
    input  logic                    irq_mtip_i,
    input  logic                    irq_meip_i,
    input  logic                    irq_seip_i,
    input  logic [63:0]             mtime_i,

    // Telemetry
    output logic                    core_stall_o,    // fetch buffer full but not accepted
    output logic [DECODE_WIDTH-1:0] commit_valid_o,
    output logic                    branch_flush_o,
    output logic [XLEN-1:0]         recover_pc_o,
    output logic [63:0]             minstret_o
);

    localparam int unsigned NRD = 2 * NUM_ALU + 2;
    localparam int unsigned NWR = NUM_ALU + 4;

    logic flush;
    logic [XLEN-1:0] redirect_pc;

    // privilege and translation state (from the CSR file in the ROB)
    logic [1:0]  priv, mpp;
    logic        sfence, mprv, sum, mxr;
    logic [63:0] satp;
    wire unused_xlat = &{1'b0, sfence, first_is32, satp[59:0]};

    // Sv39 TLB: port a translates fetch, port b the ROB head
    logic [XLEN-1:0] fetch_va, fetch_pa, fetch_va2, fetch_pa2;
    logic            fetch_ok, fetch_ok2, first_is32, ia_hit, ic_hit, ib_hit, t_fill, t_flush;
    logic [43:0]     ia_ppn, ic_ppn, ib_ppn, t_fill_ppn;
    logic [7:0]      ia_perm, ic_perm, ib_perm, t_fill_perm;
    logic [63:0]     ib_va, t_fill_va;
    logic [1:0]      t_fill_lvl;
    logic            fb_iwalk;

    // loads that run out of order
    logic [3:0][63:0] ldu_va;
    logic [3:0]       ldu_req, ldu_hit;
    logic [1:0]       ld_v, ld_wr;
    logic [3:0][43:0] ldu_ppn;
    logic [3:0][7:0]  ldu_perm;
    // the store buffer, and the ROB head's own accesses
    localparam int unsigned CNB = $clog2(DECODE_WIDTH + 1);
    logic [DECODE_WIDTH-1:0] st_rdy;
    logic [CNB-1:0]   st_ret, ld_ret, st_fp_k;
    logic             st_fp, sb_empty, sb_req;
    logic [63:0]      st_fp_data, sb_addr, sb_data;
    logic [7:0]       sb_mask;
    logic             h_req, h_we, h_amo;
    logic [63:0]      h_addr, h_wdata;
    logic [1:0]       h_size;
    logic [1:0][ROB_IDX_BITS-1:0]     ld_rob;
    logic [1:0][LQ_BITS-1:0]          ld_lq;
    logic [1:0][PHYS_REG_BITS-1:0]    ld_prd;
    logic [1:0][XLEN-1:0]             ld_data;
    logic [LQ_ENTRIES-1:0]            lq_stale, lq_free;
    logic [LQ_ENTRIES-1:0][XLEN-1:0]  lq_value;
    logic                             sq_ok, hd_take, st_pop;
    logic [ROB_IDX_BITS-1:0]          hd_rob;

    tlb_sv39 u_tlb (
        .clk        (clk),
        .rst_n      (rst_n),
        .flush_i    (t_flush),
        .a_va_i     (fetch_va),
        .a_hit_o    (ia_hit),
        .a_ppn_o    (ia_ppn),
        .a_perm_o   (ia_perm),
        .c_va_i     (fetch_va2),
        .c_hit_o    (ic_hit),
        .c_ppn_o    (ic_ppn),
        .c_perm_o   (ic_perm),
        .b_va_i     (ib_va),
        .b_hit_o    (ib_hit),
        .b_ppn_o    (ib_ppn),
        .b_perm_o   (ib_perm),
        .l_req_i    (ldu_req),
        .l_va_i     (ldu_va),
        .l_hit_o    (ldu_hit),
        .l_ppn_o    (ldu_ppn),
        .l_perm_o   (ldu_perm),
        .fill_i     (t_fill),
        .fill_va_i  (t_fill_va),
        .fill_lvl_i (t_fill_lvl),
        .fill_ppn_i (t_fill_ppn),
        .fill_perm_i(t_fill_perm)
    );

    // fetch translation: on in S and U when satp.MODE is Sv39 (MPRV does not apply)
    logic [127:0]     pmp_cfg;
    logic [16*54-1:0] pmp_addr;
    logic             pmp_one_ok, pmp_two_ok, pmp_all_ok, fetch_one;
    logic [12:0]      fetch_len;

    // Each 16-bit parcel is translated and PMP-checked on its own: the parcel
    // at pc, and the one at pc + 2 (in the next page when pc ends a page).
    always_comb begin
        logic xl, xpage;
        xl        = (satp[63:60] == 4'd8) && (priv != 2'd3);
        xpage     = fetch_va[11:1] == 11'h7FF;
        fetch_pa  = xl ? {8'd0, ia_ppn, fetch_va[11:0]} : fetch_va;
        fetch_pa2 = (xl && xpage) ? {8'd0, ic_ppn, fetch_va2[11:0]} : fetch_pa + 64'd2;
        fetch_len = (13'd4096 - {1'b0, fetch_pa[11:0]} < 13'(4 * DECODE_WIDTH))
                    ? 13'd4096 - {1'b0, fetch_pa[11:0]} : 13'(4 * DECODE_WIDTH);
    end

    always_comb begin
        logic xl, xpage;
        xl        = (satp[63:60] == 4'd8) && (priv != 2'd3);
        xpage     = fetch_va[11:1] == 11'h7FF;
        fetch_ok  = pmp_one_ok &&
                    (!xl || (fetch_va[63:39] == {25{fetch_va[38]}} && ia_hit &&
                             pte_allows(ia_perm, ACC_FETCH, priv, sum, mxr)));
        fetch_ok2 = pmp_two_ok &&
                    (!xl || !xpage || (fetch_va2[63:39] == {25{fetch_va2[38]}} && ic_hit &&
                                       pte_allows(ic_perm, ACC_FETCH, priv, sum, mxr)));
        fetch_one = !pmp_all_ok;   // the bundle straddles a PMP region: fetch one at a time
    end

    pmp_check u_pmp_two (
        .cfg_i (pmp_cfg),
        .addr_i(pmp_addr),
        .pa_i  (fetch_pa2),
        .len_i (13'd2),
        .priv_i(priv),
        .acc_i (ACC_FETCH),
        .ok_o  (pmp_two_ok)
    );

    pmp_check u_pmp_one (
        .cfg_i (pmp_cfg),
        .addr_i(pmp_addr),
        .pa_i  (fetch_pa),
        .len_i (13'd2),
        .priv_i(priv),
        .acc_i (ACC_FETCH),
        .ok_o  (pmp_one_ok)
    );

    pmp_check u_pmp_all (
        .cfg_i (pmp_cfg),
        .addr_i(pmp_addr),
        .pa_i  (fetch_pa),
        .len_i (fetch_len),
        .priv_i(priv),
        .acc_i (ACC_FETCH),
        .ok_o  (pmp_all_ok)
    );

    // ---------------- translation of loads and stores before they reach the ROB head ----------------
    logic [1:0]  ls_ep;
    logic        ls_xl;
    assign ls_ep = (mprv && priv == 2'd3) ? mpp : priv;
    assign ls_xl = (satp[63:60] == 4'd8) && (ls_ep != 2'd3);

    logic imem2_need;
    assign imem_en_o   = fetch_ok;
    assign imem2_req_o = fetch_ok && fetch_ok2 && imem2_need;

    // fetch
    logic [DECODE_WIDTH-1:0] fb_valid, fb_pred_taken, fb_isc;
    logic [15:0]             fb_craw [DECODE_WIDTH];
    logic [XLEN-1:0]         fb_iwalk_va;
    logic [XLEN-1:0]         fb_pc [DECODE_WIDTH];
    logic [31:0]             fb_inst [DECODE_WIDTH];
    logic [XLEN-1:0]         fb_pred_npc [DECODE_WIDTH];
    logic [XLEN-1:0]         bp_pc;
    logic                    bp_taken, bp_spec_valid, bp_spec_taken;

    // decode / rename
    decoded_uop_t             dec_uops [DECODE_WIDTH];
    logic                     accept;
    logic [DECODE_WIDTH-1:0]  disp_valid, disp_iq;
    decoded_uop_t             disp_uop [DECODE_WIDTH];
    logic [PHYS_REG_BITS-1:0] disp_prs1 [DECODE_WIDTH];
    logic [PHYS_REG_BITS-1:0] disp_prs2 [DECODE_WIDTH];
    logic [PHYS_REG_BITS-1:0] disp_prd [DECODE_WIDTH];
    logic [PHYS_REG_BITS-1:0] disp_old_prd [DECODE_WIDTH];
    logic [ROB_IDX_BITS-1:0]  disp_rob [DECODE_WIDTH];
    logic [ROB_IDX_BITS:0]    rob_space;
    logic [$clog2(IQ_ENTRIES+1)-1:0] iq_space;

    // issue
    logic [NUM_ALU-1:0]       alu_valid;
    decoded_uop_t             alu_uop [NUM_ALU];
    logic [PHYS_REG_BITS-1:0] alu_prs1 [NUM_ALU];
    logic [PHYS_REG_BITS-1:0] alu_prs2 [NUM_ALU];
    logic [PHYS_REG_BITS-1:0] alu_prd [NUM_ALU];
    logic [ROB_IDX_BITS-1:0]  alu_rob [NUM_ALU];
    logic [XLEN-1:0]          alu_a [NUM_ALU];
    logic [XLEN-1:0]          alu_b [NUM_ALU];
    alu_wb_t                  alu_wb [NUM_ALU];
    logic                     mdu_valid, mdu_ready;
    decoded_uop_t             mdu_uop;
    logic [PHYS_REG_BITS-1:0] mdu_prs1, mdu_prs2, mdu_prd;
    logic [ROB_IDX_BITS-1:0]  mdu_rob;
    logic [XLEN-1:0]          mdu_a, mdu_b;
    logic                     mdu_wb_valid;
    logic [PHYS_REG_BITS-1:0] mdu_wb_prd;
    logic [ROB_IDX_BITS-1:0]  mdu_wb_rob;
    logic [XLEN-1:0]          mdu_wb_data;

    // register file ports
    logic [PHYS_REG_BITS-1:0] rf_raddr [NRD];
    logic [XLEN-1:0]          rf_rdata [NRD];
    logic [NWR-1:0]           rf_we;
    logic [PHYS_REG_BITS-1:0] rf_waddr [NWR];
    logic [XLEN-1:0]          rf_wdata [NWR];

    // retirement
    logic [DECODE_WIDTH-1:0]  cm_valid, cm_has_rd, cm_br_valid, cm_br_taken;
    logic [4:0]               cm_rd [DECODE_WIDTH];
    logic [PHYS_REG_BITS-1:0] cm_prd [DECODE_WIDTH];
    logic [PHYS_REG_BITS-1:0] cm_old_prd [DECODE_WIDTH];
    logic [XLEN-1:0]          cm_br_pc [DECODE_WIDTH];
    logic                     cm_wb_valid;
    logic [PHYS_REG_BITS-1:0] cm_wb_prd;
    logic [XLEN-1:0]          cm_wb_data;

    assign core_stall_o   = (|fb_valid) && !accept;
    assign commit_valid_o = cm_valid;
    assign branch_flush_o = flush;
    assign recover_pc_o   = redirect_pc;

    fetch_10wide u_fetch (
        .clk            (clk),
        .rst_n          (rst_n),
        .flush_i        (flush),
        .redirect_pc_i  (redirect_pc),
        .accept_i       (accept),
        .fetch_va_o     (fetch_va),
        .fetch_va2_o    (fetch_va2),
        .fetch_pa_i     (fetch_pa),
        .fetch_pa2_i    (fetch_pa2),
        .fetch_ok_i     (fetch_ok),
        .fetch_ok2_i    (fetch_ok2),
        .fetch_one_i    (fetch_one),
        .imem_addr_o    (imem_addr_o),
        .imem_rdata_i   (imem_rdata_i),
        .imem_ready_i   (imem_ready_i),
        .imem_words_i   (imem_words_i),
        .imem2_addr_o   (imem2_addr_o),
        .imem2_rdata_i  (imem2_rdata_i),
        .imem2_req_o    (imem2_need),
        .imem2_ready_i  (imem2_ready_i),
        .first_is32_o   (first_is32),
        .bp_pc_o        (bp_pc),
        .bp_taken_i     (bp_taken),
        .bp_spec_valid_o(bp_spec_valid),
        .bp_spec_taken_o(bp_spec_taken),
        .fb_valid_o     (fb_valid),
        .fb_pc_o        (fb_pc),
        .fb_inst_o      (fb_inst),
        .fb_pred_taken_o(fb_pred_taken),
        .fb_isc_o       (fb_isc),
        .fb_craw_o      (fb_craw),
        .fb_iwalk_o     (fb_iwalk),
        .fb_iwalk_va_o  (fb_iwalk_va),
        .fb_pred_npc_o  (fb_pred_npc)
    );

    tage_predictor u_tage (
        .clk        (clk),
        .rst_n      (rst_n),
        .pred_pc    (bp_pc),
        .pred_taken (bp_taken),
        .spec_valid (bp_spec_valid),
        .spec_taken (bp_spec_taken),
        .cm_valid   (cm_br_valid),
        .cm_pc      (cm_br_pc),
        .cm_taken   (cm_br_taken),
        .flush_i    (flush)
    );

    decode_10wide #(.EXT_A(EXT_A)) u_decode (
        .fetch_valid_i  (fb_valid),
        .fetch_pc_i     (fb_pc),
        .fetch_inst_i   (fb_inst),
        .fetch_pred_tk_i(fb_pred_taken),
        .fetch_pred_tg_i(fb_pred_npc),
        .fetch_isc_i    (fb_isc),
        .fetch_craw_i   (fb_craw),
        .fetch_iwalk_i  (fb_iwalk),
        .fetch_iwalk_va_i(fb_iwalk_va),
        .uops_o         (dec_uops)
    );

    rename_10wide u_rename (
        .clk             (clk),
        .rst_n           (rst_n),
        .flush_i         (flush),
        .uops_i          (dec_uops),
        .rob_space_i     (sq_ok ? rob_space : '0),
        .iq_space_i      (iq_space),
        .commit_valid_i  (cm_valid),
        .commit_has_rd_i (cm_has_rd),
        .commit_rd_i     (cm_rd),
        .commit_prd_i    (cm_prd),
        .commit_old_prd_i(cm_old_prd),
        .accept_o        (accept),
        .disp_valid_o    (disp_valid),
        .disp_iq_o       (disp_iq),
        .disp_uop_o      (disp_uop),
        .disp_prs1_o     (disp_prs1),
        .disp_prs2_o     (disp_prs2),
        .disp_prd_o      (disp_prd),
        .disp_old_prd_o  (disp_old_prd)
    );

    issue_queue u_iq (
        .clk           (clk),
        .rst_n         (rst_n),
        .flush_i       (flush),
        .disp_valid_i  (disp_valid),
        .disp_iq_i     (disp_iq),
        .disp_uop_i    (disp_uop),
        .disp_prs1_i   (disp_prs1),
        .disp_prs2_i   (disp_prs2),
        .disp_prd_i    (disp_prd),
        .disp_rob_i    (disp_rob),
        .iq_space_o    (iq_space),
        .mdu_wb_valid_i(mdu_wb_valid),
        .mdu_wb_prd_i  (mdu_wb_prd),
        .cm_wb_valid_i (cm_wb_valid),
        .cm_wb_prd_i   (cm_wb_prd),
        .ld_wb_valid_i (ld_wr),
        .ld_wb_prd_i   (ld_prd),
        .alu_valid_o   (alu_valid),
        .alu_uop_o     (alu_uop),
        .alu_prs1_o    (alu_prs1),
        .alu_prs2_o    (alu_prs2),
        .alu_prd_o     (alu_prd),
        .alu_rob_o     (alu_rob),
        .mdu_ready_i   (mdu_ready),
        .mdu_valid_o   (mdu_valid),
        .mdu_uop_o     (mdu_uop),
        .mdu_prs1_o    (mdu_prs1),
        .mdu_prs2_o    (mdu_prs2),
        .mdu_prd_o     (mdu_prd),
        .mdu_rob_o     (mdu_rob)
    );

    always_comb begin
        for (int a = 0; a < NUM_ALU; a++) begin
            rf_raddr[2*a]     = alu_prs1[a];
            rf_raddr[2*a + 1] = alu_prs2[a];
            alu_a[a]          = rf_rdata[2*a];
            alu_b[a]          = rf_rdata[2*a + 1];
            rf_we[a]          = alu_wb[a].valid && alu_wb[a].wr_reg;
            rf_waddr[a]       = alu_wb[a].prd;
            rf_wdata[a]       = alu_wb[a].result;
        end
        rf_raddr[2*NUM_ALU]     = mdu_prs1;
        rf_raddr[2*NUM_ALU + 1] = mdu_prs2;
        mdu_a                   = rf_rdata[2*NUM_ALU];
        mdu_b                   = rf_rdata[2*NUM_ALU + 1];
        rf_we[NUM_ALU]          = mdu_wb_valid;
        rf_waddr[NUM_ALU]       = mdu_wb_prd;
        rf_wdata[NUM_ALU]       = mdu_wb_data;
        rf_we[NUM_ALU + 1]      = cm_wb_valid;
        rf_waddr[NUM_ALU + 1]   = cm_wb_prd;
        rf_wdata[NUM_ALU + 1]   = cm_wb_data;
        for (int n = 0; n < 2; n++) begin
            rf_we[NUM_ALU + 2 + n]    = ld_wr[n];
            rf_waddr[NUM_ALU + 2 + n] = ld_prd[n];
            rf_wdata[NUM_ALU + 2 + n] = ld_data[n];
        end
    end

    phys_regfile #(.NREAD(NRD), .NWRITE(NWR)) u_prf (
        .clk    (clk),
        .rst_n  (rst_n),
        .raddr_i(rf_raddr),
        .rdata_o(rf_rdata),
        .we_i   (rf_we),
        .waddr_i(rf_waddr),
        .wdata_i(rf_wdata)
    );

    exec_21pipe_engine u_exec (
        .clk           (clk),
        .rst_n         (rst_n),
        .flush_i       (flush),
        .alu_valid_i   (alu_valid),
        .alu_uop_i     (alu_uop),
        .alu_prd_i     (alu_prd),
        .alu_rob_i     (alu_rob),
        .alu_a_i       (alu_a),
        .alu_b_i       (alu_b),
        .alu_wb_o      (alu_wb),
        .mdu_valid_i   (mdu_valid),
        .mdu_uop_i     (mdu_uop),
        .mdu_prd_i     (mdu_prd),
        .mdu_rob_i     (mdu_rob),
        .mdu_a_i       (mdu_a),
        .mdu_b_i       (mdu_b),
        .mdu_ready_o   (mdu_ready),
        .mdu_wb_valid_o(mdu_wb_valid),
        .mdu_wb_prd_o  (mdu_wb_prd),
        .mdu_wb_rob_o  (mdu_wb_rob),
        .mdu_wb_data_o (mdu_wb_data)
    );

    generate
        if (OOO_LOADS) begin : gen_loads
            load_unit #(.RAM_BASE(RAM_BASE), .RAM_BYTES(RAM_BYTES), .SNOOP_K(SNOOP_K), .INV_K(INV_K)) u_loads (
                .clk(clk), .rst_n(rst_n), .flush_i(flush),
                .disp_valid_i(disp_valid), .disp_uop_i(disp_uop), .disp_rob_i(disp_rob), .sq_ok_o(sq_ok),
                .agu_valid_i(alu_valid), .agu_uop_i(alu_uop), .agu_rob_i(alu_rob), .agu_prd_i(alu_prd),
                .agu_wb_i(alu_wb),
                .ld_v_o(ld_v), .ld_wr_o(ld_wr), .ld_rob_o(ld_rob), .ld_lq_o(ld_lq), .ld_prd_o(ld_prd),
                .ld_data_o(ld_data), .stale_o(lq_stale), .value_o(lq_value),
                .hd_take_i(hd_take), .hd_rob_i(hd_rob), .free_i(lq_free), .st_pop_i(st_pop),
                .st_rdy_o(st_rdy), .st_ret_i(st_ret), .ld_ret_i(ld_ret), .st_fp_i(st_fp), .st_fp_k_i(st_fp_k), .st_fp_data_i(st_fp_data),
                .sb_empty_o(sb_empty), .sb_req_o(sb_req), .sb_addr_o(sb_addr), .sb_data_o(sb_data), .sb_mask_o(sb_mask),
                .sb_gnt_i(sb_req && dready_i), .sb2_req_o(sb2_req_o), .sb2_addr_o(sb2_addr_o), .sb2_data_o(sb2_data_o),
                .sb2_mask_o(sb2_mask_o), .sb2_gnt_i(sb2_gnt_i), .own_req_o(own_req_o), .own_addr_o(own_addr_o),
                .xl_i(ls_xl), .ep_i(ls_ep), .sum_i(sum), .mxr_i(mxr), .tlb_fill_i(t_fill),
                .tlb_req_o(ldu_req), .tlb_va_o(ldu_va), .tlb_hit_i(ldu_hit), .tlb_ppn_i(ldu_ppn), .tlb_perm_i(ldu_perm),
                .pmp_cfg_i(pmp_cfg), .pmp_addr_i(pmp_addr),
                .l1_pa_o(l1_pa_o), .l1_hit_i(l1_hit_i), .l1_data_i(l1_data_i),
                .e_req_o(e_req_o), .e_addr_o(e_addr_o), .e_take_i(e_take_i), .e_nack_i(e_nack_i),
                .e_nack_addr_i(e_nack_addr_i), .ans_v_i(ans_v_i), .ans_ok_i(ans_ok_i), .ans_addr_i(ans_addr_i),
                .ans_line_i(ans_line_i),
                .snoop_valid_i(snoop_valid_i), .snoop_addr_i(snoop_addr_i), .snoop_wmask_i(snoop_wmask_i),
                .inval_valid_i(inval_valid_i), .inval_addr_i(inval_addr_i), .sb_held_i(dheld_i)
            );
        end else begin : gen_no_loads
            assign {sq_ok, ld_v, ld_wr, ld_rob, ld_lq, ld_prd, ld_data} = {1'b1, {($bits(ld_v) + $bits(ld_wr) +
                    $bits(ld_rob) + $bits(ld_lq) + $bits(ld_prd) + $bits(ld_data)){1'b0}}};
            assign {st_rdy, sb_req, sb_addr, sb_data, sb_mask} = '0;
            assign sb_empty = 1'b1;
            assign lq_stale = '0;
            assign lq_value = '0;
            assign ldu_req  = '0;
            assign ldu_va   = '0;
            assign l1_pa_o  = '0;
            assign e_req_o  = 1'b0;
            assign own_req_o  = 1'b0;
            assign {sb2_req_o, sb2_addr_o, sb2_data_o, sb2_mask_o} = '0;
            assign own_addr_o = '0;
            assign e_addr_o = '0;
            wire unused_ld = &{1'b0, sb2_gnt_i, ls_xl, ls_ep, sum, mxr, st_ret, ld_ret, st_fp, st_fp_k, st_fp_data, ldu_hit, ldu_ppn, ldu_perm, lq_free, hd_take, hd_rob, st_pop,
                               l1_hit_i, l1_data_i, e_take_i, e_nack_i, e_nack_addr_i, ans_v_i, ans_ok_i, ans_addr_i,
                               ans_line_i, dheld_i, snoop_valid_i, snoop_addr_i, snoop_wmask_i, inval_valid_i, inval_addr_i};
        end
    endgenerate

    // The data port belongs to the store buffer until that is empty; only then does
    // the ROB head ask for it.
    assign dreq_o   = sb_req || h_req;
    assign dwe_o    = sb_req || h_we;
    assign daddr_o  = sb_req ? sb_addr : h_addr;
    assign dsize_o  = sb_req ? 2'd3    : h_size;
    assign dwdata_o = sb_req ? sb_data : h_wdata;
    assign dwmask_o = sb_req ? sb_mask : 8'd0;
    assign damo_o   = !sb_req && h_amo;

    rob_640 #(.RAM_BASE(RAM_BASE), .RAM_BYTES(RAM_BYTES), .EXT_A(EXT_A), .STBUF(OOO_LOADS)) u_rob (
        .clk           (clk),
        .rst_n         (rst_n),
        .hart_id_i     (hart_id_i),
        .disp_valid_i  (disp_valid),
        .disp_uop_i    (disp_uop),
        .disp_prd_i    (disp_prd),
        .disp_old_prd_i(disp_old_prd),
        .disp_rob_idx_o(disp_rob),
        .rob_space_o   (rob_space),
        .alu_wb_i      (alu_wb),
        .mdu_wb_valid_i(mdu_wb_valid),
        .mdu_wb_rob_i  (mdu_wb_rob),
        .mdu_wb_data_i (mdu_wb_data),
        .ld_v_i        (ld_v),
        .ld_rob_i      (ld_rob),
        .ld_lq_i       (ld_lq),
        .lq_stale_i    (lq_stale),
        .lq_value_i    (lq_value),
        .hd_take_o     (hd_take),
        .hd_rob_o      (hd_rob),
        .lq_free_o     (lq_free),
        .st_pop_o      (st_pop),
        .st_rdy_i      (st_rdy),
        .sb_empty_i    (sb_empty),
        .st_ret_o      (st_ret),
        .ld_ret_o      (ld_ret),
        .st_fp_o       (st_fp),
        .st_fp_k_o     (st_fp_k),
        .st_fp_data_o  (st_fp_data),
        .cm_valid_o    (cm_valid),
        .cm_has_rd_o   (cm_has_rd),
        .cm_rd_o       (cm_rd),
        .cm_prd_o      (cm_prd),
        .cm_old_prd_o  (cm_old_prd),
        .cm_br_valid_o (cm_br_valid),
        .cm_br_pc_o    (cm_br_pc),
        .cm_br_taken_o (cm_br_taken),
        .cm_wb_valid_o (cm_wb_valid),
        .cm_wb_prd_o   (cm_wb_prd),
        .cm_wb_data_o  (cm_wb_data),
        .flush_o       (flush),
        .redirect_pc_o (redirect_pc),
        .dreq_o        (h_req),
        .dwe_o         (h_we),
        .daddr_o       (h_addr),
        .dsize_o       (h_size),
        .dwdata_o      (h_wdata),
        .damo_o        (h_amo),
        .damo_f5_o     (damo_f5_o),
        .dready_i      (dready_i && !sb_req),
        .drdata_i      (drdata_i),
        .irq_msip_i    (irq_msip_i),
        .irq_mtip_i    (irq_mtip_i),
        .irq_meip_i    (irq_meip_i),
        .irq_seip_i    (irq_seip_i),
        .mtime_i       (mtime_i),
        .priv_o        (priv),
        .sfence_o      (sfence),
        .satp_o        (satp),
        .mprv_o        (mprv),
        .mpp_o         (mpp),
        .sum_o         (sum),
        .mxr_o         (mxr),
        .tlb_va_o      (ib_va),
        .tlb_hit_i     (ib_hit),
        .tlb_ppn_i     (ib_ppn),
        .tlb_perm_i    (ib_perm),
        .tlb_fill_o    (t_fill),
        .tlb_fill_va_o (t_fill_va),
        .tlb_fill_lvl_o(t_fill_lvl),
        .tlb_fill_ppn_o(t_fill_ppn),
        .tlb_fill_perm_o(t_fill_perm),
        .tlb_flush_o   (t_flush),
        .pmp_cfg_o     (pmp_cfg),
        .pmp_addr_o    (pmp_addr),
        .minstret_o    (minstret_o)
    );

endmodule : riscv_mclass_top
