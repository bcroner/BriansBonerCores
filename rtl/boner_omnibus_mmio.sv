`timescale 1ns / 1ps

module boner_omnibus_mmio (
    input  logic        aclk,
    input  logic        aresetn,
    // AXI4-Lite Write Address Channel
    input  logic [7:0]  s_axi_awaddr,
    input  logic        s_axi_awvalid,
    output logic        s_axi_awready,
    // AXI4-Lite Write Data Channel
    input  logic [31:0] s_axi_wdata,
    input  logic [3:0]  s_axi_wstrb,
    input  logic        s_axi_wvalid,
    output logic        s_axi_wready,
    // AXI4-Lite Write Response Channel
    output logic [1:0]  s_axi_bresp,
    output logic        s_axi_bvalid,
    input  logic        s_axi_bready,
    // AXI4-Lite Read Address Channel
    input  logic [7:0]  s_axi_araddr,
    input  logic        s_axi_arvalid,
    output logic        s_axi_arready,
    // AXI4-Lite Read Data Channel
    output logic [31:0] s_axi_rdata,
    output logic [1:0]  s_axi_rresp,
    output logic        s_axi_rvalid,
    input  logic        s_axi_rready
);

    wire _unused_wstrb = &{1'b0, s_axi_wstrb};

    logic        soft_rst_n;
    logic [3:0]  irq_reg;
    logic        snoop_sticky;
    logic [63:0] last_snoop_addr;
    logic [31:0] host_l1_addr_lo, host_l1_wdata_lo, host_l1_wdata_hi;
    logic        host_l1_we_pulse;

    logic [3:0]  l1_req_valid, l1_req_we, l1_req_grant, core_halted;
    logic [63:0] l1_req_addr [0:3], l1_req_wdata [0:3], core_r10 [0:3];
    logic [63:0] l1_rdata, snoop_addr;
    logic        snoop_valid;

    always_comb begin
        l1_req_valid = {3'b000, host_l1_we_pulse};
        l1_req_we    = {3'b000, host_l1_we_pulse};
        for (int i = 0; i < 4; i++) begin
            l1_req_addr[i]  = 64'd0;
            l1_req_wdata[i] = 64'd0;
        end
        l1_req_addr[0]  = {32'd0, host_l1_addr_lo};
        l1_req_wdata[0] = {host_l1_wdata_hi, host_l1_wdata_lo};
    end

    boner_cluster #(.NUM_CORES(4)) u_cluster (
        .clk          (aclk),
        .rst_n        (aresetn & soft_rst_n),
        .irq_sched    (irq_reg),
        .l1_req_valid (l1_req_valid),
        .l1_req_we    (l1_req_we),
        .l1_req_addr  (l1_req_addr),
        .l1_req_wdata (l1_req_wdata),
        .l1_req_grant (l1_req_grant),
        .l1_rdata     (l1_rdata),
        .snoop_valid  (snoop_valid),
        .snoop_addr   (snoop_addr),
        .core_r10     (core_r10),
        .core_halted  (core_halted)
    );

    wire aw_fire = s_axi_awvalid && s_axi_wvalid && !s_axi_bvalid;
    assign s_axi_awready = aw_fire;
    assign s_axi_wready  = aw_fire;
    assign s_axi_bresp   = 2'b00;

    always_ff @(posedge aclk or negedge aresetn) begin
        if (!aresetn) begin
            soft_rst_n <= 1'b0; irq_reg <= 4'b0; snoop_sticky <= 1'b0;
            last_snoop_addr <= 64'd0; host_l1_addr_lo <= 32'd0;
            host_l1_wdata_lo <= 32'd0; host_l1_wdata_hi <= 32'd0;
            host_l1_we_pulse <= 1'b0; s_axi_bvalid <= 1'b0;
        end else begin
            host_l1_we_pulse <= 1'b0;
            if (snoop_valid) begin snoop_sticky <= 1'b1; last_snoop_addr <= snoop_addr; end
            if (s_axi_bvalid && s_axi_bready) s_axi_bvalid <= 1'b0;
            if (aw_fire) begin
                s_axi_bvalid <= 1'b1;
                case (s_axi_awaddr)
                    8'h00: begin soft_rst_n <= s_axi_wdata[0]; irq_reg <= s_axi_wdata[11:8]; end
                    8'h04: if (s_axi_wdata[4]) snoop_sticky <= 1'b0;
                    8'h30: host_l1_addr_lo  <= s_axi_wdata;
                    8'h34: host_l1_wdata_lo <= s_axi_wdata;
                    8'h38: host_l1_wdata_hi <= s_axi_wdata;
                    8'h3C: host_l1_we_pulse <= s_axi_wdata[0];
                    default: ;
                endcase
            end
        end
    end

    wire ar_fire = s_axi_arvalid && !s_axi_rvalid;
    assign s_axi_arready = ar_fire;
    assign s_axi_rresp   = 2'b00;
    always_ff @(posedge aclk or negedge aresetn) begin
        if (!aresetn) begin s_axi_rvalid <= 1'b0; s_axi_rdata <= 32'd0; end
        else begin
            if (s_axi_rvalid && s_axi_rready) s_axi_rvalid <= 1'b0;
            if (ar_fire) begin
                s_axi_rvalid <= 1'b1;
                case (s_axi_araddr)
                    8'h00: s_axi_rdata <= {20'd0, irq_reg, 7'd0, soft_rst_n};
                    8'h04: s_axi_rdata <= {20'd0, l1_req_grant, 3'd0, snoop_sticky, core_halted};
                    8'h08: s_axi_rdata <= last_snoop_addr[31:0];
                    8'h0C: s_axi_rdata <= last_snoop_addr[63:32];
                    8'h10: s_axi_rdata <= core_r10[0][31:0];
                    8'h14: s_axi_rdata <= core_r10[0][63:32];
                    8'h18: s_axi_rdata <= core_r10[1][31:0];
                    8'h20: s_axi_rdata <= core_r10[2][31:0];
                    8'h28: s_axi_rdata <= core_r10[3][31:0];
                    8'h40: s_axi_rdata <= l1_rdata[31:0];
                    8'h44: s_axi_rdata <= l1_rdata[63:32];
                    default: s_axi_rdata <= 32'hDEAD_BEEF;
                endcase
            end
        end
    end
endmodule
