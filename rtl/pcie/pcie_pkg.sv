// PCI Express formats (Base Specification, 8 GT/s and faster framing), as the
// root port in this directory uses them.
//
// A link of four lanes carries one double word (DW) per symbol time, one symbol
// per lane. Streams here are DWs whose first byte on the wire is bits [7:0];
// a beat is four DWs (four symbol times), 16 bytes.
package pcie_pkg;
    localparam int unsigned MPS_DW = 32;                       // largest payload: 128 bytes

    typedef struct packed {
        logic                    four;                         // 4 DW header
        logic                    data;                         // has a payload
        logic [5:0]              len;                          // payload DWs, at most MPS_DW
        logic [3:0][31:0]        h;                            // header DWs as the specification draws them: fmt in [31:29] of h[0]
        logic [MPS_DW-1:0][31:0] d;                            // payload: byte 0 is d[0][7:0]
    } tlp_t;

    typedef enum logic [1:0] { FC_P = 2'd0, FC_NP = 2'd1, FC_CPL = 2'd2 } fc_e;

    // {fmt, type}
    localparam logic [7:0] T_MRD32 = 8'h00, T_MRD64 = 8'h20, T_MWR32 = 8'h40, T_MWR64 = 8'h60;
    localparam logic [7:0] T_CFGRD0 = 8'h04, T_CFGWR0 = 8'h44, T_CPL = 8'h0A, T_CPLD = 8'h4A;

    function automatic logic [31:0] swap(input logic [31:0] w);
        return {w[7:0], w[15:8], w[23:16], w[31:24]};
    endfunction
    /* verilator lint_off UNUSEDSIGNAL */                      // fields the checks do not need
    function automatic fc_e fc_class(input logic [7:0] ft);
        if (ft[4:1] == 4'b0101) return FC_CPL;                  // Cpl, CplD (and the locked ones)
        if ((ft[4:0] == 5'd0 && ft[6]) || ft[4:3] == 2'b10) return FC_P;    // memory writes, messages
        return FC_NP;
    endfunction

    /* verilator lint_on UNUSEDSIGNAL */

    // LCRC: CRC-32 of the sequence number and the TLP, bytes in wire order
    function automatic logic [31:0] crc32_dw(input logic [31:0] c0, input logic [31:0] d);
        logic [31:0] c;
        c = c0;
        for (int i = 0; i < 32; i++) c = {1'b0, c[31:1]} ^ ((c[0] ^ d[i]) ? 32'hEDB8_8320 : 32'h0);
        return c;
    endfunction
    function automatic logic [31:0] crc32_seq(input logic [11:0] seq);
        logic [31:0] c;
        logic [15:0] d;
        c = '1;
        d = {seq[7:0], 4'd0, seq[11:8]};
        for (int i = 0; i < 16; i++) c = {1'b0, c[31:1]} ^ ((c[0] ^ d[i]) ? 32'hEDB8_8320 : 32'h0);
        return c;
    endfunction
    // DLLP CRC-16, polynomial 0x100B
    function automatic logic [15:0] crc16_dllp(input logic [31:0] d);
        logic [15:0] c;
        c = '1;
        for (int i = 0; i < 32; i++) c = {1'b0, c[15:1]} ^ ((c[0] ^ d[i]) ? 16'hD008 : 16'h0);
        return ~c;
    endfunction

    // framing tokens
    function automatic logic [3:0] stp_crc(input logic [10:0] l);
        return { l[8] ^ l[7] ^ l[5] ^ l[3] ^ l[2] ^ l[1] ^ l[0],
                 l[9] ^ l[8] ^ l[6] ^ l[4] ^ l[3] ^ l[2] ^ l[1],
                 l[10] ^ l[9] ^ l[7] ^ l[5] ^ l[4] ^ l[3] ^ l[2],
                 l[10] ^ l[7] ^ l[6] ^ l[4] ^ l[2] ^ l[1] ^ l[0] };
    endfunction
    function automatic logic [31:0] stp(input logic [10:0] len, input logic [11:0] seq);     // len counts token and LCRC
        logic [3:0] c;
        c = stp_crc(len);
        return { seq[7:0], c, seq[11:8], ^{len, c}, len[10:4], len[3:0], 4'hF };
    endfunction
    /* verilator lint_off UNUSEDSIGNAL */
    function automatic logic stp_ok(input logic [31:0] w);
        logic [10:0] l;
        l = {w[14:8], w[7:4]};
        return w[3:0] == 4'hF && w[23:20] == stp_crc(l) && w[15] == ^{l, w[23:20]};
    endfunction
    /* verilator lint_on UNUSEDSIGNAL */
    localparam logic [15:0] SDP = 16'hACF0;
endpackage : pcie_pkg
