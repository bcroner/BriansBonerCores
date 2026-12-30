#include "CoreSim.hpp"
#include "Vboner_omnibus_mmio.h"
#include "Vboner_omnibus_mmio___024root.h"
#include "verilated.h"
#include <cassert>
#include <iostream>
#include <vector>

using namespace bbc;

static void tick(Vboner_omnibus_mmio* dut) {
    dut->aclk = 0; dut->eval();
    dut->aclk = 1; dut->eval();
}

static void axi_write(Vboner_omnibus_mmio* dut, uint8_t addr, uint32_t data) {
    dut->s_axi_awaddr = addr; dut->s_axi_awvalid = 1;
    dut->s_axi_wdata = data; dut->s_axi_wstrb = 0xF; dut->s_axi_wvalid = 1;
    dut->s_axi_bready = 1;
    tick(dut);
    dut->s_axi_awvalid = 0; dut->s_axi_wvalid = 0;
    while (!dut->s_axi_bvalid) tick(dut);
    tick(dut);
    dut->s_axi_bready = 0;
}

static uint32_t axi_read(Vboner_omnibus_mmio* dut, uint8_t addr) {
    dut->s_axi_araddr = addr; dut->s_axi_arvalid = 1; dut->s_axi_rready = 1;
    tick(dut);
    dut->s_axi_arvalid = 0;
    while (!dut->s_axi_rvalid) tick(dut);
    uint32_t val = dut->s_axi_rdata;
    tick(dut);
    dut->s_axi_rready = 0;
    return val;
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Vboner_omnibus_mmio dut;
    dut.aclk = 0; dut.aresetn = 0;
    dut.s_axi_awvalid = 0; dut.s_axi_wvalid = 0; dut.s_axi_bready = 0;
    dut.s_axi_arvalid = 0; dut.s_axi_rready = 0;
    tick(&dut); dut.aresetn = 1; tick(&dut);

    // Load Core 0 with x10 = 42, Cores 1..3 with EBREAK while held in soft reset
    auto* r = dut.rootp;
    r->boner_omnibus_mmio__DOT__u_cluster__DOT__gen_cluster_cores__BRA__0__KET____DOT__u_core__DOT__imem[0] = BonerCore::encode_addi(10, 0, 42);
    r->boner_omnibus_mmio__DOT__u_cluster__DOT__gen_cluster_cores__BRA__0__KET____DOT__u_core__DOT__imem[1] = BonerCore::encode_ebreak();
    r->boner_omnibus_mmio__DOT__u_cluster__DOT__gen_cluster_cores__BRA__1__KET____DOT__u_core__DOT__imem[0] = BonerCore::encode_ebreak();
    r->boner_omnibus_mmio__DOT__u_cluster__DOT__gen_cluster_cores__BRA__2__KET____DOT__u_core__DOT__imem[0] = BonerCore::encode_ebreak();
    r->boner_omnibus_mmio__DOT__u_cluster__DOT__gen_cluster_cores__BRA__3__KET____DOT__u_core__DOT__imem[0] = BonerCore::encode_ebreak();

    // Release soft_rst_n first so u_cluster L1 snoop logic is active
    axi_write(&dut, 0x00, 0x00000001);
    axi_write(&dut, 0x30, 0x00000018);
    axi_write(&dut, 0x34, 0xCAFEBABE);
    axi_write(&dut, 0x38, 0x12345678);
    axi_write(&dut, 0x3C, 0x00000001);
    tick(&dut);

    // Poll STATUS until all 4 cores halt
    uint32_t st = 0;
    for (int i = 0; i < 50; ++i) {
        st = axi_read(&dut, 0x04);
        if ((st & 0xF) == 0xF) break;
    }

    uint32_t c0_r10 = axi_read(&dut, 0x10);
    uint32_t snp_lo = axi_read(&dut, 0x08);
    assert((st & 0x1F) == 0x1F); // All 4 cores halted + snoop_sticky set
    assert(c0_r10 == 42 && snp_lo == 0x18);

    // Stream 8 packed getfactors 2SAT edges into DMA SRAM via AXI4-Lite (0x60/0x64) & trigger DMA burst to v6
    axi_write(&dut, 0x60, 0);
    for (uint32_t i = 0; i < 8; ++i) {
        axi_write(&dut, 0x64, BonerCore::pack_2sat_edge(uint8_t(2 + i), true, uint8_t(10 + i), false));
    }
    axi_write(&dut, 0x50, 0x0000);           // DMA_BASE_ADDR = 0
    axi_write(&dut, 0x54, (6u << 16) | 8u);  // vreg_base = v6, edge_count = 8
    axi_write(&dut, 0x58, 0x00000001);       // DMA_CTRL = start
    uint32_t dma_st = 0;
    for (int i = 0; i < 50; ++i) {
        dma_st = axi_read(&dut, 0x5C);
        if (dma_st & 0x2) break;
    }
    uint32_t lane0 = axi_read(&dut, 0x70);
    assert((dma_st & 0x2) && ((dma_st >> 16) == 8));
    assert(lane0 == BonerCore::pack_2sat_edge(2, true, 10, false));
    assert(r->boner_omnibus_mmio__DOT__u_cluster__DOT__gen_cluster_cores__BRA__0__KET____DOT__u_core__DOT__vregs[6][0] == lane0);

    std::cout << "[PASS] BriansOmnibus AXI4-Lite MMIO Wrapper | STATUS=0x" << std::hex << st
              << " | Core0_x10=" << std::dec << c0_r10 << " | SnoopAddr=0x" << std::hex << snp_lo << std::dec << "\n";
    return 0;
}
