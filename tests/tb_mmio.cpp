#include "BriansBonerMMIO.hpp"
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

    BriansBonerDriver drv(CallbackMmioBus{
        [&](uint8_t off, uint32_t val) { axi_write(&dut, off, val); },
        [&](uint8_t off) -> uint32_t { return axi_read(&dut, off); }
    });

    // Build 24 packed getfactors 2SAT implication edges (3 beats -> v1, v2, v3)
    std::vector<uint32_t> edges(24, 0);
    for (uint32_t i = 0; i < 24; ++i)
        edges[i] = BonerCore::pack_2sat_edge(uint8_t(10 + i), true, uint8_t(50 + i), false);
    // Beat 3 (v3 lanes 0..2): 256-var contradiction chain (var 240 -> var 180 -> var 2 & !var 2)
    edges[16] = BonerCore::pack_2sat_edge(240, true, 180, false);
    edges[17] = BonerCore::pack_2sat_edge(180, false, 2, true);
    edges[18] = BonerCore::pack_2sat_edge(240, true, 2, false);

    // Preload Core 0 IMEM to run IMP2_STEP_V8 zero-copy on v3 & report contradiction (x31) in x10
    auto* r = dut.rootp;
    r->boner_omnibus_mmio__DOT__u_cluster__DOT__gen_cluster_cores__BRA__0__KET____DOT__u_core__DOT__imem[0] = BonerCore::encode_beq(0, 0, 0);
    r->boner_omnibus_mmio__DOT__u_cluster__DOT__gen_cluster_cores__BRA__1__KET____DOT__u_core__DOT__imem[0] = BonerCore::encode_ebreak();
    r->boner_omnibus_mmio__DOT__u_cluster__DOT__gen_cluster_cores__BRA__2__KET____DOT__u_core__DOT__imem[0] = BonerCore::encode_ebreak();
    r->boner_omnibus_mmio__DOT__u_cluster__DOT__gen_cluster_cores__BRA__3__KET____DOT__u_core__DOT__imem[0] = BonerCore::encode_ebreak();
    r->boner_omnibus_mmio__DOT__u_cluster__DOT__gen_cluster_cores__BRA__0__KET____DOT__u_core__DOT__imem[1] = BonerCore::encode_imp2_step_v8(4, 3, 4);
    r->boner_omnibus_mmio__DOT__u_cluster__DOT__gen_cluster_cores__BRA__0__KET____DOT__u_core__DOT__imem[2] = BonerCore::encode_addi(10, 31, 100);
    r->boner_omnibus_mmio__DOT__u_cluster__DOT__gen_cluster_cores__BRA__0__KET____DOT__u_core__DOT__imem[3] = BonerCore::encode_ebreak();

    drv.release_reset();
    drv.upload_2sat_edges(0, edges);
    drv.start_dma_burst(0x0000, 24, 1, 0xF);
    for (int i = 0; i < 80 && !drv.dma_done(); ++i) tick(&dut);
    // Seed initial truth mask (var 240 = true) in v4 after reset release, then release Core 0
    r->boner_omnibus_mmio__DOT__u_cluster__DOT__gen_cluster_cores__BRA__0__KET____DOT__u_core__DOT__vregs[4][7] = (1U << (240 - 224));
    r->boner_omnibus_mmio__DOT__u_cluster__DOT__gen_cluster_cores__BRA__0__KET____DOT__u_core__DOT__imem[0] = BonerCore::encode_imp2_step_v8(4, 3, 4);
    for (int i = 0; i < 20 && !drv.all_cores_halted(); ++i) tick(&dut);

    assert(drv.dma_done() && drv.dma_edges_streamed() == 24);
    assert(drv.read_core_r10_lo(0) == 101); // 1 (contradiction) + 100 = 101
    std::cout << "[PASS] End-to-End Multi-Beat 256-Var getfactors DMA + Driver Benchmark | "
              << "Edges=" << drv.dma_edges_streamed() << " (v1..v3 broadcast) | Core0_x10="
              << drv.read_core_r10_lo(0) << "\n";
    return 0;
}
