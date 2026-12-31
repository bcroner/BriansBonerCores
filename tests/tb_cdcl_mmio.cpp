#include "BriansBonerMMIO.hpp"
#include "Vboner_omnibus_mmio.h"
#include "verilated.h"
#include <array>
#include <cassert>
#include <cstdio>

static void tick(Vboner_omnibus_mmio* top) {
    top->aclk = 0;
    top->eval();
    top->aclk = 1;
    top->eval();
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    auto* top = new Vboner_omnibus_mmio;

    top->aresetn       = 0;
    top->s_axi_awvalid = 0;
    top->s_axi_wvalid  = 0;
    top->s_axi_bready  = 1;
    top->s_axi_arvalid = 0;
    top->s_axi_rready  = 1;
    for (int i = 0; i < 4; ++i) tick(top);
    top->aresetn = 1;
    tick(top);

    bbc::CallbackMmioBus bus{
        .wr_fn = [top](uint8_t off, uint32_t val) {
            top->s_axi_awaddr  = off;
            top->s_axi_awvalid = 1;
            top->s_axi_wdata   = val;
            top->s_axi_wstrb   = 0xF;
            top->s_axi_wvalid  = 1;
            tick(top);
            top->s_axi_awvalid = 0;
            top->s_axi_wvalid  = 0;
            tick(top);
        },
        .rd_fn = [top](uint8_t off) -> uint32_t {
            top->s_axi_araddr  = off;
            top->s_axi_arvalid = 1;
            tick(top);
            top->s_axi_arvalid = 0;
            uint32_t r = top->s_axi_rdata;
            tick(top);
            return r;
        }
    };

    bbc::BriansBonerDriver drv(bus);
    drv.release_reset();
    for (int i = 0; i < 4; ++i) tick(top);

    // 1. SAT after hardware backjump over AXI-Lite MMIO (0x80..0x9C)
    std::array<uint32_t, 2> sat_edges = {
        drv.pack_edge12(2, true,  3, true),
        drv.pack_edge12(2, true,  3, false)
    };
    drv.cdcl_upload_edges(0, sat_edges);
    drv.cdcl_start(3, 1, 0);

    int guard = 0;
    while (!drv.cdcl_sat() && !drv.cdcl_unsat() && guard++ < 500) {
        tick(top);
    }
    assert(drv.cdcl_sat());
    assert(!drv.cdcl_unsat());
    assert(drv.cdcl_conflicts() >= 1);
    assert(!drv.cdcl_overflow());
    assert(!drv.cdcl_value(2));          // the only way out of the conflict on 3
    std::printf("[PASS] AXI-Lite CDCL SAT: conflicts=%u decisions=%u\n",
                drv.cdcl_conflicts(), drv.cdcl_decisions());

    drv.cdcl_stop();
    for (int i = 0; i < 4; ++i) tick(top);

    // 2. UNSAT exhaustion over AXI-Lite MMIO
    std::array<uint32_t, 4> unsat_edges = {
        drv.pack_edge12(2, true,  3, true),
        drv.pack_edge12(2, true,  3, false),
        drv.pack_edge12(2, false, 3, true),
        drv.pack_edge12(2, false, 3, false)
    };
    drv.cdcl_upload_edges(0, unsat_edges);
    drv.cdcl_start(3, 1, 0);

    guard = 0;
    while (!drv.cdcl_sat() && !drv.cdcl_unsat() && guard++ < 500) {
        tick(top);
    }
    assert(drv.cdcl_unsat());
    assert(!drv.cdcl_sat());
    assert(drv.cdcl_conflicts() == 2);
    std::printf("[PASS] AXI-Lite CDCL UNSAT: conflicts=%u decisions=%u\n",
                drv.cdcl_conflicts(), drv.cdcl_decisions());

    // 3. more decision levels than the 64 this block used to have
    drv.cdcl_stop();
    for (int i = 0; i < 4; ++i) tick(top);
    std::array<uint32_t, 16> wide{};
    wide[0] = drv.pack_edge12(300, true, 2, false);      // 300 must be false, since 2 is tried true first
    wide[1] = drv.pack_edge12(299, true, 2, true);
    drv.cdcl_upload_edges(0, wide);
    drv.cdcl_start(300, 1, 0);
    guard = 0;
    while (!drv.cdcl_sat() && !drv.cdcl_unsat() && !drv.cdcl_overflow() && guard++ < 20000) tick(top);
    assert(drv.cdcl_sat() && !drv.cdcl_overflow());
    assert(drv.cdcl_value(2) && drv.cdcl_value(299) && !drv.cdcl_value(300));
    std::printf("[PASS] AXI-Lite CDCL, 299 decision levels and the model read back\n");

    delete top;
    return 0;
}
