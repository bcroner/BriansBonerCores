#include "BriansBonerMMIO.hpp"
#include "CoreSim.hpp"
#include <cassert>
#include <iostream>
#include <unordered_map>
#include <vector>

using namespace bbc;

int main() {
    std::unordered_map<uint8_t, uint32_t> regs;
    std::vector<uint32_t> sram(256, 0);
    uint8_t widx = 0;

    CallbackMmioBus bus{
        [&](uint8_t off, uint32_t val) {
            regs[off] = val;
            if (off == 0x60) widx = uint8_t(val);
            if (off == 0x64) sram[widx++] = val;
            if (off == 0x58 && (val & 1U))
                regs[0x5C] = (uint32_t(regs[0x54] & 0xFFFFU) << 16) | 0x2U;
        },
        [&](uint8_t off) -> uint32_t { return regs[off]; }
    };

    BriansBonerDriver drv(bus);
    drv.release_reset(0x3);
    assert(regs[0x00] == 0x301U);

    std::vector<uint32_t> edges = {
        BonerCore::pack_2sat_edge(2, true, 10, false),
        BonerCore::pack_2sat_edge(3, false, 11, true)
    };
    drv.upload_2sat_edges(0, edges);
    drv.start_dma_burst(0x0000, 2, 6, 0xF);
    assert(drv.dma_done() && drv.dma_edges_streamed() == 2 && sram[0] == edges[0] && sram[1] == edges[1]);
    std::cout << "[PASS] BriansBonerMMIO.hpp Firmware Driver | Typed AXI4-Lite + Zero-Copy DMA Helpers Verified!\n";
    return 0;
}
