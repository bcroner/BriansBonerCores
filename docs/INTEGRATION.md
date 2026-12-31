# `BriansChip` / `BriansOmnibus` SoC Integration Guide

This guide specifies how to integrate **`BriansBonerCores`** (`boner_omnibus_mmio` for single-cluster AXI4-Lite control and `boner_soc_256` for 256-core `chops = 8` multi-cluster scaling) into `BriansChip` and `BriansOmnibus`.

## 1. RTL Hierarchy & Instantiation

### Option A: Single-Cluster AXI4-Lite Peripheral (`boner_omnibus_mmio`)
Instantiate `boner_omnibus_mmio` as an AXI4-Lite slave on `BriansOmnibus` (recommended base address `0x4001_0000`, 256-byte aperture):

```systemverilog
boner_omnibus_mmio u_bbc_mmio (
    .aclk          (omnibus_clk),
    .aresetn       (omnibus_rst_n),
    .s_axi_awaddr  (m_axi_awaddr[7:0]),
    .s_axi_awvalid (m_axi_awvalid),
    .s_axi_awready (m_axi_awready),
    .s_axi_wdata   (m_axi_wdata),
    .s_axi_wstrb   (m_axi_wstrb),
    .s_axi_wvalid  (m_axi_wvalid),
    .s_axi_wready  (m_axi_wready),
    .s_axi_bresp   (m_axi_bresp),
    .s_axi_bvalid  (m_axi_bvalid),
    .s_axi_bready  (m_axi_bready),
    .s_axi_araddr  (m_axi_araddr[7:0]),
    .s_axi_arvalid (m_axi_arvalid),
    .s_axi_arready (m_axi_arready),
    .s_axi_rdata   (m_axi_rdata),
    .s_axi_rresp   (m_axi_rresp),
    .s_axi_rvalid  (m_axi_rvalid),
    .s_axi_rready  (m_axi_rready)
);
```

### Option B: 256-Core Multi-Cluster Array (`boner_soc_256`, 64 Clusters × 4 Cores)
For full `chops = 8` (256-way) `getfactors` partitioning across `BriansChip`, instantiate `boner_soc_256` and connect `noc_snoop_*` to the `BriansOmnibus` coherence ring and `any_sat_found` / `sat_winner_core` to the host interrupt controller:

```systemverilog
boner_soc_256 #(.NUM_CLUSTERS(64)) u_bbc_256 (
    .clk                  (omnibus_clk),
    .rst_n                (omnibus_rst_n),
    .irq_sched_all        (sched_irq_vec_256),
    .dma_vreg_we          (bbc_dma_we),
    .dma_cluster_mask     (64'hFFFF_FFFF_FFFF_FFFF), // Broadcast to all 64 clusters
    .dma_core_mask        (4'b1111),                  // Broadcast to all 4 cores/cluster
    .dma_vreg_idx         (bbc_dma_vreg_idx),
    .dma_vreg_data        (bbc_dma_vreg_data),
    .noc_snoop_valid      (omnibus_snoop_valid),
    .noc_snoop_addr       (omnibus_snoop_addr),
    .noc_snoop_cluster_id (omnibus_snoop_src_id),
    .all_cores_halted     (bbc_halted_256),
    .any_sat_found        (host_irq_sat_winner),
    .sat_winner_core      (host_sat_winner_id),
    .sat_winner_r10       (host_sat_winner_payload)
);
```

## 2. AXI4-Lite Host MMIO Register Map (`boner_omnibus_mmio`)

| Offset | Name | Access | Bitfields & Description |
| :---: | :--- | :---: | :--- |
| `0x00` | `CTRL` | R/W | `[0]` `soft_rst_n`, `[11:8]` `irq_sched[3:0]` |
| `0x04` | `STATUS` | R/W1C | `[3:0]` `core_halted`, `[4]` `snoop_sticky` (W1C), `[11:8]` `l1_req_grant` |
| `0x08` | `SNOOP_ADDR_LO` | RO | Captured L1 write-snoop physical address `[31:0]` |
| `0x10..0x2C` | `CORE0..3_R10` | RO | 64-bit `x10` result registers (`LO` at `+0x0`, `HI` at `+0x4`) |
| `0x30..0x3C` | `L1_DOORBELL` | WO | `0x30` `addr_lo`, `0x34` `wdata_lo`, `0x38` `wdata_hi`, `0x3C[0]` commit |
| `0x50` | `DMA_BASE_ADDR` | R/W | `[15:0]` Byte offset into on-chip `cdopcell` 2SAT SRAM |
| `0x54` | `DMA_LEN_VREG` | R/W | `[15:0]` `edge_count`, `[20:16]` `dst_vreg_base`, `[27:24]` `core_mask` |
| `0x58` | `DMA_CTRL` | WO | `[0]` `dma_start` strobe |
| `0x5C` | `DMA_STATUS` | R/W1C | `[0]` `dma_busy`, `[1]` `dma_done_sticky` (W1C), `[15:11]` `last_vreg`, `[31:16]` `edges_streamed` |
| `0x60..0x64` | `DMA_SRAM_PORT` | WO | `0x60` word index `[7:0]`, `0x64` auto-incrementing 32-bit edge write |
| `0x70..0x74` | `LAST_VREG_W0..1` | RO | Low 64 bits of the last vector register the DMA wrote |
| `0x80` | `CDCL_CFG` | R/W | `[11:0]` `num_vars`, the highest variable number used (2 to 4,095; 0 and 1 are reserved), `[27:16]` clause beats (512-bit lines, 16 edges each) |
| `0x84` | `CDCL_BASE_ADDR` | R/W | `[27:0]` line address of the first clause beat |
| `0x88` | `CDCL_CTRL` | R/W | `[0]` 1 starts the CDCL solve, 0 stops it; `[1]` clause beats come from the die's memory through the `ext_*` ports instead of the clause RAM (leave 0 where they are not connected) |
| `0x8C` | `CDCL_STATUS` | RO | `[0]` busy, `[1]` SAT found, `[2]` UNSAT proven, `[3]` out of decision levels (no answer), `[31:16]` conflicts (low 16 bits) |
| `0x90` | `CDCL_DECISIONS` | RO | decisions made |
| `0x94` | `CDCL_CONFLICTS` | RO | conflicts (each one a hardware backjump) |
| `0x98..0x9C` | `CDCL_CLAUSE_PORT` | WO | `0x98` word index `[11:0]` into the 64-line clause RAM, `0x9C` auto-incrementing 32-bit edge write |
| `0xA0` | `CDCL_MODEL_IDX` | R/W | `[6:0]` which 32 variables `0xA4` and `0xA8` show: `32i .. 32i+31` |
| `0xA4` | `CDCL_MODEL_TRUE` | RO | after SAT, a bit per variable that is true in the model |
| `0xA8` | `CDCL_MODEL_FALSE` | RO | the same for the variables that are false |

The solver tries every variable true and then false, and backtracks one level
at a time. It learns no clauses, so it is exact but takes exponential time on
hard formulas. Its decision stack has a level for every variable, so a search
always ends in SAT or UNSAT here; bit 3 of `CDCL_STATUS` can be set only when
`boner_cdcl_dispatcher` is built with a smaller `MAX_DEPTH`. `make cdcl-fuzz`
checks its answers, and the models it reports, against brute force.

## 3. Bare-Metal `BriansChip` Firmware Example (`include/BriansBonerMMIO.hpp`)

```cpp
#include "BriansBonerMMIO.hpp"
#include "CoreSim.hpp"
#include <vector>

void run_getfactors_on_brianschip() {
    bbc::BriansBonerDriver drv(bbc::VolatileMmioBus{0x40010000ULL});

    // 1. Pack 24 getfactors cdopcell 2SAT edges (variables 2..255)
    std::vector<uint32_t> edges;
    edges.push_back(bbc::BonerCore::pack_2sat_edge(240, true, 180, false));
    edges.push_back(bbc::BonerCore::pack_2sat_edge(180, false, 2, true));

    // 2. Release cluster soft-reset, stream edges zero-copy into v1..v3 across all 4 cores
    drv.release_reset();
    drv.upload_2sat_edges(0, edges);
    drv.start_dma_burst(0x0000, uint16_t(edges.size()), /*dst_vreg=*/1, /*core_mask=*/0xF);
    while (!drv.dma_done()) {}

    // 3. Poll until all cores halt & read winning assignment from Core 0 x10
    while (!drv.all_cores_halted()) {}
    uint32_t result = drv.read_core_r10_lo(0);
    (void)result;
}
```
