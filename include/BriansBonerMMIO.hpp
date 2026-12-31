#pragma once
#include <array>
#include <concepts>
#include <cstdint>
#include <functional>
#include <span>

namespace bbc {

template <typename Bus>
concept MmioBus = requires(Bus b, uint8_t offset, uint32_t val) {
    { b.write32(offset, val) } -> std::same_as<void>;
    { b.read32(offset) } -> std::same_as<uint32_t>;
};

struct VolatileMmioBus {
    uintptr_t base_addr;
    void write32(uint8_t offset, uint32_t val) const {
        *reinterpret_cast<volatile uint32_t*>(base_addr + offset) = val;
    }
    uint32_t read32(uint8_t offset) const {
        return *reinterpret_cast<volatile uint32_t*>(base_addr + offset);
    }
};

struct CallbackMmioBus {
    std::function<void(uint8_t, uint32_t)> wr_fn;
    std::function<uint32_t(uint8_t)> rd_fn;
    void write32(uint8_t offset, uint32_t val) const { wr_fn(offset, val); }
    uint32_t read32(uint8_t offset) const { return rd_fn(offset); }
};

template <MmioBus Bus>
class BriansBonerDriver {
public:
    enum Reg : uint8_t {
        CTRL           = 0x00, STATUS         = 0x04,
        SNOOP_ADDR_LO  = 0x08, SNOOP_ADDR_HI  = 0x0C,
        CORE0_R10_LO   = 0x10, CORE0_R10_HI   = 0x14,
        L1_ADDR_LO     = 0x30, L1_WDATA_LO    = 0x34,
        L1_WDATA_HI    = 0x38, L1_COMMIT      = 0x3C,
        L1_RDATA_LO    = 0x40, L1_RDATA_HI    = 0x44,
        DMA_BASE_ADDR  = 0x50, DMA_LEN_VREG   = 0x54,
        DMA_CTRL       = 0x58, DMA_STATUS     = 0x5C,
        DMA_SRAM_IDX   = 0x60, DMA_SRAM_DATA  = 0x64,
        LAST_VREG_W0   = 0x70, LAST_VREG_W1   = 0x74,
        CDCL_CFG       = 0x80, CDCL_BASE_ADDR = 0x84,
        CDCL_CTRL      = 0x88, CDCL_STATUS    = 0x8C,
        CDCL_DECISIONS = 0x90, CDCL_CONFLICTS = 0x94,
        CDCL_CLAUSE_IDX = 0x98, CDCL_CLAUSE_DATA = 0x9C,
        CDCL_MODEL_IDX = 0xA0, CDCL_MODEL_TRUE = 0xA4, CDCL_MODEL_FALSE = 0xA8
    };

    explicit BriansBonerDriver(Bus bus) : bus_(std::move(bus)) {}

    void release_reset(uint8_t irq_mask = 0) const {
        bus_.write32(CTRL, 0x1U | (uint32_t(irq_mask & 0xFU) << 8));
    }
    void assert_reset() const { bus_.write32(CTRL, 0x0U); }

    uint32_t status() const { return bus_.read32(STATUS); }
    bool all_cores_halted() const { return (status() & 0xFU) == 0xFU; }
    void clear_snoop_sticky() const { bus_.write32(STATUS, (1U << 4)); }
    uint32_t read_snoop_addr_lo() const { return bus_.read32(SNOOP_ADDR_LO); }
    uint32_t read_core_r10_lo(uint8_t core_id) const {
        return bus_.read32(uint8_t(CORE0_R10_LO + (core_id & 0x3U) * 8U));
    }

    void l1_doorbell_write(uint32_t addr_lo, uint64_t data) const {
        bus_.write32(L1_ADDR_LO, addr_lo);
        bus_.write32(L1_WDATA_LO, uint32_t(data & 0xFFFFFFFFULL));
        bus_.write32(L1_WDATA_HI, uint32_t(data >> 32));
        bus_.write32(L1_COMMIT, 0x1U);
    }

    void upload_2sat_edges(uint8_t word_offset, std::span<const uint32_t> edges) const {
        bus_.write32(DMA_SRAM_IDX, word_offset);
        for (uint32_t e : edges) bus_.write32(DMA_SRAM_DATA, e);
    }

    void start_dma_burst(uint16_t base_addr, uint16_t edge_count,
                         uint8_t dst_vreg_base = 1, uint8_t core_mask = 0x1) const {
        uint32_t cfg = uint32_t(edge_count) |
                       (uint32_t(dst_vreg_base & 0x1FU) << 16) |
                       (uint32_t(core_mask & 0xFU) << 24);
        bus_.write32(DMA_BASE_ADDR, base_addr);
        bus_.write32(DMA_LEN_VREG, cfg);
        bus_.write32(DMA_CTRL, 0x1U);
    }

    bool dma_done() const { return (bus_.read32(DMA_STATUS) & 0x2U) != 0; }
    uint16_t dma_edges_streamed() const { return uint16_t(bus_.read32(DMA_STATUS) >> 16); }
    void clear_dma_done() const { bus_.write32(DMA_STATUS, 0x2U); }

    static constexpr uint32_t pack_edge12(uint16_t src_v, bool src_t, uint16_t dst_v, bool dst_t) {
        return uint32_t(src_v & 0xFFFU) | (src_t ? (1U << 12) : 0U) |
               (uint32_t(dst_v & 0xFFFU) << 16) | (dst_t ? (1U << 28) : 0U);
    }

    void cdcl_upload_edges(uint16_t word_offset, std::span<const uint32_t> edges) const {
        bus_.write32(CDCL_CLAUSE_IDX, word_offset & 0xFFFU);
        for (uint32_t e : edges) bus_.write32(CDCL_CLAUSE_DATA, e);
    }

    void cdcl_start(uint16_t num_vars, uint16_t num_beats = 1, uint32_t base_addr = 0) const {
        uint32_t cfg = uint32_t(num_vars & 0xFFFU) | (uint32_t(num_beats & 0xFFFU) << 16);
        bus_.write32(CDCL_BASE_ADDR, base_addr & 0x0FFFFFFFU);
        bus_.write32(CDCL_CFG, cfg);
        bus_.write32(CDCL_CTRL, 0x1U);
    }

    void cdcl_stop() const { bus_.write32(CDCL_CTRL, 0x0U); }
    uint32_t cdcl_status() const { return bus_.read32(CDCL_STATUS); }
    bool cdcl_busy() const { return (cdcl_status() & 0x1U) != 0; }
    bool cdcl_sat() const { return (cdcl_status() & 0x2U) != 0; }
    bool cdcl_unsat() const { return (cdcl_status() & 0x4U) != 0; }
    bool cdcl_overflow() const { return (cdcl_status() & 0x8U) != 0; }
    // After SAT: the value of variable v in the model.
    bool cdcl_value(uint16_t v) const {
        bus_.write32(CDCL_MODEL_IDX, uint32_t(v & 0xFFFU) >> 5);
        return ((bus_.read32(CDCL_MODEL_TRUE) >> (v & 31U)) & 1U) != 0;
    }
    uint32_t cdcl_decisions() const { return bus_.read32(CDCL_DECISIONS); }
    uint32_t cdcl_conflicts() const { return bus_.read32(CDCL_CONFLICTS); }

private:
    Bus bus_;
};

} // namespace bbc
