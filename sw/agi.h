// BriansAGIOptimizer accelerator registers (rtl/agi/agi_ctrl.sv).
#pragma once
#include <stdint.h>

#define AGI_REGS        0x20000000UL
#define AREG(off)       ((volatile uint64_t*)(AGI_REGS + (off)))
#define AGI_INFO        AREG(0x000)
#define AGI_IRQ_EN      AREG(0x010)
#define AGI_IRQ_PEND    AREG(0x018)
#define AGI_HART_IRQ    AREG(0x020)
#define RZN_DESC        AREG(0x100)
#define RZN_NLAYERS     AREG(0x108)
#define RZN_AMT         AREG(0x110)
#define RZN_CYCLE       AREG(0x118)
#define RZN_CMD         AREG(0x120)
#define RZN_FIRESEL     AREG(0x128)
#define RZN_FIRE(w)     AREG(0x200 + 8 * (w))
#define RZN_FORWARD     1
#define RZN_REINFORCE   2
#define RZN_DECAY       3
#define G_BUCKETS       AREG(0x800)
#define G_PRIME         AREG(0x808)
#define G_ENTRIES       AREG(0x810)
#define G_START         AREG(0x818)
#define G_GOAL          AREG(0x820)
#define G_PATH          AREG(0x828)
#define G_CMD           AREG(0x830)
#define G_LEN           AREG(0x838)
#define G_VISITED       AREG(0x840)

// one RZN layer descriptor (64 bytes)
typedef struct {
    uint64_t base;
    uint32_t S, F;
    uint32_t T, stride;
    uint32_t src, dst;
    int32_t  seed_base, pad0;
    uint32_t tsalt, wsalt;
    uint64_t pad1, pad2;
} rzn_desc_t;

// one Knowledge Bank entry (16 bytes)
typedef struct {
    int32_t  init_state, action, vect_state;
    uint32_t next;
} kb_entry_t;

static inline void rzn_run(int cmd) {
    *RZN_CMD = (uint64_t)cmd;
    while (!(*RZN_CMD & 2)) {}
}
