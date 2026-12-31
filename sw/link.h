// The package link port's registers (rtl/link/die_port.sv), as a die's own
// software sees them. Dies are numbered as in docs/PACKAGE.md: 0 CPU, 1 AGI,
// 2 Supercompute, 3 BriansArch.
#pragma once
#include <stdint.h>

#define LINK_REGS        0x30000000UL
#define LREG(off)        ((volatile uint64_t*)(LINK_REGS + (off)))
#define LINK_INFO        LREG(0x000)          // [7:0] links, [15:8] line bytes, [23:16] this die
#define LINK_PEND        LREG(0x008)          // events; write 1 to clear
#define LINK_EN          LREG(0x010)          // the events that interrupt
#define LINK_HART_IRQ    LREG(0x018)          // the harts that take the interrupt
#define LINK_DB_WORD(l)  LREG(0x020 + 8 * (l))
#define LINK_DMA_SRC     LREG(0x080)
#define LINK_DMA_DST     LREG(0x088)
#define LINK_DMA_LINES   LREG(0x090)
#define LINK_DMA_BELL    LREG(0x098)
#define LINK_DMA_CMD     LREG(0x0A0)
#define LINK_TX_ADDR(l)  LREG(0x100 + 0x40 * (l) + 0x00)
#define LINK_TX_DATA(l)  LREG(0x100 + 0x40 * (l) + 0x08)
#define LINK_TX_OFF(l)   LREG(0x100 + 0x40 * (l) + 0x10)
#define LINK_TX_MASK(l)  LREG(0x100 + 0x40 * (l) + 0x18)
#define LINK_TX_CTRL(l)  LREG(0x100 + 0x40 * (l) + 0x20)
#define LINK_TX_FLITS(l) LREG(0x100 + 0x40 * (l) + 0x28)
#define LINK_RX_FLITS(l) LREG(0x100 + 0x40 * (l) + 0x30)

#define LINK_EV_BELL(l)  (1UL << (l))
#define LINK_EV_DMA      (1UL << 8)           // the copy engine finished
#define LINK_EV_ERR      (1UL << 9)           // a write or a copy fell outside RAM
#define LINK_PLIC_SOURCE 2                    // on the CPU die

static inline int link_this_die(void) { return (int)((*LINK_INFO >> 16) & 0xFF); }

// this die's link to another die
static inline int link_to(int die) { return die < link_this_die() ? die : die - 1; }

// memory writes before this are seen by the far die before anything sent after
static inline void link_fence(void) { __asm__ volatile("fence rw, rw" ::: "memory"); }

// Write one 64-byte line into the far die's memory, under a byte mask.
static inline void link_write_line(int l, uint64_t addr, const uint64_t words[8], uint64_t mask) {
    while (*LINK_TX_CTRL(l) & 1) {}
    *LINK_TX_ADDR(l) = addr;
    *LINK_TX_OFF(l)  = 0;
    for (int i = 0; i < 8; ++i) *LINK_TX_DATA(l) = words[i];
    *LINK_TX_MASK(l) = mask;
    *LINK_TX_CTRL(l) = 1;
}

// Ring the far die, handing it one 64-bit word.
static inline void link_ring(int l, uint64_t word) {
    while (*LINK_TX_CTRL(l) & 1) {}
    *LINK_TX_ADDR(l) = word;
    *LINK_TX_CTRL(l) = 2;
}

// Copy 64-byte lines from here to the far die. link_copy waits until they have
// all been sent; link_copy_ring returns at once and rings with `bell` after the
// last one (LINK_DMA_CMD bit 0 is 1 while `src` is still being read).
static inline void link_copy_start(int l, uint64_t dst, const void* src, uint64_t lines, uint64_t bell, uint64_t cmd) {
    while (*LINK_DMA_CMD & 1) {}
    link_fence();
    *LINK_DMA_SRC   = (uint64_t)(uintptr_t)src;
    *LINK_DMA_DST   = dst;
    *LINK_DMA_LINES = lines;
    *LINK_DMA_BELL  = bell;
    *LINK_DMA_CMD   = cmd | ((uint64_t)l << 8);
}
static inline void link_copy_ring(int l, uint64_t dst, const void* src, uint64_t lines, uint64_t bell) {
    link_copy_start(l, dst, src, lines, bell, 3);
}
static inline void link_copy(int l, uint64_t dst, const void* src, uint64_t lines) {
    link_copy_start(l, dst, src, lines, 0, 1);
    while (*LINK_DMA_CMD & 1) {}
}

// Wait for a doorbell and take it; returns its word.
static inline uint64_t link_wait_bell(int l) {
    while (!(*LINK_PEND & LINK_EV_BELL(l))) {}
    const uint64_t w = *LINK_DB_WORD(l);
    *LINK_PEND = LINK_EV_BELL(l);
    link_fence();
    return w;
}
