// Package links (rtl/pkg/die_port.sv).
#pragma once
#include <stdint.h>

enum { DIE_CPU = 0, DIE_AGI = 1, DIE_SC = 2, DIE_ARCH = 3 };
#define LREG(off)      ((volatile uint64_t*)(0x30000000UL + (off)))
#define LINK_INFO      LREG(0x000)
#define LINK_PEND      LREG(0x008)
#define LINK_IRQ_EN    LREG(0x010)
#define LINK_REG_PEERS LREG(0x018)
#define LINK_FAULT_ADDR LREG(0x060)
#define LINK_FAULT_INFO LREG(0x068)
#define LINK_REGION(i, w) LREG(0x200 + 32 * (i) + 8 * (w))    // w: 0 base, 1 limit, 2 permissions
#define REGION_R       1
#define REGION_W       2
#define REGION_DIE(d)  (0x10 << (d))
#define REGION_LOCK    0x100
#define LINK_BELL(d)   LREG(0x020 + 8 * (d))
#define LINK_MBOX(d)   LREG(0x040 + 8 * (d))
#define LINK_DMA_SRC   LREG(0x100)
#define LINK_DMA_DST   LREG(0x108)
#define LINK_DMA_LEN   LREG(0x110)
#define LINK_DMA_CTRL  LREG(0x118)
#define PEER(d, off)   ((volatile uint64_t*)(0x40000000UL + 0x10000000UL * (d) + (off)))
#define PEER32(d, off) ((volatile uint32_t*)(0x40000000UL + 0x10000000UL * (d) + (off)))
#define LINK_PEND_DMA   0x10
#define LINK_PEND_ERR   0x20
#define LINK_PEND_BAD   0x40
#define LINK_PEND_TMO   0x80
#define PLIC_LINK_SRC   2
#define DMA_PUSH 0
#define DMA_PULL 1

// opens [base, limit) of this die's memory; whole lines
static inline void link_open(int i, uint64_t base, uint64_t limit, uint64_t perm) {
    *LINK_REGION(i, 2) = 0;
    *LINK_REGION(i, 0) = base;
    *LINK_REGION(i, 1) = limit;
    *LINK_REGION(i, 2) = perm;
}
// returns 0, or 1 on an error; clears the DMA's pending bits
static inline int link_dma(int dir, int die, uint64_t src, uint64_t dst, uint32_t len) {
    *LINK_DMA_SRC = src;
    *LINK_DMA_DST = dst;
    *LINK_DMA_LEN = len;
    __asm__ volatile("fence");
    *LINK_DMA_CTRL = 1 | ((uint64_t)dir << 1) | ((uint64_t)die << 4);
    uint64_t s;
    while (!((s = *LINK_DMA_CTRL) & 2)) {}
    *LINK_PEND = LINK_PEND_DMA | LINK_PEND_ERR;
    return (s >> 2) & 1;
}
// waits for die d's doorbell, clears it, returns its payload
static inline uint64_t link_wait_bell(int d) {
    while (!(*LINK_PEND & (1ull << d))) {}
    *LINK_PEND = 1ull << d;
    return *LINK_MBOX(d);
}
