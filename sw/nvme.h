// A small polled NVMe driver for the CPU die's PCIe root port (rtl/pcie/pcie_rc.sv).
#pragma once
#include <stdint.h>
#include "brv.h"

#define PCIE(off)       ((volatile uint64_t*)(0x20000000UL + (off)))
#define PCIE_STATUS     PCIE(0x00)
#define PCIE_ERR        PCIE(0x08)
#define PCIE_MSI_PEND   PCIE(0x10)
#define PCIE_MSI_EN     PCIE(0x18)
#define PCIE_DMA_BASE   PCIE(0x20)
#define PCIE_DMA_LIMIT  PCIE(0x28)
#define PCIE_COUNTS     PCIE(0x30)
#define PCIE_MSI_ADDR   0x20001000UL
#define PCIE_PLIC_SRC   3
#define CFG32(o)        (*(volatile uint32_t*)(0x20100000UL + (o)))
#define CFG16(o)        (*(volatile uint16_t*)(0x20100000UL + (o)))
#define CFG_DEV32(d, o) (*(volatile uint32_t*)(0x20100000UL + ((d) << 15) + (o)))
#define NVME_BAR        0x28000000UL
#define NREG32(o)       (*(volatile uint32_t*)(NVME_BAR + (o)))
#define NREG64(o)       (*(volatile uint64_t*)(NVME_BAR + (o)))
#define NVME_QD         16

typedef struct { uint32_t op, nsid, r2, r3; uint64_t mptr, prp1, prp2; uint32_t cdw10, cdw11, cdw12, cdw13, cdw14, cdw15; } nvme_sqe_t;
typedef struct { uint32_t dw0, dw1; uint16_t sqhd, sqid, cid, status; } nvme_cqe_t;      // status bit 0: phase
typedef struct { nvme_sqe_t* sq; volatile nvme_cqe_t* cq; uint32_t id, tail, head, phase; uint16_t cid; } nvme_q_t;

// the compiler clears structs with it; there is no C library here
void* memset(void* d, int c, __SIZE_TYPE__ n) { for (__SIZE_TYPE__ i = 0; i < n; ++i) ((volatile uint8_t*)d)[i] = (uint8_t)c; return d; }

static nvme_sqe_t nv_asq[NVME_QD] __attribute__((aligned(4096))), nv_iosq[NVME_QD] __attribute__((aligned(4096)));
static nvme_cqe_t nv_acq[NVME_QD] __attribute__((aligned(4096))), nv_iocq[NVME_QD] __attribute__((aligned(4096)));
static uint64_t nv_list[NVME_QD][64] __attribute__((aligned(512)));       // PRP lists
static nvme_q_t nv_admin, nv_io;

static inline uint16_t nvme_put(nvme_q_t* q, nvme_sqe_t c) {
    c.op |= (uint32_t)q->cid << 16;
    q->sq[q->tail] = c;
    q->tail = (q->tail + 1) % NVME_QD;
    __asm__ volatile("fence");
    NREG32(0x1000 + 8 * q->id) = q->tail;
    return q->cid++;
}
// waits for the next completion: its status (0: good)
static inline int nvme_get(nvme_q_t* q, uint16_t* cid) {
    volatile nvme_cqe_t* e = &q->cq[q->head];
    while ((e->status & 1) != q->phase) {}
    const int st = e->status >> 1;
    if (cid) *cid = e->cid;
    if (++q->head == NVME_QD) { q->head = 0; q->phase ^= 1; }
    __asm__ volatile("fence");
    NREG32(0x1004 + 8 * q->id) = q->head;
    return st;
}
static inline int nvme_admin(nvme_sqe_t c) { nvme_put(&nv_admin, c); return nvme_get(&nv_admin, 0); }
// the pages of a buffer
static inline void nvme_prp(nvme_sqe_t* c, uint64_t buf, uint32_t n, uint64_t* list) {
    c->prp1 = buf;
    uint64_t next = (buf & ~4095UL) + 4096, end = buf + n;
    if (next >= end) return;
    if (next + 4096 >= end) { c->prp2 = next; return; }
    c->prp2 = (uint64_t)list;
    for (int i = 0; next < end; next += 4096) list[i++] = next;
}
// starts a transfer of whole 512-byte blocks; at most NVME_QD - 1 at a time
static inline uint16_t nvme_start(int write, uint64_t lba, uint32_t blocks, void* buf) {
    nvme_sqe_t c = { .op = write ? 1 : 2, .nsid = 1, .cdw10 = (uint32_t)lba, .cdw11 = (uint32_t)(lba >> 32), .cdw12 = blocks - 1 };
    nvme_prp(&c, (uint64_t)buf, blocks * 512, nv_list[nv_io.tail]);
    return nvme_put(&nv_io, c);
}
static inline int nvme_rw(int write, uint64_t lba, uint32_t blocks, void* buf) { nvme_start(write, lba, blocks, buf); return nvme_get(&nv_io, 0); }

// finds the drive and brings it up with one I/O queue pair; 0 when it works
static inline int nvme_init(void) {
    for (int i = 0; !(*PCIE_STATUS & 1); ++i) if (i > 100000) return 1;
    if (CFG32(8) >> 8 != 0x010802) return 2;                 // class: NVM Express
    CFG32(0x10) = NVME_BAR;
    CFG16(4) = 0x0406;                                       // memory, bus master, no INTx for now
    NREG32(0x14) = 0;
    while (NREG32(0x1C) & 1) {}
    for (int i = 0; i < NVME_QD; ++i) nv_acq[i].status = nv_iocq[i].status = 0;
    nv_admin = (nvme_q_t){ nv_asq, nv_acq, 0, 0, 0, 1, 0 };
    nv_io    = (nvme_q_t){ nv_iosq, nv_iocq, 1, 0, 0, 1, 0 };
    NREG32(0x24) = (NVME_QD - 1) << 16 | (NVME_QD - 1);
    NREG64(0x28) = (uint64_t)nv_asq;
    NREG64(0x30) = (uint64_t)nv_acq;
    NREG32(0x14) = 1 | 6 << 16 | 4 << 20;                    // 64-byte commands, 16-byte completions
    while (!(NREG32(0x1C) & 1)) {}
    if (nvme_admin((nvme_sqe_t){ .op = 5, .prp1 = (uint64_t)nv_iocq, .cdw10 = (NVME_QD - 1) << 16 | 1, .cdw11 = 3 })) return 3;
    if (nvme_admin((nvme_sqe_t){ .op = 1, .prp1 = (uint64_t)nv_iosq, .cdw10 = (NVME_QD - 1) << 16 | 1, .cdw11 = 1 << 16 | 1 })) return 4;
    return 0;
}
