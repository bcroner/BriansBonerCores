// AGI die firmware for the package test. It opens 1 MB of this die's memory and
// its engine registers to the CPU die and to nobody else, turns the engines'
// interrupts and refused accesses into doorbells, and answers the CPU die's
// doorbells:
//   a pointer    sums the 8 values there (data pushed just before ringing)
//   PROBE        tries to read the CPU die's memory: answers the errors it got
//   PROBE_OPEN   the same for a region that is open for reading only
#include "brv.h"
#include "agi.h"
#include "link.h"
#include "pkg_test.h"

static volatile uint64_t shared[8] __attribute__((aligned(64)));
static uint64_t copy[8] __attribute__((aligned(64)));

// [0] pull failed, [1] push failed, [2] the pull brought data anyway
static uint64_t probe(uint64_t addr) {
    for (int i = 0; i < 8; ++i) copy[i] = 0x1111111111111111ull;
    uint64_t r = (uint64_t)link_dma(DMA_PULL, DIE_CPU, addr, (uint64_t)copy, 64);
    for (int i = 0; i < 8; ++i) if (*(volatile uint64_t*)&copy[i] != 0x1111111111111111ull) r |= 4;
    return r | (uint64_t)link_dma(DMA_PUSH, DIE_CPU, (uint64_t)copy, addr, 64) << 1;
}

int main(void) {
    if (CSRR(mhartid) != 0) for (;;) __asm__ volatile("wfi");
    link_open(0, AGI_RAM, AGI_RAM + 0x100000, REGION_R | REGION_W | REGION_DIE(DIE_CPU) | REGION_LOCK);
    *LINK_REG_PEERS = 1u << DIE_CPU;
    link_open(0, 0x80000000UL, ~0ull, REGION_R | REGION_W | REGION_DIE(DIE_CPU));   // locked: no effect
    *LINK_BELL(DIE_CPU) = 0xA610000 | (*LINK_REGION(0, 0) == AGI_RAM);                // "the AGI die is up"
    puts_("agi: up\n");
    for (;;) {
        uint64_t p = *AGI_IRQ_PEND;                       // an engine finished: tell the host
        if (p) {
            *AGI_IRQ_PEND = p;
            *LINK_BELL(DIE_CPU) = 0xD0000 | p;
        }
        if (*LINK_PEND & LINK_PEND_BAD) {                 // somebody was refused
            uint64_t a = *LINK_FAULT_ADDR, d = *LINK_FAULT_INFO & 3;
            *LINK_PEND = LINK_PEND_BAD;
            *LINK_BELL(DIE_CPU) = FAULT_BELL | d << 48 | a;
        }
        if (*LINK_PEND & 1) {
            *LINK_PEND = 1;
            uint64_t m = *LINK_MBOX(DIE_CPU);
            if (m == PROBE || m == PROBE_OPEN) {
                *LINK_BELL(DIE_CPU) = m | probe(m == PROBE ? CPU_CLOSED : CPU_OPEN) << 8;
                continue;
            }
            volatile uint64_t* q = (volatile uint64_t*)m;
            shared[0] = 0;
            for (int i = 0; i < 8; ++i) shared[0] += q[i];
            q[8] = shared[0];
            __asm__ volatile("fence");
            *LINK_BELL(DIE_CPU) = shared[0];
        }
    }
}
