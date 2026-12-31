// AGI die firmware for the package test: turns the engines' interrupts into
// doorbells to the CPU die, and answers a ping.
#include "brv.h"
#include "agi.h"
#include "link.h"

static volatile uint64_t shared[8] __attribute__((aligned(64)));

int main(void) {
    if (CSRR(mhartid) != 0) for (;;) __asm__ volatile("wfi");
    *LINK_BELL(DIE_CPU) = 0xA610000;                     // "the AGI die is up"
    puts_("agi: up\n");
    for (;;) {
        uint64_t p = *AGI_IRQ_PEND;                       // an engine finished: tell the host
        if (p) {
            *AGI_IRQ_PEND = p;
            *LINK_BELL(DIE_CPU) = 0xD0000 | p;
        }
        if (*LINK_PEND & 1) {                             // a ping from the host: a pointer into our memory
            *LINK_PEND = 1;
            volatile uint64_t* q = (volatile uint64_t*)*LINK_MBOX(DIE_CPU);
            shared[0] = 0;
            for (int i = 0; i < 8; ++i) shared[0] += q[i];   // data the host pushed just before ringing
            q[8] = shared[0];
            __asm__ volatile("fence");
            *LINK_BELL(DIE_CPU) = shared[0];
        }
    }
}
