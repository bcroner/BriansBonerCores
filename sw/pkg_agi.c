// The AGI die's program in the package test: a planning server.
//
// It waits for doorbells from the CPU die (as interrupts), runs the graph
// engine on the Knowledge Bank the CPU die copied into its memory, and copies
// the path back. See pkg_cpu.c.
#include "brv.h"
#include "agi.h"
#include "pkg.h"

static volatile uint64_t inbox[8], in_n, in_taken;
static struct { uint64_t head[8]; int32_t path[KB_MAX]; } answer __attribute__((aligned(64)));

__attribute__((interrupt("machine"))) static void on_trap(void) {
    const uint64_t cause = CSRR(mcause);
    if ((int64_t)cause >= 0 || (cause & 63) != 11) fail(200);
    const int l = link_to(DIE_CPU);
    if (*LINK_PEND & LINK_EV_BELL(l)) {
        if (in_n - in_taken >= 8) fail(201);
        inbox[in_n % 8] = *LINK_DB_WORD(l);
        in_n = in_n + 1;
        *LINK_PEND = LINK_EV_BELL(l);
    }
}

int main(uint64_t hart) {
    if (hart != 0) for (;;) __asm__ volatile("wfi");
    if (link_this_die() != DIE_AGI) fail(202);
    const int cpu = link_to(DIE_CPU);
    CSRW(mtvec, (uint64_t)&on_trap);
    *LINK_EN = LINK_EV_BELL(cpu);
    CSRS(mie, 1UL << 11);
    CSRS(mstatus, 1UL << 3);
    link_ring(cpu, 0xA61);                                   // ready

    for (;;) {
        while (in_taken == in_n) {}
        const uint64_t w = inbox[in_taken % 8];
        in_taken = in_taken + 1;
        switch (w >> 56) {
        case CMD_SEARCH: {
            volatile const uint64_t* job = (volatile const uint64_t*)JOB_LINE;
            *G_BUCKETS = KB_BUCKETS;
            *G_PRIME   = KB_PRIME;
            *G_ENTRIES = KB_ENTRIES;
            *G_START   = (uint32_t)job[0];
            *G_GOAL    = (uint32_t)job[1];
            *G_PATH    = (uint64_t)(uintptr_t)answer.path;
            *G_CMD     = 1;
            uint64_t st;
            while (!((st = *G_CMD) & 2)) {}
            answer.head[0] = st;
            answer.head[1] = *G_LEN;
            answer.head[2] = *G_VISITED;
            const uint64_t len = answer.head[1] <= KB_MAX ? answer.head[1] : 0;
            link_copy_ring(cpu, KB_ANSWER, &answer, 1 + (len * 4 + 63) / 64, w);
            while (*LINK_DMA_CMD & 1) {}                     // the buffer is used again
            break;
        }
        case CMD_BELLS:
            for (uint64_t i = 0; i < (w & 0xFFFF); ++i) link_ring(cpu, 0x5E0000 + i);
            break;
        case CMD_RING: {                                     // AGI -> 2 -> 3 -> CPU and AGI -> 3 -> 2 -> CPU
            for (int k = 0; k < 2; ++k) {
                const int first = k ? DIE_GFX : DIE_SUP;
                // die 2 and die 3 are each other's link 2; the CPU die is link 0 of both
                uint64_t ln[8] = { STUB_RAM + 0x400 + 0x40 * k, 0x100 | 2, RING_LINE + 0x40 * k, 0x100 | 0,
                                   100 + k, 200 + k, 300 + k, 400 + k };
                link_write_line(link_to(first), STUB_RAM + 0x200, ln, ~0UL);
                link_ring(link_to(first), STUB_RAM + 0x200);
            }
            // and each stub answers this die too
            for (int d = DIE_SUP; d <= DIE_GFX; ++d) {
                const uint64_t at = MBOX + 0x40 * (uint64_t)d;
                const uint64_t rq[8] = { at, 0, 0, 0, 41, 42, 43, 44 };
                link_write_line(link_to(d), STUB_RAM + 0x240, rq, ~0UL);
                link_ring(link_to(d), STUB_RAM + 0x240);
                if (link_wait_bell(link_to(d)) != at) fail(205);
                for (int i = 0; i < 4; ++i) if (((volatile uint64_t*)at)[4 + i] != 42 + (uint64_t)i) fail(206);
            }
            break;
        }
        case CMD_STOP:
            if (!(*LINK_PEND & LINK_EV_ERR)) fail(204);       // the CPU die aimed a write at our devices
            puts_("AGI die: "); putu(in_taken); puts_(" doorbells served\n");
            pass();
        default:
            fail(203);
        }
    }
}
