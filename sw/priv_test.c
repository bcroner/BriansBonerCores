// Privilege, virtual memory and PLIC test (hart 0; the other harts idle).
//
// M-mode:
//   1. PLIC M context: the UART's transmitter-empty interrupt (source 1)
//      reaches the hart as MEIP, is claimed and completed; a threshold at the
//      source's priority masks it.
//   2. Delegates the S external interrupt and page faults to S-mode and
//      enters S-mode with MRET.
// S-mode:
//   3. Builds an Sv39 page table (1 GB superpages for devices and RAM, a
//      three-level walk for 4 KB pages), turns translation on.
//   4. Writes and reads through a 4 KB mapping and checks the physical page.
//   5. Touches a page whose A bit is clear: page fault in S-mode, the
//      handler sets A (and D) and retries (Svade).
//   6. Touches an unmapped page: page fault, the handler skips the access.
//   7. PLIC S context: the UART interrupt arrives as SEIP and is taken in
//      S-mode under translation.
//   8. ECALL back to M-mode, which checks everything.
#include "brv.h"

#define PLIC        0x0C000000ull
#define PLIC_PRIO(s) ((volatile uint32_t *)(PLIC + 4 * (s)))
#define PLIC_EN(c)   ((volatile uint32_t *)(PLIC + 0x2000 + 0x80 * (c)))
#define PLIC_THR(c)  ((volatile uint32_t *)(PLIC + 0x200000 + 0x1000 * (c)))
#define PLIC_CLAIM(c) ((volatile uint32_t *)(PLIC + 0x200004 + 0x1000 * (c)))
#define UART_IER    ((volatile uint8_t *)0x10000001ull)

#define PTE_V 1u
#define PTE_R 2u
#define PTE_W 4u
#define PTE_X 8u
#define PTE_G 32u
#define PTE_A 64u
#define PTE_D 128u

static uint64_t root[512] __attribute__((aligned(4096)));
static uint64_t l1[512]   __attribute__((aligned(4096)));
static uint64_t l0[512]   __attribute__((aligned(4096)));
static volatile uint64_t page_a[512] __attribute__((aligned(4096)));
static volatile uint64_t page_b[512] __attribute__((aligned(4096)));

#define VA_A   0x40005000ull     // -> page_a
#define VA_B   0x40006000ull     // -> page_b, A bit clear at first
#define VA_BAD 0x40007000ull     // unmapped

static volatile uint64_t m_irqs, m_bad, s_irqs, s_bad, a_faults, bad_faults, ecall_seen, step;

// length of the instruction at pc (compressed ones are 2 bytes)
static uint64_t ilen(uint64_t pc) { return (*(volatile uint16_t *)pc & 3) == 3 ? 4 : 2; }

static uint64_t pte(uint64_t pa, uint64_t bits) { return ((pa >> 12) << 10) | bits; }

__attribute__((interrupt("machine"), aligned(4))) static void m_trap(void) {
    uint64_t cause = CSRR(mcause);
    if (cause == ((1ull << 63) | 11)) {                     // M external interrupt
        uint32_t id = *PLIC_CLAIM(0);
        if (id == 1) { *UART_IER = 0; m_irqs++; } else m_bad++;
        *PLIC_CLAIM(0) = id;
    } else if (cause == 9) {                                // ECALL from S-mode: the end
        ecall_seen = 1;
        CSRW(mepc, CSRR(mepc) + 4);
        CSRC(mstatus, 3ull << 11);                          // MPP = M: return in M-mode
        CSRS(mstatus, 3ull << 11);
    } else {
        m_bad = 100 + cause;
        CSRW(mepc, CSRR(mepc) + ilen(CSRR(mepc)));
    }
}

__attribute__((interrupt("supervisor"), aligned(4))) static void s_trap(void) {
    uint64_t cause = CSRR(scause), tval = CSRR(stval);
    if (cause == ((1ull << 63) | 9)) {                      // S external interrupt
        uint32_t id = *PLIC_CLAIM(1);
        if (id == 1) { *UART_IER = 0; s_irqs++; } else s_bad++;
        *PLIC_CLAIM(1) = id;
    } else if ((cause == 13 || cause == 15) && (tval & ~0xFFFull) == VA_B) {
        l0[6] |= PTE_A | PTE_D;                             // Svade: the OS sets A and D
        a_faults++;
        __asm__ volatile("sfence.vma" ::: "memory");        // and retries
    } else if ((cause == 13 || cause == 15) && (tval & ~0xFFFull) == VA_BAD) {
        bad_faults++;
        CSRW(sepc, CSRR(sepc) + ilen(CSRR(sepc)));          // skip the access
    } else {
        s_bad = 100 + cause;
        CSRW(sepc, CSRR(sepc) + ilen(CSRR(sepc)));
    }
}

static void finish(void);

static void s_main(void) {
    CSRW(stvec, (uint64_t)&s_trap);
    // 3. page table
    root[0] = pte(0x00000000ull, PTE_V | PTE_R | PTE_W | PTE_A | PTE_D | PTE_G);          // devices, 1 GB
    root[2] = pte(0x80000000ull, PTE_V | PTE_R | PTE_W | PTE_X | PTE_A | PTE_D | PTE_G);  // RAM, 1 GB
    root[1] = pte((uint64_t)l1, PTE_V);
    l1[0]   = pte((uint64_t)l0, PTE_V);
    l0[5]   = pte((uint64_t)page_a, PTE_V | PTE_R | PTE_W | PTE_A | PTE_D);
    l0[6]   = pte((uint64_t)page_b, PTE_V | PTE_R | PTE_W);                                // A, D clear
    __asm__ volatile("fence" ::: "memory");
    CSRW(satp, (8ull << 60) | ((uint64_t)root >> 12));
    __asm__ volatile("sfence.vma" ::: "memory");
    step = 3;

    // 4. through the 4 KB mapping
    volatile uint64_t *va = (volatile uint64_t *)VA_A;
    va[3] = 0x1234567890ABCDEFull;
    if (page_a[3] != 0x1234567890ABCDEFull || va[3] != 0x1234567890ABCDEFull) s_bad = 4;
    step = 4;

    // 5. A bit clear: fault, set, retry
    volatile uint64_t *vb = (volatile uint64_t *)VA_B;
    vb[7] = 77;
    if (page_b[7] != 77 || a_faults != 1) s_bad = 5;
    step = 5;

    // 6. unmapped: fault, skipped
    volatile uint64_t *vbad = (volatile uint64_t *)VA_BAD;
    (void)vbad[0];
    if (bad_faults != 1) s_bad = 6;
    step = 6;

    // 7. S external interrupt
    CSRS(sie, 1ull << 9);
    CSRS(sstatus, 1ull << 1);
    *UART_IER = 2;
    for (int i = 0; i < 1000 && s_irqs == 0; ++i) __asm__ volatile("nop");
    CSRC(sstatus, 1ull << 1);
    step = 7;

    // 8. back to M-mode: the handler returns after the ECALL in M-mode
    __asm__ volatile("ecall");
    finish();
}

static void finish(void) {
    (void)CSRR(mstatus);         // M-mode only: in S-mode this would trap (counted in m_bad)
    puts_("priv test: M irqs "); putu(m_irqs); puts_(", S irqs "); putu(s_irqs);
    puts_(", A-bit faults "); putu(a_faults); puts_(", unmapped faults "); putu(bad_faults);
    puts_(", errors M "); putu(m_bad); puts_(" S "); putu(s_bad); puts_(", step "); putu(step); puts_("\n");
    if (m_irqs != 1 || s_irqs != 1 || a_faults != 1 || bad_faults != 1 || m_bad || s_bad ||
        step != 7 || !ecall_seen) fail(1);
    pass();
}

int main(uint64_t hart) {
    if (hart != 0) for (;;) {}
    CSRW(mtvec, (uint64_t)&m_trap);

    // 1. PLIC, M context of hart 0 (context 0)
    *PLIC_PRIO(1) = 1;
    *PLIC_EN(0)   = 1u << 1;
    *PLIC_THR(0)  = 1;                                      // threshold = priority: masked
    *UART_IER     = 2;
    for (int i = 0; i < 50; ++i) __asm__ volatile("nop");
    if (CSRR(mip) & (1ull << 11)) m_bad = 1;                // MEIP must be low
    *PLIC_THR(0)  = 0;
    for (int i = 0; i < 50; ++i) __asm__ volatile("nop");
    if (!(CSRR(mip) & (1ull << 11))) m_bad = 2;             // now high
    CSRS(mie, 1ull << 11);
    CSRS(mstatus, 1ull << 3);
    for (int i = 0; i < 1000 && m_irqs == 0; ++i) __asm__ volatile("nop");
    CSRC(mstatus, 1ull << 3);
    CSRC(mie, 1ull << 11);
    *PLIC_EN(0) = 0;

    // 2. delegate to S-mode and enter it
    *PLIC_EN(1)  = 1u << 1;                                 // S context of hart 0
    *PLIC_THR(1) = 0;
    CSRW(mideleg, 1ull << 9);
    CSRW(medeleg, (1ull << 12) | (1ull << 13) | (1ull << 15));
    CSRC(mstatus, 3ull << 11);
    CSRS(mstatus, 1ull << 11);                              // MPP = S
    CSRW(pmpaddr0, ~0ull >> 10);          // PMP: S and U may use all of memory (one NAPOT region, RWX)
    CSRW(pmpcfg0, 0x1F);
    CSRW(mepc, (uint64_t)&s_main);
    __asm__ volatile("mret");
    for (;;) {}
}
