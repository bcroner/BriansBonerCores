// The NVMe port: finds the drive on the PCIe link, brings it up and moves data.
//   1 configuration space, what is not there reads all ones
//   2 identify, queues
//   3 reads and writes of 1 to 64 blocks, buffers that start anywhere, PRP lists,
//     up to 15 commands at a time; all data checked against a copy
//   4 interrupts: INTA and MSI through the PLIC
//   5 the DMA window: the drive cannot reach memory outside it
//   6 speed
#include "nvme.h"

static int ones(uint32_t v) { int n = 0; for (; v; v &= v - 1) n++; return n; }
static int errors;
static void check(int ok, const char* what) { puts_(ok ? "  ok   " : "  FAIL "); puts_(what); puts_("\n"); if (!ok) errors++; }
static uint32_t seed = 88172645u;
static uint32_t rnd(void) { seed ^= seed << 13; seed ^= seed >> 17; seed ^= seed << 5; return seed; }

#define BLOCKS 256
#define SLOT   (64 * 512 + 4096)
static uint8_t copy[BLOCKS * 512] __attribute__((aligned(4096)));     // what the disk should hold
static uint8_t bufs[4][SLOT] __attribute__((aligned(4096)));
static uint8_t page[4096] __attribute__((aligned(4096)));
#define outside ((volatile uint64_t*)0x90000000UL)                    // 8 KB beyond everything else: see the DMA window test

static volatile uint64_t irqs, irq_src;
static void __attribute__((interrupt("machine"), aligned(4))) on_irq(void) {
    volatile uint32_t* claim = (volatile uint32_t*)0x0C200004UL;
    uint32_t s = *claim;
    irq_src = s;
    if (*PCIE_STATUS & 0x10) NREG32(0x0C) = 1;                         // INTA: mask it at the drive
    *PCIE_MSI_PEND = ~0u;
    irqs++;
    (void)NREG32(0x0C);                                                // the drive has let go of the line when this read is back
    *claim = s;
}

static int same(const uint8_t* a, const uint8_t* b, uint32_t n) {
    uint64_t d = 0;
    for (uint32_t i = 0; i < n; i += 4) d |= *(const uint32_t*)(a + i) ^ *(const uint32_t*)(b + i);
    return d == 0;
}
static void random_io(int rounds) {
    int bad = 0;
    for (int r = 0; r < rounds; ++r) {
        uint8_t* b[4]; uint32_t lba[4], n[4]; int wr[4];
        for (int k = 0; k < 4; ++k) {                                 // four at a time, in four parts of the disk
            n[k] = 1 + (r & 1 ? rnd() % 4 : rnd() % 48);
            lba[k] = (uint32_t)k * 64 + rnd() % (64 - n[k] + 1);
            wr[k] = rnd() % 5 < 3;
            b[k] = bufs[k] + (rnd() % 1024) * 4;
            if (wr[k])
                for (uint32_t i = 0; i < n[k] * 512; i += 4) *(uint32_t*)(copy + lba[k] * 512 + i) = *(uint32_t*)(b[k] + i) = rnd();
            else *(volatile uint32_t*)b[k] = 0;                       // in the cache now
        }
        for (int k = 0; k < 4; ++k) nvme_start(wr[k], lba[k], n[k], b[k]);
        for (int k = 0; k < 4; ++k) bad += nvme_get(&nv_io, 0) != 0;
        for (int k = 0; k < 4; ++k) if (!wr[k]) bad += !same(b[k], copy + lba[k] * 512, n[k] * 512);
    }
    for (int k = 0; k < 4; ++k) {                                     // the whole disk at the end
        bad += nvme_rw(0, (uint64_t)k * 64, 64, bufs[k]);
        bad += !same(bufs[k], copy + k * 64 * 512, 64 * 512);
    }
    check(!bad, "random reads and writes, four at a time");
}

int main(void) {
    if (CSRR(mhartid) != 0) for (;;) __asm__ volatile("wfi");
    puts_("NVMe port\n");
    for (int i = 0; !(*PCIE_STATUS & 1) && i < 100000; ++i) {}
    check(CFG_DEV32(1, 0) == ~0u, "no device 1: all ones");
    *PCIE_ERR = 7;
    check(NREG32(8) == ~0u && *PCIE_ERR == 1, "the drive's registers before they are mapped: refused, all ones");
    *PCIE_ERR = 7;
    int st = nvme_init();
    puts_("  drive "); putu(CFG32(0) & 0xFFFF); puts_(":"); putu(CFG32(0) >> 16); puts_(", NVMe version "); putu(NREG32(8) >> 16); puts_("."); putu(NREG32(8) >> 8 & 255); puts_("\n");
    check(st == 0, "drive found, queues created");
    if (st) fail((uint32_t)st);
    st = nvme_admin((nvme_sqe_t){ .op = 6, .prp1 = (uint64_t)page, .cdw10 = 1 });
    page[64] = 0;
    puts_("  model: "); puts_((char*)page + 24); puts_("\n");
    st |= nvme_admin((nvme_sqe_t){ .op = 6, .nsid = 1, .prp1 = (uint64_t)page, .cdw10 = 0 });
    check(!st && *(uint64_t*)page == 8192, "identify: 8192 blocks");

    for (uint32_t i = 0; i < sizeof copy; i += 4) *(uint32_t*)(copy + i) = rnd();
    st = 0;
    for (int k = 0; k < 4; ++k) st |= nvme_rw(1, (uint64_t)k * 64, 64, copy + k * 64 * 512);
    check(!st, "128 KB written");
    random_io(12);
    st = 0;
    for (int i = 0; i < 15; ++i) nvme_start(0, (uint64_t)i * 3, 1, bufs[0] + i * 512);
    uint32_t seen = 0;
    for (int i = 0; i < 15; ++i) { uint16_t cid; st |= nvme_get(&nv_io, &cid); seen ^= 1u << (cid % 32); }
    for (int i = 0; i < 15; ++i) st |= !same(bufs[0] + i * 512, copy + i * 3 * 512, 512);
    check(!st && ones(seen) == 15, "15 commands at once");
    check(nvme_rw(0, 8190, 8, bufs[0]) == 0x80, "a read past the end of the disk: the drive's error arrives");

    // interrupts
    *(volatile uint32_t*)(0x0C000000UL + 4 * PCIE_PLIC_SRC) = 1;
    *(volatile uint32_t*)0x0C002000UL = 1u << PCIE_PLIC_SRC;
    *(volatile uint32_t*)0x0C200000UL = 0;
    CSRW(mtvec, &on_irq);
    CSRS(mie, 1 << 11);
    CSRS(mstatus, 8);
    CFG16(4) = 0x0006;                                                 // INTx on
    nvme_start(0, 5, 1, bufs[1]);
    while (!irqs) {}
    st = nvme_get(&nv_io, 0);
    NREG32(0x10) = 1;
    for (int i = 0; i < 100 && (*PCIE_STATUS & 0xF0); ++i) {}
    check(!st && irqs == 1 && irq_src == PCIE_PLIC_SRC && !(*PCIE_STATUS & 0xF0) && same(bufs[1], copy + 5 * 512, 512), "INTA, data there before it, and it goes away");
    CFG16(4) = 0x0406;
    CFG32(0x54) = PCIE_MSI_ADDR; CFG32(0x58) = 0; CFG32(0x5C) = 7;
    CFG16(0x52) = 0x0081;
    *PCIE_MSI_EN = 1u << 7;
    irqs = 0;
    nvme_start(0, 9, 1, bufs[1]);
    while (!irqs) {}
    CSRC(mstatus, 8);
    // no polling before the look at the queue: the interrupt promises that the entry is there
    st = (nv_io.cq[nv_io.head].status & 1) != nv_io.phase;
    st |= nvme_get(&nv_io, 0);
    check(!st && irqs == 1 && same(bufs[1], copy + 9 * 512, 512), "MSI, data and completion there before it");
    CFG16(0x52) = 0x0080;
    *PCIE_MSI_EN = 0;

    // the drive may reach everything but `outside`
    for (int i = 0; i < 1024; ++i) outside[i] = 0x0D0D0D0D0D0D0D0Dull;
    uint64_t limit = *PCIE_DMA_LIMIT;
    *PCIE_ERR = 7;
    *PCIE_DMA_LIMIT = (uint64_t)outside;
    nvme_rw(0, 0, 8, (void*)outside);
    int bad = !(*PCIE_ERR & 2);
    for (int i = 0; i < 1024; ++i) bad += outside[i] != 0x0D0D0D0D0D0D0D0Dull;
    check(!bad, "outside the DMA window: the drive's writes do not arrive");
    check(nvme_rw(1, 300, 8, (void*)outside) == 4, "and its reads are refused");
    *PCIE_DMA_LIMIT = limit;
    *PCIE_ERR = 7;
    check(nvme_rw(0, 0, 8, (void*)outside) == 0 && same((uint8_t*)outside, copy, 4096), "window open again: they do");

    uint64_t t0 = *MTIME;
    for (int k = 0; k < 4; ++k) nvme_start(0, (uint64_t)k * 64, 64, bufs[k]);
    for (int k = 0; k < 4; ++k) st |= nvme_get(&nv_io, 0);
    uint64_t t1 = *MTIME;
    for (int k = 0; k < 4; ++k) nvme_start(1, (uint64_t)k * 64, 64, bufs[k]);
    for (int k = 0; k < 4; ++k) st |= nvme_get(&nv_io, 0);
    uint64_t t2 = *MTIME, c = *PCIE_COUNTS;
    puts_("  128 KB read in "); putu(t1 - t0); puts_(" cycles, written in "); putu(t2 - t1); puts_("; damaged packets seen here ");
    putu((uint32_t)c); puts_(", replays "); putu(c >> 32); puts_("\n");
    check(!st, "timed transfers");
    if (errors) fail((uint32_t)errors);
    puts_("NVMe port works\n");
    pass();
    return 0;
}
