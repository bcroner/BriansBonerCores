// The CPU die's program in the package test (tb/tb_package.cpp). The AGI die
// runs pkg_agi.c; dies 2 and 3 are stubs with a mailbox (rtl/link/die_stub.sv).
//
//   1  request and answer with each stub, while this die's L1s hold stale
//      copies of the answer lines
//   2  a line sent round the package over the links between the other dies, so
//      with the rest of the test all six links carry traffic
//   3  the AGI die as a planner: build a Knowledge Bank here, copy it there,
//      and have its graph engine search it; every path is checked against a
//      breadth-first search done here
//   4  more doorbells than anyone is reading: none lost, order kept
//   5  the link's interrupt through the PLIC
//   6  a write aimed at another die's devices is dropped and flagged
#include "brv.h"
#include "agi.h"
#include "pkg.h"

#define NSTATES 120
#define NTRANS  260
#define SEARCHES 12

static uint32_t   buckets[KB_PRIME + 13] __attribute__((aligned(64)));
static kb_entry_t entries[KB_MAX] __attribute__((aligned(64)));
static uint32_t   nentries;
static int        dist[NSTATES], fifo[NSTATES];
static int16_t    edge[NTRANS][2];
static int32_t    state[NSTATES];
static volatile uint64_t peek_ready, peek_go, peek_done, peek_val, irq_word;

static uint32_t rnd = 99;
static uint32_t next_rand(void) { rnd = rnd * 1103515245u + 12345u; return rnd >> 8; }
static uint64_t bucket_of(int32_t s) { int64_t b = s % KB_PRIME; return (uint64_t)(b < 0 ? b + KB_PRIME : b); }

// chains sorted by state, then action, as RZNAI_AGI's create_dict_entry keeps them
static void add_entry(int32_t s, int32_t act, int32_t to) {
    uint32_t* at = &buckets[bucket_of(s)];
    while (*at && (entries[*at].init_state < s || (entries[*at].init_state == s && entries[*at].action <= act)))
        at = &entries[*at].next;
    const uint32_t n = ++nentries;
    entries[n] = (kb_entry_t){ s, act, to, *at };
    *at = n;
}

static int has_edge(int32_t a, int32_t b) {
    for (uint32_t p = buckets[bucket_of(a)]; p; p = entries[p].next)
        if (entries[p].init_state == a && entries[p].vect_state == b) return 1;
    return 0;
}

// states on a shortest path from a to b, or 0
static int shortest(int a, int b) {
    for (int i = 0; i < NSTATES; ++i) dist[i] = 0;
    int h = 0, t = 0;
    dist[a] = 1; fifo[t++] = a;
    while (h < t) {
        const int u = fifo[h++];
        for (int e = 0; e < NTRANS; ++e)
            if (edge[e][0] == u && !dist[edge[e][1]]) { dist[edge[e][1]] = dist[u] + 1; fifo[t++] = edge[e][1]; }
    }
    return dist[b];
}

__attribute__((interrupt("machine"))) static void on_trap(void) {
    const uint64_t cause = CSRR(mcause);
    if ((int64_t)cause >= 0 || (cause & 63) != 11) fail(100);
    const uint32_t src = *(volatile uint32_t*)0x0C200004UL;                 // claim, context 0
    if (src != LINK_PLIC_SOURCE) fail(101);
    irq_word = *LINK_DB_WORD(link_to(DIE_SUP));
    *LINK_PEND = LINK_EV_BELL(link_to(DIE_SUP));
    *(volatile uint32_t*)0x0C200004UL = src;
}

int main(uint64_t hart) {
    if (hart == 1) {                       // reads the answer line before and after it changes
        volatile uint64_t* a = (volatile uint64_t*)(MBOX + 32);
        const uint64_t seen = *a;          // the line is in this L1 now, still zero
        peek_ready = 1;
        while (!peek_go) {}
        __asm__ volatile("fence rw, rw");
        peek_val = seen == 0 ? *a : 0;
        peek_done = 1;
    }
    if (hart != 0) for (;;) __asm__ volatile("wfi");

    if (link_this_die() != DIE_CPU || (*LINK_INFO & 0xFF) != 3) fail(1);
    const int agi = link_to(DIE_AGI);
    if (link_wait_bell(agi) != 0xA61) fail(2);

    // 1. each stub
    while (!peek_ready) {}
    for (int d = DIE_SUP; d <= DIE_GFX; ++d) {
        const uint64_t at = MBOX + 0x40 * (uint64_t)(d - DIE_SUP);
        volatile uint64_t* a = (volatile uint64_t*)at;
        for (int i = 0; i < 8; ++i) if (a[i] != 0) fail(10);                // now in this L1
        const uint64_t rq[8] = { at, 0, 0x1111, 0, 7, 8, 9, (uint64_t)-1 };
        link_write_line(link_to(d), STUB_RAM + 0x80, rq, ~0UL);
        link_ring(link_to(d), STUB_RAM + 0x80);
        if (link_wait_bell(link_to(d)) != at) fail(11);
        if (a[0] != 0x1111 || a[1] || a[4] != 8 || a[5] != 9 || a[6] != 10 || a[7] != 0) fail(12);
        if (d == DIE_SUP) {
            peek_go = 1;
            while (!peek_done) {}
            if (peek_val != 8) fail(13);                                    // hart 1's L1 too
        }
    }
    puts_("1 both stub dies answer\n");

    // 2. AGI -> 2 -> 3 -> here, and AGI -> 3 -> 2 -> here
    link_ring(agi, CMD(CMD_RING, 0));
    for (int k = 0; k < 2; ++k) {
        const uint64_t at = RING_LINE + 0x40 * (uint64_t)k;
        if (link_wait_bell(link_to(k ? DIE_SUP : DIE_GFX)) != at) fail(20);
        volatile uint64_t* a = (volatile uint64_t*)at;
        for (int i = 0; i < 4; ++i) if (a[4 + i] != 100 * (uint64_t)(i + 1) + (uint64_t)k + 2) fail(21);
    }
    puts_("2 a line went round the package both ways\n");

    // 3. planning on the AGI die
    for (int i = 0; i < NSTATES; ++i) state[i] = (i & 1 ? -1 : 1) * (i * 1009 + 5);
    for (int e = 0; e < NTRANS; ++e) {
        edge[e][0] = (int16_t)(next_rand() % (NSTATES - 15));               // 15 states lead nowhere
        edge[e][1] = (int16_t)(next_rand() % NSTATES);
        add_entry(state[edge[e][0]], e, state[edge[e][1]]);
    }
    link_copy(agi, KB_ENTRIES, entries, ((nentries + 1) * sizeof(kb_entry_t) + 63) / 64);
    link_copy(agi, KB_BUCKETS, buckets, (KB_PRIME * sizeof(uint32_t) + 63) / 64);
    volatile uint64_t* head = (volatile uint64_t*)KB_ANSWER;
    volatile int32_t*  path = (volatile int32_t*)(KB_ANSWER + 64);
    int nfound = 0, longest = 0;
    for (int n = 0; n < SEARCHES; ++n) {
        const int a = (int)(next_rand() % NSTATES), b = n ? (int)(next_rand() % NSTATES) : a;
        const uint64_t job[8] = { (uint32_t)state[a], (uint32_t)state[b], 0, 0, 0, 0, 0, 0 };
        link_write_line(agi, JOB_LINE, job, 0xFFFF);
        link_ring(agi, CMD(CMD_SEARCH, (uint64_t)n));
        if (link_wait_bell(agi) != CMD(CMD_SEARCH, (uint64_t)n)) fail(30);
        const int want = shortest(a, b);
        const int found = (int)((head[0] >> 2) & 1), len = (int)head[1];
        if ((head[0] & 8) || found != (want != 0)) fail(31);
        if (!found) continue;
        if (len != want || path[0] != state[a] || path[len - 1] != state[b]) fail(32);
        for (int i = 0; i + 1 < len; ++i) if (!has_edge(path[i], path[i + 1])) fail(33);
        ++nfound;
        if (len > longest) longest = len;
    }
    if (nfound < 2 || nfound == SEARCHES) fail(34);                         // both answers must occur
    puts_("3 the AGI die searched a Knowledge Bank of "); putu(nentries); puts_(" entries "); putu(SEARCHES);
    puts_(" times: "); putu((uint64_t)nfound); puts_(" paths, longest "); putu((uint64_t)longest); puts_(" states\n");

    // 4. doorbells pile up
    link_ring(agi, CMD(CMD_BELLS, 40));
    const uint64_t t0 = *MTIME;
    while (*MTIME - t0 < 3000) {}
    for (uint64_t i = 0; i < 40; ++i) if (link_wait_bell(agi) != 0x5E0000 + i) fail(40);
    puts_("4 40 doorbells in order\n");

    // 5. a doorbell as an interrupt: PLIC source 2, context 0 (hart 0, M-mode)
    CSRW(mtvec, (uint64_t)&on_trap);
    *(volatile uint32_t*)(0x0C000000UL + 4 * LINK_PLIC_SOURCE) = 1;
    *(volatile uint32_t*)0x0C002000UL = 1u << LINK_PLIC_SOURCE;
    *(volatile uint32_t*)0x0C200000UL = 0;
    *LINK_EN = LINK_EV_BELL(link_to(DIE_SUP));
    CSRS(mie, 1UL << 11);
    CSRS(mstatus, 1UL << 3);
    const uint64_t rq[8] = { MBOX + 0x1000, 0, 0, 0, 0, 0, 0, 0 };
    link_write_line(link_to(DIE_SUP), STUB_RAM + 0xC0, rq, ~0UL);
    link_ring(link_to(DIE_SUP), STUB_RAM + 0xC0);
    while (!irq_word) {}
    CSRC(mstatus, 1UL << 3);
    if (irq_word != MBOX + 0x1000) fail(50);
    puts_("5 doorbell interrupt through the PLIC\n");

    // 6. aimed at the AGI die's test-status device: if it got there the AGI
    //    die would stop with a failure. The AGI die checks its error flag.
    const uint64_t evil[8] = { (66u << 16) | 0x3333, 0, 0, 0, 0, 0, 0, 0 };
    link_write_line(agi, 0x00100000UL, evil, 0xF);
    link_ring(agi, CMD(CMD_STOP, 0));
    if (*LINK_PEND & LINK_EV_ERR) fail(60);
    puts_("CPU die done\n");
    pass();
    return 0;
}
