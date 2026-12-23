// The graph engine against RZNAI_AGI.cpp's executeBFS, state for state.
//
// Builds a Knowledge Bank with create_dict_entry's insertion order (ported
// below: each bucket a chain sorted by state, then action; a bucket's own
// sentinel holds state 0 / action 0), with random transitions between
// NSTATES states, negative ones included. Then for SEARCHES (start, goal)
// pairs, some unreachable and some equal, compares the engine's found flag,
// path length and every path state with the C port of executeBFS. Last, a
// search that sees more states than the engine's seen map holds must stop
// with the overflow flag.
#include "brv.h"
#include "agi.h"

#ifndef PRIME
#define PRIME 7919
#endif
#define NSTATES  400
#define NTRANS   1200
#define SEARCHES 40
#define MAXE     (NTRANS + 8)

static uint32_t buckets[PRIME] __attribute__((aligned(64)));   // index of the first entry; 0 = none
static int32_t  sent_init[PRIME], sent_action[PRIME], sent_vect[PRIME];   // the sentinels' own fields
static kb_entry_t entries[MAXE + 1] __attribute__((aligned(64)));
static uint32_t nentries;
static int32_t  states[NSTATES];
static int32_t  path_hw[NSTATES + 2] __attribute__((aligned(64)));
static int32_t  path_sw[NSTATES + 2];

static int64_t kb_bucket(int64_t s, int64_t p) { int64_t b = s % p; return b < 0 ? b + p : b; }

// create_dict_entry (RZNAI_AGI.cpp), on index-linked entries
static void create_dict_entry(int32_t is, int32_t ao, int32_t vs) {
    const uint32_t b = (uint32_t)kb_bucket(is, PRIME);
    // p == 0 is the bucket's sentinel
    uint32_t p = 0;
    for (;;) {
        const uint32_t nx = p ? entries[p].next : buckets[b];
        const int32_t pi = p ? entries[p].init_state : sent_init[b];
        const int32_t pa = p ? entries[p].action : sent_action[b];
        if (!(nx != 0 && (pi < is || (pi == is && pa < ao)))) break;
        p = nx;
    }
    const int32_t pi = p ? entries[p].init_state : sent_init[b];
    const int32_t pa = p ? entries[p].action : sent_action[b];
    if (pi == is && pa == ao) {
        if (p) entries[p].vect_state = vs; else sent_vect[b] = vs;
    } else {
        const uint32_t n = ++nentries;
        entries[n].init_state = is;
        entries[n].action = ao;
        entries[n].vect_state = vs;
        entries[n].next = p ? entries[p].next : buckets[b];
        if (p) entries[p].next = n; else buckets[b] = n;
    }
}

// executeBFS's seen map (bfs_map_*), sized so it never needs to grow here
#define MAPCAP 4096
static int32_t mkey[MAPCAP], mval[MAPCAP];
static uint8_t mused[MAPCAP];
static int mcount;
static int slot(int32_t k) {
    unsigned h = (unsigned)k * 2654435761u;
    h ^= h >> 16;
    int i = (int)(h & (MAPCAP - 1));
    while (mused[i] && mkey[i] != k) i = (i + 1) & (MAPCAP - 1);
    return i;
}
static int find(int32_t k) { int i = slot(k); return mused[i] ? i : -1; }
static void put(int32_t k, int32_t v) { int i = slot(k); if (!mused[i]) { mused[i] = 1; mkey[i] = k; mcount++; } mval[i] = v; }

// executeBFS (RZNAI_AGI.cpp): returns the path length, fills path_sw
static int32_t queue_[NSTATES + 2];
static int sw_bfs(int32_t cur, int32_t goal, int* found_out) {
    for (int i = 0; i < MAPCAP; ++i) mused[i] = 0;
    mcount = 0;
    put(cur, cur);
    int qh = 0, qt = 0;
    queue_[qt++] = cur;
    int found = goal == cur;
    while (qh < qt && !found) {
        const int32_t node = queue_[qh++];
        uint32_t pos = buckets[kb_bucket(node, PRIME)];
        while (pos != 0 && entries[pos].init_state != node) pos = entries[pos].next;
        while (pos != 0 && entries[pos].init_state == node) {
            if (find(entries[pos].vect_state) < 0) {
                put(entries[pos].vect_state, node);
                if (entries[pos].vect_state == goal) { found = 1; break; }
                queue_[qt++] = entries[pos].vect_state;
            }
            pos = entries[pos].next;
        }
    }
    int count = 1;
    if (found) {
        int32_t tr = goal;
        while (tr != cur) {
            int s = find(tr);
            if (s < 0 || count > mcount) { found = 0; count = 1; break; }
            tr = mval[s];
            count++;
        }
    }
    for (int i = 0; i < count; ++i) path_sw[i] = goal;
    if (found) {
        int32_t tr = goal;
        for (int i = count - 1; i >= 0; --i) { path_sw[i] = tr; int s = find(tr); if (s < 0) break; tr = mval[s]; }
    }
    *found_out = found;
    return count;
}

static uint32_t rnd = 2026;
static uint32_t next_rand(void) { rnd = rnd * 1103515245u + 12345u; return rnd >> 8; }

static int hw_bfs(int32_t s, int32_t g, uint64_t* status) {
    *G_START = (uint64_t)(uint32_t)s;
    *G_GOAL = (uint64_t)(uint32_t)g;
    *G_CMD = 1;
    uint64_t st;
    while (!((st = *G_CMD) & 2)) {}
    *status = st;
    return (int)*G_LEN;
}

int main(void) {
    if (CSRR(mhartid) != 0) for (;;) __asm__ volatile("wfi");
    // states: distinct, both signs, some sharing buckets
    for (int i = 0; i < NSTATES; ++i) {
        int32_t v;
        int dup;
        do {
            v = (int32_t)(next_rand() * 2654435761u);
            if (i % 5 == 0) v = (int32_t)((next_rand() % 1000) * PRIME + 3);   // same bucket (3) as others
            if (i % 7 == 0) v = -v;
            dup = v == 0;
            for (int j = 0; j < i && !dup; ++j) dup = states[j] == v;
        } while (dup);
        states[i] = v;
    }
    for (int i = 0; i < NTRANS; ++i) {
        const int32_t a = states[next_rand() % (NSTATES - 40)];     // the last 40 states have no way out
        const int32_t act = (int32_t)(next_rand() % 8);
        const int32_t b = states[next_rand() % NSTATES];
        create_dict_entry(a, act, b);
    }
    puts_("graph engine: "); putu(nentries); puts_(" Knowledge Bank entries over "); putu(NSTATES); puts_(" states\n");
    *G_BUCKETS = (uint64_t)(uintptr_t)buckets;
    *G_PRIME = PRIME;
    *G_ENTRIES = (uint64_t)(uintptr_t)entries;
    *G_PATH = (uint64_t)(uintptr_t)path_hw;
    const uint64_t vcap = *AGI_INFO >> 32;

    int bad = 0, nfound = 0, novf = 0;
    uint64_t t_sw = 0, t_hw = 0;
    for (int n = 0; n < SEARCHES; ++n) {
        int32_t s = states[next_rand() % NSTATES], g = states[next_rand() % NSTATES];
        if (n == 0) g = s;
        int found;
        uint64_t a = *MTIME;
        const int len_sw = sw_bfs(s, g, &found);
        uint64_t b = *MTIME;
        uint64_t st;
        const int len_hw = hw_bfs(s, g, &st);
        uint64_t c = *MTIME;
        if ((uint64_t)mcount * 2 > vcap) {     // more states than the engine's map holds
            novf++;
            if (!(st & 8)) bad++;
            continue;
        }
        t_sw += b - a; t_hw += c - b;
        nfound += found;
        int ok = !(st & 8) && ((st >> 2) & 1) == (uint64_t)found && len_hw == len_sw;
        for (int i = 0; ok && i < len_sw; ++i) ok = path_hw[i] == path_sw[i];
        if (!ok) { bad++; puts_("  search "); putu((uint64_t)n); puts_(" differs\n"); }
    }
    puts_("  "); putu(SEARCHES); puts_(" searches, "); putu((uint64_t)nfound); puts_(" found a path, ");
    putu((uint64_t)novf); puts_(" overflowed the engine's map (checked)\n");
    puts_("  C "); putu(t_sw); puts_(" cycles, engine "); putu(t_hw); puts_(" cycles\n");
    if (bad) fail(2);
    puts_("graph engine matches executeBFS\n");
    pass();
    return 0;
}
