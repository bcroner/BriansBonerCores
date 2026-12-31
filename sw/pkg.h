// What the two programs of the package test agree on (pkg_cpu.c, pkg_agi.c).
#pragma once
#include <stdint.h>
#include "link.h"

#define DIE_CPU 0
#define DIE_AGI 1
#define DIE_SUP 2
#define DIE_GFX 3

// Mailboxes, at the same place in every die's memory, above any program. The
// die stubs' memory is only 256 lines, so theirs are at its start.
#define MBOX          0x80800000UL
#define STUB_RAM      0x80000000UL

#define KB_PRIME      211
#define KB_MAX        1024
#define KB_BUCKETS    (MBOX + 0x10000)      // on the AGI die: uint32_t[KB_PRIME]
#define KB_ENTRIES    (MBOX + 0x20000)      // on the AGI die: kb_entry_t[KB_MAX]
#define KB_ANSWER     (MBOX + 0x30000)      // on the CPU die: one line, then the path
#define RING_LINE     (MBOX + 0x100)

// doorbell words from the CPU die to the AGI die: [63:56] command
#define CMD_SEARCH    1UL                   // start and goal are in the job line; answered with the same word
#define CMD_BELLS     2UL                   // answer with [15:0] doorbells, one after another
#define CMD_RING      3UL                   // send a line round the package both ways
#define CMD_STOP      4UL
#define CMD(c, x)     (((c) << 56) | (x))
#define JOB_LINE      (MBOX + 0x40)         // on the AGI die: {start, goal}
