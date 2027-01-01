// What the package test and the AGI die's firmware agree on.
#pragma once
#define AGI_RAM     0x90000000UL             // buffers in the AGI die's memory: open to the CPU die
#define CPU_CLOSED  0xA0000000UL             // a line of the CPU die's memory that is open to nobody
#define CPU_OPEN    0xA0000040UL             // one that the AGI die may read
#define PROBE       1UL
#define PROBE_OPEN  2UL
#define FAULT_BELL  (0xFAUL << 56)
