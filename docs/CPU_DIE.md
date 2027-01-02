# BriansRISCV-256 CPU die

The CPU die of a BriansBonerCores package: 256 BriansRISCV cores, 2 GiB of
L3, 32 GB of memory behind 128 pseudo-channels, and the links to the other
three dies. Linux boots here; the AGI, BriansArch and Supercompute dies are
its PCIe peers (`docs/PACKAGE.md`).

```
   +------------------------------------------------------------------+
   |  256 tiles: BriansRISCV core + 32 KB L1I + 8 KB L1D + 1 MiB L2,  |
   |  each with its own crossbar port                                  |
   |      |  |  |  |  ...                          ...  |  |  |  |     |
   |  ====================== cpu_xbar ===============================  |
   |   one request per L3 slice per cycle, stores included; each      |
   |   slice's directory tells the tiles that hold a line to drop it  |
   |      |      |      |      ...      |      |      |                |
   |   L3 slice x 128 (16 MiB each, 16-way, write-back)  = 2 GiB       |
   |      |      |      |      ...      |      |      |                |
   |   128 memory pseudo-channels: 4 x 8 GB HBM, or LPDDR5X            |
   |   CLINT (256 harts), UART, boot ROM                               |
   |   link port to the other three dies (docs/LINKS.md); NVMe port    |
   +------------------------------------------------------------------+
```

## Area

| Block | Basis | mm² at N2 |
|---|---|---|
| 256 cores with L1s | ~63 M transistors each (BriansChip estimate: the 640-entry ROB is most of it), 16.1 B in all, at 170–200 M/mm² | 80–95 |
| L3, 2 GiB | 17.2 Gb at ~28 Mb/mm² usable (as on the AGI die) | ~615 |
| 256 L2s, 1 MiB each | 2.15 Gb at the same density | ~75 |
| coherence directory: 128 × 32,768 entries of 267 bits | 1.12 Gb at the same density | ~40 |
| crossbar, invalidation network, devices | | 20–30 |
| HBM PHYs, PCIe PHYs, I/O, power grid | | 90–120 |
| **total** | reticle limit 858 | **920–975** |

With the private L2s and the directory the die no longer fits the reticle limit:
2 GiB of L3 has to shrink to 1.5–1.75 GiB (`L3_WAYS` 12 to 14), or part of it move
to a stacked cache die. The RTL keeps 2 GiB until that is decided. The directory
keeps one bit per core in each entry; an encoding that names a few cores and
falls back to groups would be a fraction of that size.

The cores are small next to the cache: the same reticle would hold well over
1,000 of them, but they would have nothing to keep them fed. The 2 GiB of L3
gives each core 8 MiB.

## How the cores stay coherent

A core writes a line in its own L2 once it owns the line; until it writes the
line back, the L3 may be behind. What keeps everybody's view right:

- **A directory at each L3 slice** (`coh_dir.sv`) holds, for each line, one bit per
  core (this core may have the line) and whether that core is its owner. A
  core's bit is set when the crossbar accepts its read of the line.
- **To write, a core becomes the owner.** It asks the crossbar, with the line
  read if it has not got the line and without if it has. All other cores are
  taken out of the entry and told to drop the line in that cycle. From then on the
  core's stores to the line are written into its L2 and go nowhere else.
- **Whoever wants an owned line waits for the owner.** The request is not
  accepted; the owner is told to write the line back (a recall) and does so
  with one whole-line write, which ends its ownership. It keeps a copy if the
  other one only reads. Before that it may write the store its store buffer is
  waiting with, once, so that every owner gets something done.
- **A recall that the owner has noted is carried out even if nobody asks
  again.** The owner may write one more store into a recalled line; the next
  one waits for the write-back, and puts the line into the recall queue itself if
  it is not there (the queue holds 2, and a line whose read for ownership was
  still under way when the recall came is not in it). Without that the core
  stopped for ever when whoever wanted the line no longer did; SMP Linux ran
  into it once stores were written two per cycle.
- **An owned line that has to make room in the L2** goes to a write-back buffer
  (16 lines) and from there to the L3.
- **Contended lines are not owned.** A core notes the last 16 lines that were
  recalled from it. Stores to those go to the crossbar as they are: the slice
  writes the L3 and the other holders drop the line. So cores that pass a line
  back and forth, or write different bytes of it, do not move the whole line
  for every store.
- **A tile takes `INV_K` invalidations or recalls per cycle** (2). A request whose
  invalidations do not all fit waits a cycle; the slices take turns to go first.
- **One ordering point per line.** Memory is interleaved by 64-byte line over
  the slices, and a slice performs the requests to one line in queue order
  (different lines may overtake each other). A read that was under way when its
  core was told to drop the line is answered but not kept.
- **Store order.** A store is performed when its owner writes it, or when the
  crossbar accepts it; either way nobody else has the line at that moment, and a
  core performs its stores in program order. That is what total store order
  needs (`docs/CORE.md`).
- **Atomics and DMA** are performed at the L3 slice: an owner writes the line
  back first, and every core drops it, the one that asked included.
- **A full directory set.** The directory has as many entries as the L2s have
  lines (32,768 per slice, 8 ways). A read that needs an entry in a full set
  takes another line's, and the cores that had that line drop it (an owner
  writes it back first).
- **A bit means "may have".** A core that has replaced the line in its caches
  keeps its bit until the next write to the line, and is then told to drop a
  line it no longer has.

What it buys: a store to a line the core owns is a write into its own L2, so
stores by different cores do not wait for each other at all. `make cpu-bench`,
8 cores that each fill an array of their own, 8 slices: 5.7 stores per cycle
die-wide. Without ownership, with every store going to its slice, it was 4.2,
and with the earlier broadcast on 2 lanes 2.0.

Lines that several cores write or pass around are where it does not help:
`coh_test`, which is all hand-offs and falsely shared bytes, takes 32,615
cycles, as it did with the directory alone (31,790). Under the broadcast, which
updated every L1D copy in place, it took 20,332.

The RTL describes this logically: the directory is read and the invalidations
arrive in the cycle of acceptance. On the real die both are pipelined, and the
rule that keeps the model correct is that a tile sees its invalidations and its
read answers through paths of the same delay.

## What the RTL contains

| File | |
|---|---|
| `rtl/cpu_die/cpu_die.sv` | top: tiles, crossbar, L3 slices, devices |
| `rtl/cpu_die/cpu_xbar.sv` | per-slice arbitration, invalidations, atomics, MMIO |
| `rtl/cpu_die/coh_dir.sv` | the directory of one slice |
| `rtl/agi/l3_slice.sv` | the L3 slice, shared with the AGI die |
| `rtl/cpu/*` | BriansRISCV, the L1s, the private L2 and the tile, which takes `INV_K` invalidations per cycle |
| `rtl/common/chip_periph.sv` | boot ROM, CLINT (256 harts), PLIC, UART |
| `rtl/pkg/die_port.sv` | the link port |
| `rtl/pcie/*` | the NVMe drive's root port (`docs/CONTROLLERS.md`) |
| `rtl/pkg/line_arb.sv` | the two share one crossbar port for DMA |

Parameters: `NUM_CORES` (at most 256), `NCH`, `L3_SETS`,
`L3_WAYS`, `INV_K`, `DIR_SETS` (0: sized to the L2s), `DIR_WAYS`, `L2_SETS` (0: no L2),
`L2_WAYS`, `L2_NMSHR`.

## Verification

| Check | Configuration | Result |
|---|---|---|
| `make cpu-lint-full` | 256 cores, 128 slices with their directories, 2 GiB L3 | clean (10 s; the die around an empty tile, whose body the next line checks) |
| `make cpu-lint` | 8 cores | clean |
| `hello` | 8 harts | all 8 print in turn |
| `smp_demo` | 8 harts, timer interrupts on hart 0 | 430 primes, 1,148 ticks |
| `coh_test` | 8 harts | token ring of 192 turns, 4 lines of false-shared bytes, 192 16-word messages; 0 errors |
| `coh_test`, memory latency 1, 20, 100, 400 cycles | 8 harts | 0 errors |
| `dir_test` | 8 harts | readers that must never see a line behind a flag; a load that has its value from its own store while another core writes the line; arrays larger than the L2 filled by all harts at once; a block of 64 lines that the harts rewrite in turn while the others read it; 0 errors |
| `make cpu-dir`: `coh_test`, `l2_test`, `load_test`, `dir_test`, `amo_test` | 8 harts, a directory of 2 lines per slice, 1 invalidation per tile and cycle | 0 errors; every read takes a line away from somebody |
| `load_test` | 8 harts | loads that run out of order: aliasing stores, litmus tests, a lock; 0 errors |
| `store_test` | 8 harts | store-to-load forwarding for all sizes, aliases, FP, a full buffer, what fences must stop; 0 errors |
| `make l3-test` | one slice, 3 shapes, 3 seeds | 2.7 million random requests against a reference memory; up to 8 misses in flight |
| `l2_test` | 8 harts | flags and data between cores under eviction and prefetch pressure; 0 errors |
| `nvme_test` | hart 0 and the drive model | identify, queues, random reads and writes, INTx, MSI, DMA window; also with 1 beat in 300 damaged (`make cpu-nvme`) |
| ten versions with one rule broken | mutation check, 4 harts | nine fail; no test catches the tenth yet (loads not told when a recalled line is finally given up, a window of a few cycles). The directory: no invalidation on a store; none when an entry is replaced; reads not entered; an atomic that leaves its own core's copy; a forwarded load that stays when its line is not held. Ownership: requests that do not wait for the owner; a store written in the cycle its line is written back; no write-back of a line that makes room; a new owner that does not make the others drop the line |
| riscv-tests rv64ui/um/ua/uf/ud/uc/mi/si, and the user-level ones under virtual memory | 8 harts | 236 / 236 (`make cpu-isa`) |
| `amo_test` | 8 harts | AMOADD, LR/SC lock, AMOSWAP lock, .W on both words, AMOOR/MAX/MINU: all exact |
| `priv_test` | hart 0 | PLIC M and S contexts, delegation, Sv39, Svade faults (see `docs/CORE.md`) |

The simulated die uses a 64 KiB L3 so that evictions and refills happen all
the time.

## What stands between this die and a Threadripper-class part

The cores are RV64GC with supervisor mode, Sv39, PMP and a PLIC
(`docs/CORE.md`), each with a 1 MiB L2 that keeps 16 misses in flight loads
that run out of order and a store buffer that forwards to them, and SMP Linux boots on the die's RTL (`docs/LINUX.md`). What is left for performance, in
order:

1. **Ownership granted with a read when nobody else has the line,** so that
   reading and then writing it takes one request. (A core writes two stores per
   cycle into lines it owns, `docs/CORE.md`.)
2. **Out-of-order floating point, and vectors (V).** F and D are there, but at
   the ROB head, one at a time. Workstation workloads are largely floating
   point.
