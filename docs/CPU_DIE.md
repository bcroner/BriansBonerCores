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
   |   one request per L3 slice per cycle; up to 8 stores per cycle,  |
   |   broadcast to every tile (the snoop lanes)                       |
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
| crossbar, snoop network, devices | | 20–30 |
| HBM PHYs, PCIe PHYs, I/O, power grid | | 90–120 |
| **total** | reticle limit 858 | **880–935** |

With the private L2s the die no longer fits the reticle limit: 2 GiB of L3 has to
shrink to about 1.75 GiB (`L3_WAYS` 14), or part of it move to a stacked cache
die. The RTL keeps 2 GiB until that is decided.

The cores are small next to the cache: the same reticle would hold well over
1,000 of them, but they would have nothing to keep them fed. The 2 GiB of L3
gives each core 8 MiB.

## How the cores stay coherent

The L1Ds are write-through (no write-allocate) and the L1Is are read-only, so
memory as seen by the L3 is always current. What has to be kept up to date
is the cores' L1 copies:

- **Stores are broadcast.** The crossbar accepts at most `SNOOP_K` stores per
  cycle (8 at full size), each to a different L3 slice. In the cycle a store
  is accepted it also enters its slice's queue, and it goes out on a snoop
  lane to every tile, where the L1D merges the bytes into a matching line and
  the L1I drops a matching line.
- **One ordering point per line.** Memory is interleaved by 64-byte line over
  the slices, and a slice performs the requests to one line in queue order
  (different lines may overtake each other). A read that reaches the
  slice after a store sees the store; a read that was already in flight when
  the store was broadcast is refilled but not installed (the L1 marks it
  poisoned) and the load misses again.
- **The L2s follow the same lanes.** A core's own store is merged into its L2
  line; anyone else's store, an atomic or a DMA write drops the line. A line that is
  written while its read is in flight is not kept.
- **Reads run in parallel.** Every slice takes one request per cycle, so up
  to 128 requests are accepted per cycle die-wide; only stores share the
  lanes.

The RTL describes this logically: the broadcast reaches every tile in one
cycle. On the real die the snoop lanes are a pipelined tree, and the rule
that keeps the model correct is that every tile sees the lanes and its read
answers through paths of the same delay.

## What the RTL contains

| File | |
|---|---|
| `rtl/cpu_die/cpu_die.sv` | top: tiles, crossbar, L3 slices, devices |
| `rtl/cpu_die/cpu_xbar.sv` | per-slice arbitration, the store lanes, MMIO |
| `rtl/agi/l3_slice.sv` | the L3 slice, shared with the AGI die |
| `rtl/cpu/*` | BriansRISCV; the L1s, the private L2 and the tile take `SNOOP_K` snoop lanes |
| `rtl/common/chip_periph.sv` | boot ROM, CLINT (256 harts), PLIC, UART |
| `rtl/pkg/die_port.sv` | the link port |
| `rtl/pcie/*` | the NVMe drive's root port (`docs/CONTROLLERS.md`) |
| `rtl/pkg/line_arb.sv` | the two share one crossbar port for DMA |

Parameters: `NUM_CORES` (at most 256), `NCH`, `L3_SETS`,
`L3_WAYS`, `SNOOP_K`, `L2_SETS` (0: no L2), `L2_WAYS`, `L2_NMSHR`.

## Verification

| Check | Configuration | Result |
|---|---|---|
| `make cpu-lint-full` | 256 cores, 8 lanes, 128 slices, 2 GiB L3 | clean (10 s; the die around an empty tile, whose body the next line checks) |
| `make cpu-lint` | 8 cores, 2 lanes | clean |
| `hello` | 8 harts | all 8 print in turn |
| `smp_demo` | 8 harts, timer interrupts on hart 0 | 430 primes, 1,148 ticks |
| `coh_test` | 8 harts | token ring of 192 turns, 4 lines of false-shared bytes, 192 16-word messages; 0 errors |
| `coh_test`, memory latency 1, 20, 100, 400 cycles | 8 harts, 2 lanes | 0 errors |
| `coh_test`, one store lane | 8 harts, 1 lane | 0 errors |
| `load_test` | 8 harts | loads that run out of order: aliasing stores, four litmus tests without fences, a lock; 0 errors |
| `make l3-test` | one slice, 3 shapes, 3 seeds | 2.7 million random requests against a reference memory; up to 8 misses in flight |
| `l2_test` | 8 harts | flags and data between cores under eviction and prefetch pressure; 0 errors |
| `nvme_test` | hart 0 and the drive model | identify, queues, random reads and writes, INTx, MSI, DMA window; also with 1 beat in 300 damaged (`make cpu-nvme`) |
| `coh_test` with the snoop disconnected | mutation check | hangs and fails, as it should |
| riscv-tests rv64ui/um/ua/uf/ud/uc/mi/si, and the user-level ones under virtual memory | 8 harts | 236 / 236 (`make cpu-isa`) |
| `amo_test` | 8 harts | AMOADD, LR/SC lock, AMOSWAP lock, .W on both words, AMOOR/MAX/MINU: all exact |
| `priv_test` | hart 0 | PLIC M and S contexts, delegation, Sv39, Svade faults (see `docs/CORE.md`) |

The simulated die uses a 64 KiB L3 so that evictions and refills happen all
the time.

## What stands between this die and a Threadripper-class part

The cores are RV64GC with supervisor mode, Sv39, PMP and a PLIC
(`docs/CORE.md`), each with a 1 MiB L2 that keeps 16 misses in flight and loads
that run out of order, and SMP Linux boots on the die's RTL (`docs/LINUX.md`). What is left for performance, in
order:

1. **Stores.** They retire one at a time at the ROB head and go out one by one. A
   store buffer that merges them, and forwarding from it to loads, is the next
   bottleneck of ordinary code.
2. **Directory coherence.** With write-back L2s the store broadcast gives way
   to a directory at each L3 slice (MESI), which also removes the limit of
   `SNOOP_K` stores per cycle die-wide.
3. **Out-of-order floating point, and vectors (V).** F and D are there, but at
   the ROB head, one at a time. Workstation workloads are largely floating
   point.
