# BriansAGIOptimizer die

The AGI die runs the AGI part of BDECAD: the RZNAI_AGI integer network and
its Knowledge Bank, plus the BFS planner (`include/state_graph_agi.hpp` in
bcroner/BDECAD). Almost all of the die is L3.

```
            +-------------------------------------------------------------+
            |  4 x BriansRISCV (L1I + L1D)      RZN engine    graph engine |
            |        |                       (4 lanes,       (BFS over   |
            |        |                        8 acc banks)    the KB)    |
            |        +-------------+--------------+---------------+      |
            |                      chip_fabric (address-interleaved)     |
            |   +------+------+------+------ ... ------+------+          |
            |   | L3   | L3   | L3   | L3          L3  | L3   |  x128    |
            |   |slice |slice |slice |slice       slice|slice |  20 MiB  |
            |   +--+---+--+---+--+---+--+--- ... --+---+--+---+  each    |
            |      |      |      |      |          |      |             |
            |   128 HBM pseudo-channels (4 x 8 GB stacks)                |
            |   link port to the other dies (LINKS.md); NVMe port (IP)    |
            +-------------------------------------------------------------+
```

## How much L3 fits

On an N2-class process, high-density SRAM macros give about 38 Mb/mm² for the
bit cells and arrays; after tags, ECC, redundancy and the slice controllers it
is about 28 Mb/mm² of usable data.

| Block | Area (mm²) |
|---|---|
| 4 BriansRISCV cores + L1s | ~2 |
| RZN engine (4 lanes, 8 × 1024 × 32-bit accumulator banks) | ~5 |
| graph engine | ~5 |
| HBM PHYs (4 stacks), 3 × PCIe x16 + x4 PHYs, I/O ring, power grid | 90–150 |
| **L3** | **700–750** |
| total (reticle limit) | 858 |

700–750 mm² × 28 Mb/mm² ≈ 19.6–21 Gb ≈ **2.5 GB of L3**. The RTL uses
128 slices × 16,384 sets × 20 ways × 64 B = **2.5 GiB**. A second SRAM die
stacked on top (hybrid bonding, as in stacked-cache CPUs) would add about
another 2.5 GB.

Why spend it on L3: the RZNAI reference network (16 inputs × 7 quantization
levels, 16 hidden layers of 224 neurons) is about 3.3 MB of weights and
targets. The Knowledge Bank is what grows: every learned transition is an
entry of 12–24 B, so 2.5 GB keeps on the order of 100 million transitions on
chip, and BFS over them runs at L3 latency instead of HBM latency.

## Blocks

### CPU cluster
Four BriansRISCV cores (RV64IMFDC + Zicsr/Zifencei with M/S/U modes, Sv39 and PMP, out of order; no atomics on this die) with their own
L1I and L1D, unchanged from BriansChip. They boot from the ROM at 0x1000, run
the OS-side code and drive the engines through memory-mapped registers.

### L3 (`rtl/agi/l3_slice.sv`)
One write-back, write-allocate slice per HBM pseudo-channel, on the memory side
of the fabric, so the CPU, RZN lanes and graph engine always agree on memory.
Set-associative with round-robin replacement; a dirty victim is written to HBM
first; a full-line write skips the fetch. Up to 8 misses are in flight per slice,
and hits and other misses go on meanwhile (`make l3-test`). When a non-CPU master writes a line,
the fabric invalidates it in the CPU L1s (as in BriansChip).

### RZN engine (`rtl/agi/rzn_engine.sv`)
Runs RZNAI_AGI's layers exactly as `RZNAI_AGI.cpp` does, bit for bit:

- **forward**: for each source neuron that fired, add each of its connection
  weights into the target's sum; a neuron fires when its sum is ≥ 0. The four
  lanes stream connection lines from L3; rows of sources that did not fire are
  skipped. Sums go into 8 accumulator banks so additions to the same target in
  one cycle never collide; a reduction step adds the banks.
- **reinforce / disincentive**: `w += fired(target) ? amt : -amt` (or the
  opposite) for every connection of a firing source.
- **decay** (every 1,048,576 cycles in RZNAI_AGI): `w /= 2`, rounding toward
  zero; a weight that reaches 0 gets a new target and weight from the
  `rzn_seed` hash, with the same seeds and salts as the C++.

A layer is described by a 64-byte descriptor in memory (base address, source
count and fan-out, target count and stride, source and destination firing
buffers, seed base, salts); the CPU writes the descriptor address, layer count,
amount and cycle, then the command.

### Graph engine (`rtl/agi/graph_engine.sv`)
`executeBFS` over the Knowledge Bank in memory: the bucket array (chained hash,
`state % prime` with negative states fixed up, sorted chains), breadth-first
from START to GOAL with an on-chip visited map of VCAP entries (65,536 at full
size), then the path walked back and written to memory. It reports found, path
length and states visited, and flags overflow when the map would be more than
half full (the CPU then runs that search in software).

## Register map (base 0x2000_0000)

| Offset | Name | |
|---|---|---|
| 0x000 | INFO | [15:0] RZN neurons per layer, [23:16] accumulator banks, [31:24] lanes, [63:32] graph map entries |
| 0x010 | IRQ_EN | bit 0 RZN done, bit 1 graph done |
| 0x018 | IRQ_PEND | write 1 to clear |
| 0x020 | HART_IRQ | which hart takes the interrupt |
| 0x100 | RZN_DESC | address of the first layer descriptor |
| 0x108 | RZN_NLAYERS | |
| 0x110 | RZN_AMT | reward / decay amount |
| 0x118 | RZN_CYCLE | cycle counter for reseeding |
| 0x120 | RZN_CMD | write 1 forward, 2 reinforce, 3 decay; read bit 0 busy, bit 1 done |
| 0x128 | RZN_FIRESEL | which firing buffer 0x200 reads |
| 0x200+8w | RZN_FIRE | input bits (write, while idle) / firing bits (read) |
| 0x800 | G_BUCKETS | bucket array address |
| 0x808 | G_PRIME | |
| 0x810 | G_ENTRIES | entry array address |
| 0x818 / 0x820 | G_START / G_GOAL | |
| 0x828 | G_PATH | where to write the path |
| 0x830 | G_CMD | write 1 to start; read busy, done, found, overflow |
| 0x838 / 0x840 | G_LEN / G_VISITED | |

`sw/agi.h` has the macros and structures.

## Verification

`make agi-test` runs (and `make test` runs it with everything else):

- **agi-lint** of the whole die with every Verilator warning on, in the small
  configuration. `make agi-lint-full` does the same at full size: 128
  channels, 2.5 GiB of L3, 1,024-neuron layers, 65,536-entry graph map.
- **agi-sim**: a simulator with 4 full cores, 4 HBM channels, 256 KiB of L3, and
  an HBM timing model per channel.
- **agi-sw**: `hello` and `smp_demo` on 4 harts; `rzn_test`, which builds the same
  network twice, runs it through 3 + 16 rounds (reward, disincentive, then
  decays that reseed weights) in C and on the engine, and checks every firing
  bit, weight and target; `kb_test`, which builds a 1,200-entry Knowledge Bank
  over 400 states (negative states, shared buckets, dead ends) and checks 40
  searches against a C port of `executeBFS`, including overflow.
- **agi-isa**: the official riscv-tests (rv64ui, um, uf, ud, uc, mi, si; -p and,
  for the user-level ones, -v under virtual memory) through the L1s, L3 and HBM model:
  198 of 198 pass.

Results are in the README.
