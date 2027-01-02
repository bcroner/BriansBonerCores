# The BriansRISCV core in BriansBonerCores

ISA: **RV64GC (IMAFDC) + Zicsr + Zifencei, M, S and U modes, Sv39, PMP**: what
stock 64-bit RISC-V Linux user space is built for. The AGI die builds the same
core with `EXT_A = 0`, because its cluster bus has no atomics.

F, D, C, PMP and the in-core page-table walker come from the controller core of
bcroner/BriansSupercompute, which grew out of this one; the multi-cycle memory
bus, the atomics and the coherent L1s are this repository's.

Atomics, device accesses, CSRs and floating point are performed in order at the
ROB head. On the CPU die loads run ahead of it and stores are written after it
(below); on the AGI die, which has no L2, both are performed there too. Either
way everything stays precise.

## Privilege and CSRs (`rob_640.sv`)

- Modes M, S, U. `mstatus` has SIE, MIE, SPIE, MPIE, SPP, MPP, MPRV, SUM,
  MXR, TVM, TW and TSR, with UXL = SXL = 64; `sstatus` is its S view.
- Trap delegation through `medeleg` and `mideleg` (S software, timer and
  external interrupts); `stvec`, `sepc`, `scause`, `stval`, `sscratch`,
  `sie`, `sip`; `mcounteren` and `scounteren` gate `cycle`, `time` and
  `instret`. `time` reads the CLINT's `mtime`.
- Interrupts in priority order MEI, MSI, MTI, SEI, SSI, STI. M-level
  interrupts are taken in any mode below M or when MIE is set; delegated ones
  never interrupt M-mode, and interrupt S-mode only when SIE is set.
- `SRET`, `SFENCE.VMA` and `WFI` (a no-op). TSR, TVM and TW make SRET,
  `satp` / SFENCE.VMA and WFI trap from S-mode. ECALL raises cause 8, 9 or 11
  by mode. A CSR access from too low a mode is an illegal instruction.
- `satp` takes Bare or Sv39 (no ASIDs). Writing it, SFENCE.VMA, MRET and SRET
  flush the pipeline.
- PMP: 16 entries, 4-byte granularity, OFF / TOR / NA4 / NAPOT, with locking.
  Fetches, data accesses and page-table reads are all checked. S and U modes
  have no access until M-mode grants it.
- Once a load, store or atomic at the head has been sent, the head waits for
  it, even for an interrupt, so an AMO is never performed twice.

## Virtual memory (`tlb_sv39.sv`, and the walker in `rob_640.sv`)

- One 16-entry fully associative TLB for 4 KB, 2 MB and 1 GB pages, with ports
  for fetch, for the second half of an instruction that crosses a page, for the
  ROB head, and for two loads and two stores on their way to it.
- On a miss the walker, at the ROB head, reads the
  PTEs through the L1D, which is kept coherent like any other data (`docs/CPU_DIE.md`).
- Fetch does not walk. When it cannot translate its pc it sends a marker down
  the pipeline; at the head the marker walks, then fetch starts again. So a
  wrong-path fetch never causes a walk or a fault.
- Permissions are checked on every access from the cached PTE bits and the
  current mode, SUM and MXR. MPRV applies MPP to loads and stores.
- A and D are not set by hardware (Svade): a clear A bit, or a store to a
  page with D clear, is a page fault and the OS sets the bit. Linux does this.
- Faults: invalid or reserved PTEs, a misaligned superpage, a non-canonical
  address, permissions, or a page table outside memory (access fault).
- SFENCE.VMA and writes to `satp` flush the TLB.

## Compressed instructions (`fetch_10wide.sv`, `l1i_cache.sv`)

Fetch parses 16- and 32-bit instructions out of up to 11 words per cycle and
expands the short ones, so the rest of the core sees 32-bit instructions and a
length. A 32-bit instruction may run into the next cache line or page: the L1I
has a second port for its upper half, and both halves are translated and
checked on their own.

## Loads and stores (`load_unit.sv`; CPU die)

**Loads** run as soon as their address is known, up to two per cycle, and their
values go to the instructions that wait for them. Up to 128 loads can be done or on
their way before they retire.

**Stores** are translated and checked as soon as their address is known, also two
per cycle. They retire without waiting for memory, in the same groups of ten
as everything else (one FP store per group), and stay in the 64-entry store
queue until they are written: the retired part of that queue is the store
buffer. It is emptied in program order, two writes per cycle, into the core's
own L2. The second write of a cycle goes only together with the first, and only
into a line the core owns and is not being asked to give back; otherwise it is
the first write of the next cycle. For the first write the core first becomes the owner of the line (`docs/CPU_DIE.md`), and
it asks for that as soon as the store's address is known, long before the store
retires. Up to eight
neighbours that write the same doubleword go as one write.

**Forwarding.** A load looks at all older stores in the queue. If the youngest one
that overlaps it holds all its bytes, the load takes them from there. If that
store holds only some of them, the load waits until it is written. Addresses are
compared as physical ones, so two virtual addresses of one word work.

Two checks keep early loads right; a load that fails one is read again at the
ROB head, and if the value changed, everything younger starts over:

- When somebody else writes a line that this core may hold, the die's directory
  tells the core to drop it (`docs/CPU_DIE.md`). Finished loads from that line
  are marked until they retire.
- A load that has its value from a store was never read from a line. When that
  store is written and neither the L1D nor the L2 holds the line, the load is marked too:
  nobody would tell this core about a later write to it.
- When a store's address becomes known, the younger loads that went ahead are
  compared with it before that store may retire.

A load that once went ahead of a store it needed waits the next time for the store
that is as many stores back (a table of 1,024 entries by pc, cleared every
262,144 cycles).

**Memory order.** Loads stay in order with each other, and so do stores. What is new
with the store buffer is that **a load may pass an older store to another
address**, as on x86 (total store order). RISC-V allows that and more, so correct
RISC-V software is unaffected, but code that used to get away without a fence
between a store and a later load now needs one. `FENCE` with W before and R after,
atomics, device accesses, page-table walks, `FENCE.I`, `SFENCE.VMA` and writes to
`satp` wait until the buffer is empty.

A load or store that is misaligned, outside RAM or not allowed is left to the ROB
head, which takes the trap or does the device access. Changing SUM, MXR, MPRV or
MPP restarts the instructions after it, since those behind it may have been
checked under the old rules. As in every core that runs loads early, loads on a
mispredicted path leave traces in the caches that a timing side channel can see.

Two programs check this on 8 cores. `sw/load_test.c`: loads that pass overlapping
stores, litmus tests, and data under a lock. `sw/store_test.c`: every store size
against every load size, also through two virtual addresses of one word; FP
stores; a full buffer; and litmus tests in which a load must be seen to pass a
store without a fence, and must never with one. Six versions of the RTL with one
rule broken on purpose were tried, and each fails: no check when a store's address
becomes known, `FENCE` that does not wait, forwarding from a store that holds only
some of the bytes, comparing virtual addresses only, joining stores to different
words, and (before this unit had a store buffer) no comparison with the snoop lanes.

## The private L2 (`l2_cache.sv`; CPU die)

Each core has its own 1 MiB, 8-way L2 for instructions and data, with 16 misses
in flight at once. Lookups go on while misses are out, answers come back in
any order, and a hit takes 2 cycles in the L2. An instruction miss also asks for
the next line. A line that anybody writes while its read is in flight is not
kept, and is not given to a load that came after the write.

`make cpu-bench`, one core, 16 memory channels with 100 cycles of latency,
cycles per element. "Early loads" is the core with out-of-order loads but without
the store buffer:

| | from memory: early loads | **now** | second pass, from the L2: early loads | **now** |
|---|---|---|---|---|
| 64-bit words in sequence | 1.9 | **1.9** | 1.0 | **1.0** |
| one word per line | 8.1 | **8.2** | 1.0 | **1.0** |
| read, add, write back | 3.7 | **3.6** | 2.0 | **1.0** |
| write 64-bit words | 2.0 | **1.05** | 2.0 | **1.0** |
| write 64-bit words, four stores per round of the loop | | **0.5** | | **0.5** |
| write bytes | 2.0 | **2.0** (1.0 where the loop sat before a loop was added to the program) | 2.0 | **1.0** |
| save four words, work, restore them | 10.9 | **7.0** | 10.9 | **7.0** |
| add one to a counter in memory | 5.0 | **4.0** | 5.0 | **4.0** |
| random, address computed | 5.8 | **5.8** | 5.0 | **5.0** |
| pointer chase (starts in the L3) | 11.0 | **11.0** | 8.0 | **8.0** |

With one write per cycle the loop with four stores per round took 1.0. The
loops with one store per round are bound by one taken branch per cycle.

The same loops on the first core, which did all of it in order, took 3.3, 44,
5.3 (the first three), 29 and 12 (the last two) cycles from memory.

A pointer chase cannot overlap its loads, so it gains nothing; coming from the
L3 it pays 2 cycles for the L2 lookup. Random reads that hit are held
up by the multiplications that compute their addresses.

## Floating point (`fpu.sv`)

Single and double precision with fused multiply-add, all five rounding modes,
exception flags and subnormals. Everything takes one cycle at the head except
division and square root (about 65). `mstatus.FS` gates it, so Linux saves FP
state only for processes that use it.

## Atomics

The cores send LR, SC and AMOs uncached, with their funct5, to the CPU die's
crossbar (`cpu_xbar.sv`):

- **LR** is a read that sets the core's reservation on its line when the
  crossbar accepts it.
- **SC** succeeds if the reservation still holds when it is accepted. It is
  then a store: posted, answer 0. Every core that holds the line drops it, this
  one included.
  Otherwise it is answered with 1 at once.
- **AMOs** are performed by the L3 slice that owns the line, as a
  read-modify-write in the order the requests arrive, and are answered
  with the old value. Every core that holds the line, the one that asked
  included, drops it as the AMO is accepted.
- An accepted store or AMO to a reserved line clears the reservation.

## Devices

- **PLIC** at 0x0C00_0000 (standard layout): 32 sources and two contexts per
  hart (M, S). Source 1 is the UART, source 2 the package link port
  (`docs/LINKS.md`), 3–31 are free.
- **UART:** a 16550-style UART with a 16-byte receive FIFO and
  received-data and transmitter-empty interrupts.
- **CLINT** as before; `mtime` also drives the cores' `time` CSR.

## Verification

| Test | Where | Result |
|---|---|---|
| riscv-tests rv64ui, rv64um, rv64ua, rv64uf, rv64ud, rv64uc, rv64mi, rv64si (-p) | CPU die, 8 harts | pass |
| rv64ui, um, ua, uf, ud, uc under virtual memory (-v: an S-mode kernel demand-pages the test, which runs in U-mode; the other harts hammer memory with AMOs) | CPU die | pass |
| the same without rv64ua | AGI die | pass |
| `priv_test` | CPU die | pass: PLIC in the M context, threshold masking; delegation to S-mode; Sv39 with superpages and a 3-level walk; an A-bit fault fixed and retried; an unmapped page; a PLIC interrupt in the S context under translation; ECALL back to M |
| `load_test` | CPU die, 8 harts | pass: no wrong value, no forbidden order |
| `store_test` | CPU die, 8 harts | pass: forwarding, aliases, a full buffer, fences |
| `dir_test` | CPU die, 8 harts | pass: invalidations reach the cores that hold a line (`docs/CPU_DIE.md`) |
| `amo_test` | CPU die, 8 harts | pass: AMOADD, an LR/SC lock, an AMOSWAP lock, AMOADD.W on both words of a doubleword, AMOOR / AMOMAX / AMOMINU |

`amo_test` found a livelock, now fixed. While seven cores spin on an AMO, the
line is invalidated over and over, so the lock holder's refill was always
discarded and its load never finished. A refill that an invalidation touches
is still not installed, but the load that asked for it now takes its data
from it.

## Not yet

- More than two writes per cycle out of the store buffer, and taking a load's bytes
  from several stores at once.
- A loop of one store and one taken branch runs at one round per cycle, and in
  some placements of the code at two cycles per round (seen in `make cpu-bench`
  for the byte loop, also before the second write was added): the front end, not
  the store buffer, is the limit there.
- Vectors (V), and out-of-order floating point: FP instructions wait for the
  ROB head, so FP code runs at one operation per cycle at best.
- ASIDs, and hardware A/D updates.
- Debug triggers; misaligned loads and stores trap instead of being done in
  hardware.
