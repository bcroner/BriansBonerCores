# The BriansRISCV core in BriansBonerCores

ISA: **RV64GC (IMAFDC) + Zicsr + Zifencei, M, S and U modes, Sv39, PMP**: what
stock 64-bit RISC-V Linux user space is built for. The AGI die builds the same
core with `EXT_A = 0`, because its cluster bus has no atomics.

F, D, C, PMP and the in-core page-table walker come from the controller core of
bcroner/BriansSupercompute, which grew out of this one; the multi-cycle memory
bus, the atomics and the coherent L1s are this repository's.

Loads, stores, atomics, CSRs and floating point are performed in order at the
ROB head, so everything stays precise.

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
  for fetch, for the second half of an instruction that crosses a page, and for
  the ROB head.
- Data addresses are translated at the head. On a miss the walker reads the
  PTEs through the L1D, which the store snoops keep current.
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

## The private L2 (`l2_cache.sv`, `load_touch.sv`; CPU die)

Each core has its own 1 MiB, 8-way L2 for instructions and data, with 8 misses
in flight at once. Lookups go on while misses are out, answers come back in
any order, and a hit takes 2 cycles in the L2.

The core still performs its loads in program order at the head of the ROB, so
a load on its own could only ever cause one miss. What fills the 8 slots is
that addresses are known long before: when a load's address is computed, out of
order, up to 640 instructions ahead, `load_touch.sv` sends it to the L2 as a
hint. The line is on its way, or there, when the load gets its turn. Hints
are translated and checked like loads but never fault, and give way to real
misses. An instruction miss also asks for the next line.

Prefetched data must not make loads look reordered to another core. A line that
anybody writes while its read is in flight is not kept, and a load that comes
later asks again.

`make cpu-bench`, one core, 16 memory channels with 100 cycles of latency,
cycles per access:

| | from memory, no L2 | from memory, with L2 | second pass, no L2 (from the L3) | second pass, with L2 |
|---|---|---|---|---|
| 64-bit words in sequence | 16.1 | 3.3 | 3.5 | 3.3 |
| one word per line | 108 | 44 | 7.0 | 5.0 |
| read, add, write back | 18.1 | 5.3 | 5.5 | 5.3 |
| random, address computed | 71 | 29 | 6.8 | 5.0 |
| pointer chase (starts in the L3) | 10.0 | 12.0 | 10.0 | 8.0 |

The pointer chase shows the price: a load that has to go to the L3 pays for the
L2 lookup, 2 cycles here. With one core the L3 is close and idle; the L2's
second job, keeping 256 cores off the crossbar, does not show in this test.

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
  then an ordinary store: posted, broadcast on a snoop lane, answer 0.
  Otherwise it is answered with 1 at once.
- **AMOs** are performed by the L3 slice that owns the line, as a
  read-modify-write in its one-request-at-a-time pipeline, and are answered
  with the old value. At most one AMO is accepted per cycle die-wide; its line
  is invalidated in every L1 as it is accepted.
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
| `amo_test` | CPU die, 8 harts | pass: AMOADD, an LR/SC lock, an AMOSWAP lock, AMOADD.W on both words of a doubleword, AMOOR / AMOMAX / AMOMINU |

`amo_test` found a livelock, now fixed. While seven cores spin on an AMO, the
line is invalidated over and over, so the lock holder's refill was always
discarded and its load never finished. A refill that an invalidation touches
is still not installed, but the load that asked for it now takes its data
from it.

## Not yet

- Loads that execute out of order: they are issued early to the L2 but wait for the
  ROB head for their data, one at a time through the L1D, which has one miss
  in flight.
- Vectors (V), and out-of-order floating point: FP instructions wait for the
  ROB head, so FP code runs at one operation per cycle at best.
- ASIDs, and hardware A/D updates.
- Debug triggers; misaligned loads and stores trap instead of being done in
  hardware.
