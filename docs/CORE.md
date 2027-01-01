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

## Loads (`load_unit.sv`; CPU die)

A load runs as soon as its address is known, up to two per cycle, and its
value goes to the instructions that wait for it. Up to 64 loads can be done or on
their way before they retire, and finished ones retire ten per cycle with
everything else. Stores, atomics and device accesses still run in program
order at the ROB head.

What makes that safe is one rule: every write performed on the die passes on the
snoop lanes, and each finished load is compared with them until it retires. If
its bytes were written, by an older store of this core or by anybody else, the
ROB performs the load again at the head; if the value changed, everything
younger starts over. So each load retires with the value it would have got at
that moment, and memory accesses appear in program order. That is stronger than
RISC-V asks for, and fences need nothing extra.

Loads wait for an older store that is known to overlap them. Loads that ran
too early once also wait for older stores whose address is not known yet (a table
of 1,024 bits, by pc, cleared every 262,144 cycles). There is no store-to-load
forwarding: the load reads the data after the store has been performed.

A load that is misaligned, outside RAM or not allowed is left to the ROB head,
which takes the trap or does the device access. Changing SUM, MXR, MPRV or MPP
now restarts the instructions after it, since loads behind it may have run
under the old rules. As in every core that runs loads early, loads on a
mispredicted path leave traces in the caches that a timing side channel can see.

`sw/load_test.c` checks this on 8 cores: loads of all sizes that pass
overlapping stores, four litmus tests without fences, and data under a lock. With
the comparison taken out of the RTL it reports thousands of wrong values and
hundreds of forbidden results.

## The private L2 (`l2_cache.sv`; CPU die)

Each core has its own 1 MiB, 8-way L2 for instructions and data, with 16 misses
in flight at once. Lookups go on while misses are out, answers come back in
any order, and a hit takes 2 cycles in the L2. An instruction miss also asks for
the next line. A line that anybody writes while its read is in flight is not
kept, and is not given to a load that came after the write.

`make cpu-bench`, one core, 16 memory channels with 100 cycles of latency,
cycles per access. "In order" is the core before loads ran out of order, with 8
misses in flight:

| | from memory: no L2 | L2, in order | **now** | second pass: no L2 (from the L3) | L2, in order | **now** |
|---|---|---|---|---|---|---|
| 64-bit words in sequence | 16.1 | 3.3 | **1.9** | 3.4 | 3.3 | **1.0** |
| one word per line | 108 | 44 | **8.2** | 6.0 | 5.0 | **1.0** |
| read, add, write back | 18.1 | 5.3 | **3.7** | 5.4 | 5.3 | **2.0** |
| random, address computed | 70 | 29 | **5.8** | 5.8 | 5.0 | **5.0** |
| pointer chase (starts in the L3) | 9.0 | 12.0 | **11.0** | 9.0 | 8.0 | **8.0** |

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
  then an ordinary store: posted, broadcast on a snoop lane, answer 0.
  Otherwise it is answered with 1 at once.
- **AMOs** are performed by the L3 slice that owns the line, as a
  read-modify-write in the order the requests arrive, and are answered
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
| `load_test` | CPU die, 8 harts | pass: no wrong value, no forbidden order |
| `amo_test` | CPU die, 8 harts | pass: AMOADD, an LR/SC lock, an AMOSWAP lock, AMOADD.W on both words of a doubleword, AMOOR / AMOMAX / AMOMINU |

`amo_test` found a livelock, now fixed. While seven cores spin on an AMO, the
line is invalidated over and over, so the lock holder's refill was always
discarded and its load never finished. A refill that an invalidation touches
is still not installed, but the load that asked for it now takes its data
from it.

## Not yet

- Store-to-load forwarding, and more than one store per cycle: stores retire alone.
- Vectors (V), and out-of-order floating point: FP instructions wait for the
  ROB head, so FP code runs at one operation per cycle at best.
- ASIDs, and hardware A/D updates.
- Debug triggers; misaligned loads and stores trap instead of being done in
  hardware.
