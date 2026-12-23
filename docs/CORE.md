# The BriansRISCV core in BriansBonerCores

ISA: **RV64IMA + Zicsr + Zifencei, M, S and U modes, Sv39**. That is the set
Linux needs, apart from floating point (F/D, which Linux can do without with a
soft-float userland, and which come later). The AGI die builds the same core
with `EXT_A = 0`, because its cluster bus has no atomics; it has the
privilege modes and the MMU.

Everything is done in order at the ROB head, so it stays precise.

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
- No PMP: the PMP CSRs read zero. `menvcfg` and `senvcfg` read zero.
- Once a load, store or atomic at the head has been sent, the head waits for
  it, even for an interrupt, so an AMO is never performed twice.

## Virtual memory (`mmu.sv`, in the tile)

- A 16-entry ITLB in front of the L1I and a 16-entry DTLB in front of the
  L1D, both fully associative, holding 4 KB, 2 MB and 1 GB pages.
- One hardware page-table walker shared by both, reading PTEs with 8-byte
  uncached reads through the tile's bus, so it sees every store the cores
  have made. Data misses are walked first.
- Permissions are checked on every access from the cached PTE bits and the
  current mode, SUM and MXR. MPRV applies MPP to loads and stores.
- A and D are not set by hardware (Svade): a clear A bit, or a store to a
  page with D clear, is a page fault and the OS sets the bit. Linux does
  this.
- Faults: invalid or reserved PTEs, a misaligned superpage, a non-canonical
  address, or permissions. Instruction faults reach the ROB as a fault uop,
  and fetch then waits for the flush.
- SFENCE.VMA flushes both TLBs and discards a walk in progress.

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
  hart (M, S). Source 1 is the UART; sources 2–31 come from the package's
  other dies.
- **UART:** a 16550-style subset (transmit, IER, IIR, LSR) with a
  transmitter-empty interrupt.
- **CLINT** as before; `mtime` also drives the cores' `time` CSR.

## Verification

| Test | Where | Result |
|---|---|---|
| riscv-tests rv64ui, rv64um, rv64ua, rv64mi, rv64si (-p) | CPU die, 8 harts | pass |
| rv64ui, rv64um, rv64ua under virtual memory (-v: an S-mode kernel demand-pages the test, which runs in U-mode; the other harts hammer memory with AMOs) | CPU die | pass |
| the same without rv64ua | AGI die | pass |
| `priv_test` | CPU die | pass: PLIC in the M context, threshold masking; delegation to S-mode; Sv39 with superpages and a 3-level walk; an A-bit fault fixed and retried; an unmapped page; a PLIC interrupt in the S context under translation; ECALL back to M |
| `amo_test` | CPU die, 8 harts | pass: AMOADD, an LR/SC lock, an AMOSWAP lock, AMOADD.W on both words of a doubleword, AMOOR / AMOMAX / AMOMINU |

`amo_test` found a livelock, now fixed. While seven cores spin on an AMO, the
line is invalidated over and over, so the lock holder's refill was always
discarded and its load never finished. A refill that an invalidation touches
is still not installed, but the load that asked for it now takes its data
from it.

## Not yet

- Floating point (F, D), compressed instructions (C), vectors (V).
- PMP and ASIDs.
- Booting Linux: OpenSBI, a device tree, and a UART that receives. The ISA
  is now there for it.
