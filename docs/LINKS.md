# Die-to-die links

Every die of the package has a link to each of the other three
(`docs/PACKAGE.md`): what the software sees, what the dies exchange, and how
each die decides what the others may touch.

| File | |
|---|---|
| `rtl/pkg/bonercores_pkg.sv` | the package: four dies, six links |
| `rtl/pkg/die_port.sv` | a die's end of its three links |
| `rtl/pkg/die_link.sv`, `link_ctrl.sv`, `link_phy_pkg.sv` | one link: a controller at each end (`docs/CONTROLLERS.md`) and the wires |
| `rtl/pkg/die_link_pkg.sv` | the packets |
| `rtl/pkg/die_memory.sv` | memory of the Supercompute and BriansArch dies: L3 slices and channels |
| `rtl/pkg/sc_die.sv` | the Supercompute die: 3SAT worker lanes and BonerCore |
| `rtl/pkg/arch_die.sv` | the BriansArch die: a compute tile and a gate group |
| `sw/link.h` | the registers in C |

## What crosses a link

Dies do not share memory. They are peers that can:

- **ring a doorbell** with a 64-bit payload: it lands in the receiver's mailbox
  for the sending die and raises an interrupt (PLIC source 2);
- **move memory** with DMA, 64 bytes per packet, push or pull;
- **reach accelerator registers** through a window, one per peer.

Requests on a link are performed in order, so a doorbell sent after a DMA push
finishes finds the data in place. Answers travel on a channel of their own that
is always drained, so requests waiting for answers cannot block them. DMA has
its own port on each die's crossbar or fabric, for the same reason: a core
waiting on a window read never holds up the memory traffic behind it.

A DMA write takes part in the coherence scheme of the die it lands in: it
invalidates the line in the cores' caches. Software does not flush anything.
(The Supercompute lanes' caches are not coherent; the host empties them with
a lane command, see `sc_die.sv`.)

## Registers

At `0x3000_0000` on the CPU and AGI dies; `d` is a die: 0 CPU, 1 AGI,
2 Supercompute, 3 BriansArch.

| Offset | Name | |
|---|---|---|
| `0x000` | `INFO` | [1:0] this die, [7:4] links that are up |
| `0x008` | `IRQ_PEND` | write 1 to clear: [3:0] doorbell from die d, [4] DMA done, [5] DMA error, [6] a peer's request was refused, [7] a window read timed out |
| `0x010` | `IRQ_EN` | |
| `0x018` | `REG_PEERS` | [3:0] dies that may use this die's accelerator registers |
| `0x020 + 8d` | `DOORBELL d` | write: send the value to die d |
| `0x040 + 8d` | `MAILBOX d` | the last value from die d; a newer one replaces it |
| `0x060` `0x068` | `FAULT_ADDR` `FAULT_INFO` | the first refused request: address, [1:0] die, [6:4] operation |
| `0x100` `0x108` `0x110` | `DMA_SRC` `DMA_DST` `DMA_LEN` | addresses 64-byte aligned, any length in bytes |
| `0x118` | `DMA_CTRL` | write [0] start, [1] 0 push / 1 pull, [5:4] peer; read [0] busy, [1] done, [2] error |
| `0x200 + 32i` | region i of 8 | `+0` BASE, `+8` LIMIT, `+16` PERM: [0] read, [1] write, [7:4] dies it is open to, [8] lock until reset |

Peer windows are at `0x4000_0000 + d × 0x1000_0000`:

| Window | What is there |
|---|---|
| `0x5000_0000` | the AGI die's engine registers (`rtl/agi/agi_ctrl.sv`) |
| `0x6000_0000` | BonerCore's AXI4-Lite registers (`docs/INTEGRATION.md`); lane registers from `0x6001_0000`, 4 KB per lane (`rtl/pkg/sc_die.sv`) |
| `0x7000_0000` | BriansArch: `0x00` rows, columns, group units; `0x08`–`0x20` results held, write 1 to release; `0x40`–`0x50` tile jobs from memory; `0x80`–`0xA0` the gate group (`rtl/pkg/arch_die.sv`) |

The BriansArch die also takes DMA. A 16 KB push to `unit × 0x4000` (unit = row × 16
+ column) loads and starts a NAND unit; its result is pulled from
`0x0100_0000 + unit × 64`. The Supercompute and BriansArch dies have no CPU here, so
their hardware rings the CPU die when a solve, a clause DMA or a unit finishes.

A read of a die's own window, of a link that is down, or of something that is
not there returns all ones, as on PCIe. A DMA to an address the peer does not have,
or does not let this die use, ends with the error bit.

## Who may touch what

After reset nothing on the CPU and AGI dies is open: no peer can read or write
their memory, or use their registers. The die's own software opens regions, each
for reading, writing or both, to the dies it names, and can lock them. The
registers that do this are in no peer window, so a die cannot open another
one. A refused request changes nothing, is counted as a fault with its address
at the die that refused it, and comes back as an error to the die that sent
it. Doorbells always get through; they carry a value, not an access.

The Supercompute and BriansArch dies have no CPU that could decide, so they
start out open to the CPU die, and closed to the AGI die.

A DMA that a die starts itself uses that die's own rights to its own memory:
regions are about the other end.

## Limits

- Regions use physical addresses and say which die, not which program. A user
  program on a peer that can start DMAs has all of that die's rights; keeping
  programs apart needs an IOMMU with page tables.
- One DMA at a time per die, with 32 lines in flight. That covers a round trip
  of 32 cycles at full speed; longer ones limit a pull (see below).
- A mailbox holds one value. Senders that ring faster than the receiver looks
  need a queue in memory, with the doorbell only saying "look".
- All dies share one clock in the RTL.

## Verification

`make link` puts two die ports and a link under random traffic both ways, at
wire latencies 1, 8 and 30 and three seeds: pushes and pulls of any length,
doorbells, window accesses during DMAs, and addresses the peer does not have or
has not opened, with memories that answer out of order at random times. One
flit in 40 is damaged. The memory is compared byte for byte when each DMA
reports done, and refused ones must have changed nothing. The link is also cut
in the middle of a DMA. 16 KB copies on a clean link, start to finish:

| Wire latency, each way | push | pull (bytes per cycle, of 64) |
|---|---|---|
| 1 cycle | 58.1 | 58.3 |
| 8 cycles | 55.4 | 53.0 |
| 30 cycles | 46.5 | 24.8 |

`make pkg-test` lints the package and runs `sw/pkg_test.c` on the CPU die against
`sw/pkg_agi.c` on the AGI die, with 2 cores each, one Supercompute lane, a
2 × 2 BriansArch tile and a group of 4 units:

| Part | What must hold |
|---|---|
| links | all three peers up and answering; own window reads all ones |
| DMA | 4,136 bytes to the AGI die and back into lines this core has cached; nothing past the end is touched; data-then-doorbell seen by the AGI cores |
| access control | the CPU die cannot read the AGI die's closed memory or write past its open region; the AGI die cannot read or write the CPU die's; a region opened for reading can be read, not written; faults reported; nothing changed; a locked region stays |
| AGI die | a two-layer network pushed over; three rounds of forward and reinforce run from the CPU die; every firing bit and every trained weight equals a C model |
| Supercompute | satisfiable and unsatisfiable CDCL problems with clauses from registers and from the die's memory; getfactors' 3SAT program on 16 workers, satisfiable and not, checked by brute force |
| BriansArch | random 256-gate NAND programs pushed to units and run from the die's memory; 24-bit additions on the gate group; every bit equals C |
| errors | DMA to addresses that are not there, unaligned DMA, a missing register; the engine works afterwards |
| storage | blocks from the NVMe drive to the AGI die, back, to the drive and read again |
| interrupt | a doorbell taken through the PLIC |

`make sc-test` runs the Supercompute die alone on more and larger instances.
