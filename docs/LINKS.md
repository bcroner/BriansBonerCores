# Die-to-die links

Every die of the package has a link to each of the other three
(`docs/PACKAGE.md`). This is the RTL above the PCIe controllers: what the
software sees, and what the dies exchange.

| File | |
|---|---|
| `rtl/pkg/bonercores_pkg.sv` | the package: four dies, six links |
| `rtl/pkg/die_port.sv` | a die's end of its three links |
| `rtl/pkg/die_link.sv`, `link_pipe.sv` | one link: a model of the PCIe controller pair |
| `rtl/pkg/die_link_pkg.sv` | the packets |
| `rtl/pkg/line_to_words.sv` | DMA line writes as the CPU die's 8-byte snooped stores |
| `rtl/pkg/sc_die.sv` | the Supercompute die: BonerCore behind its link port |
| `rtl/pkg/arch_die.sv` | the BriansArch die: a compute tile behind its link port |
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

A DMA write is an ordinary store to the coherence scheme of the die it lands
in. On the CPU die it goes out on the snoop lanes; on the AGI die it invalidates
the line in the cores' L1s. Software does not flush anything.

## Registers

At `0x3000_0000` on the CPU and AGI dies; `d` is a die: 0 CPU, 1 AGI,
2 Supercompute, 3 BriansArch.

| Offset | Name | |
|---|---|---|
| `0x000` | `INFO` | [1:0] this die, [7:4] links that are up |
| `0x008` | `IRQ_PEND` | write 1 to clear: [3:0] doorbell from die d, [4] DMA done, [5] DMA error, [6] a peer asked for an address that is not there, [7] a window read timed out |
| `0x010` | `IRQ_EN` | |
| `0x020 + 8d` | `DOORBELL d` | write: send the value to die d |
| `0x040 + 8d` | `MAILBOX d` | the last value from die d; a newer one replaces it |
| `0x100` `0x108` `0x110` | `DMA_SRC` `DMA_DST` `DMA_LEN` | addresses 64-byte aligned, any length in bytes |
| `0x118` | `DMA_CTRL` | write [0] start, [1] 0 push / 1 pull, [5:4] peer; read [0] busy, [1] done, [2] error |

Peer windows are at `0x4000_0000 + d × 0x1000_0000`:

| Window | What is there |
|---|---|
| `0x5000_0000` | the AGI die's engine registers (`rtl/agi/agi_ctrl.sv`) |
| `0x6000_0000` | BonerCore's AXI4-Lite registers (`docs/INTEGRATION.md`) |
| `0x7000_0000` | BriansArch: `0x00` rows and columns, `0x08`–`0x20` results held, write 1 to release |

The BriansArch die also takes DMA. A 16 KB push to `unit × 0x4000` (unit = row × 16
+ column) loads and starts a NAND unit; its result is pulled from
`0x0100_0000 + unit × 64`. The Supercompute and BriansArch dies have no CPU here, so
their hardware rings the CPU die when a solve, a clause DMA or a unit finishes.

A read of a die's own window, of a link that is down, or of something that is
not there returns all ones, as on PCIe. A DMA to a die that has no memory ends
with the error bit.

## Limits

- **The dies trust each other.** A peer can read and write all of another die's
  memory. Running untrusted software on one die needs an IOMMU in front of the
  link port.
- One DMA at a time per die, and its memory port has one access in flight. A
  push reads a line, sends it, and reads the next, so it uses a fraction of
  the link: 4,136 bytes take 545 cycles in the test, about 8 bytes per cycle
  of the link's 64.
- A mailbox holds one value. Senders that ring faster than the receiver looks
  need a queue in memory, with the doorbell only saying "look".
- All dies share one clock in the RTL.

## Verification

`make link` puts two die ports and a link under random traffic both ways, at
link latencies 1, 8 and 30: pushes and pulls of any length, doorbells, window
accesses during DMAs, and addresses the peer does not have, with memories and
registers that answer at random times. The memory is compared byte for byte
when each DMA reports done. It also takes the link down in the middle of a DMA.
With a memory that answers at once a push runs at 25 to 31 bytes per cycle.

`make pkg-test` lints the package and runs `sw/pkg_test.c` on the CPU die against
`sw/pkg_agi.c` on the AGI die, with 2 cores each and a 2 × 2 BriansArch tile:

| Part | What must hold |
|---|---|
| links | all three peers up and answering; own window reads all ones |
| DMA | 4,136 bytes to the AGI die and back into lines this core has cached; nothing past the end is touched; data-then-doorbell seen by the AGI cores |
| AGI die | a two-layer network pushed over; three rounds of forward and reinforce run from the CPU die; every firing bit and every trained weight equals a C model |
| Supercompute | a satisfiable and an unsatisfiable CDCL problem, each announced by a doorbell |
| BriansArch | four random 256-gate NAND programs; all 1,024 result bits equal a C model; units reused |
| errors | DMA to dies without memory, unaligned DMA, a missing register; the engine works afterwards |
| interrupt | a doorbell taken through the PLIC |
