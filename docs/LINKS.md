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
| `rtl/pkg/pkg_gateway.sv` | the link to package 2, between the CPU die and its links |
| `rtl/pkg/pkg_link_pkg.sv`, `pkg_fifo.sv` | package 2's packets and queue; the same files as in bcroner/BriansChip `rtl/pkg2` |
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
| `0x000` | `INFO` | [1:0] this die, [7:4] links that are up; on the CPU die its own bit is package 2 |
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

A read of a window that leads nowhere, of a link that is down, or of something that is
not there returns all ones, as on PCIe. A DMA to a die that has no memory ends
with the error bit.

## The second package

Package 2 (bcroner/BriansChip, `docs/PACKAGE2.md`) holds dies 4 and 5, BriansOmnibus, and
6 and 7, BWGFGPU. Its link ends at the CPU die, whose gateway translates both ways. The
CPU die is on whenever the machine is, so reaching package 2, and with it the screen, keeps no
other die awake. (The gateway was first on the BriansArch die, which then had to
stay on for every web page.)

**From this package.** A global address is bit 47, the die number in bits 46:44, and
the address that die uses itself. The way there is die 0, the CPU die; on the CPU die itself, its
own number.

- DMA with peer 0 and a global address moves a package 2 die's memory.
- The upper half of the CPU die's window, `0x4800_0000` to `0x4FFF_FFFF`, shows 128 MB of any
  package 2 die, one doubleword at a time: its memory, or a BWGFGPU's registers. Each die picks its own 128 MB by
  writing the global address, a multiple of 128 MB, to `0x4700_0000`.
- Package 2 dies have no doorbells: leave a message in their memory.

**From package 2.** Bits 43:42 of the global address say what in the die is meant:
0 memory, 1 accelerator registers (the peer window above), 2 doorbell. A doorbell
from package 2 arrives under the receiving die's own number, in `IRQ_PEND` and `MAILBOX`.

The gateway carries one request each way at a time. A write to package 2 is
performed before the next one starts, so a message written after a DMA push finds
the data in place. A write into this package counts as done once it is on its link:
what package 2 sends the same die afterwards comes after it, but another die may be
told first. Read something back to be sure.

What is not there reads all ones and sets the error bit of a DMA: a global address in
this package, a die that is switched off (`die_on`), or package 2 when it is missing (`x_up`,
bit 4 of the CPU die's `INFO`).

## Limits

- **The dies trust each other.** A peer can read and write all of another die's
  memory. Running untrusted software on one die needs an IOMMU in front of the
  link port.
- One DMA at a time per die, and its memory port has one access in flight. A
  push reads a line, sends it, and reads the next, so it uses a fraction of
  the link: 4,136 bytes take 545 cycles in the test, about 8 bytes per cycle
  of the link's 64.
- The gateway trusts package 2 as the dies trust each other, and moves one line per
  round trip.
- A mailbox holds one value. Senders that ring faster than the receiver looks
  need a queue in memory, with the doorbell only saying "look".
- All dies share one clock in the RTL.

## Verification

`make link` runs random traffic between two link ports: about 7,300 DMAs of
random length and direction from both ends at once, with window reads and
doorbells among them and random memory delays, over links of 1, 8 and 20 cycles.
After every DMA the whole destination area is compared with a model.

`make pkg-test` runs that, lints the package and runs `sw/pkg_test.c` on the CPU die against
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

`make pkg8` in bcroner/BriansChip runs `sw/pkg_test.c` again with package 2 attached and
busy: its CPUs load and read BriansArch, exchange blocks and doorbells with the AGI die and run
CDCL solves, while the CPU die reaches BWGFGPU registers and the memory of both kinds of
package 2 die through the gateway. A second program puts a picture on the screen with the AGI, Supercompute and
BriansArch dies switched off.
