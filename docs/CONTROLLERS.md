# Controllers: memory, die links, NVMe

Three controllers stand between the dies' logic and the pins. All three are RTL
here. What stays outside are the PHYs: the analog SerDes and DRAM interface
circuits, and the logic that belongs to one vendor's circuit (lane training,
equalization, encoding). They are bought for a given process.

| Controller | Where | Test |
|---|---|---|
| Memory: one per pseudo-channel, 128 per die | `rtl/mem/mem_ctrl.sv` | `make mem-test` |
| Die-to-die link: one at each end of the six links | `rtl/pkg/link_ctrl.sv` | `make link` |
| PCIe root port for the CPU die's NVMe drive | `rtl/pcie/pcie_rc.sv`, `pcie_dl.sv` | `make cpu-nvme`, `make linux-boot` |

`make pkg-test` runs all of them at once under the four dies.

## Memory (`mem_ctrl.sv`)

Between an L3 slice and one HBM pseudo-channel. It takes reads and writes of
64-byte lines and issues ACT, PRE, RD, WR and REF.

- A queue of 16. Row hits go first, oldest first; then the oldest request that
  needs a bank opened or closed. A request that has waited 512 cycles is served
  before everything else.
- Pages stay open. Consecutive lines go round the four bank groups, because
  column commands to different groups can follow each other every 2 cycles
  instead of every 4.
- All-bank refresh every tREFI on average, put off while there is work for at
  most 8 intervals.
- Requests to the same line keep their order. Everything else may be served out
  of order; answers carry the request's tag.

The timing parameters default to HBM3-class values at 1.2 GHz. They are
not from a specific datasheet and have to be set for the stack that is used.

The test runs 100,000 random requests per configuration and seed in five access patterns
against `tb/dram.hpp`, a DRAM model with its own copy of the rules (tRCD, tRP,
tRAS, tRTP, tWR, tWTR, tCCD, tRRD, tFAW, tRFC, refresh deadline, bus overlap).
It ends the run at the first command that breaks one. All data is compared.

| | bytes per cycle, of 32 on the pins |
|---|---|
| in sequence | 27.7 (refresh alone costs 9 %) |
| random lines | 11.4 |
| a read on an idle channel | 63 cycles |

Missing: ECC (HBM3 has it inside the DRAM; the controller does not add its
own), per-bank refresh, power-down states, LPDDR5X for the low-power tier. An
L3 slice still asks for one line at a time, so one slice cannot fill its channel;
the queue is used when requests come from elsewhere or the slice learns to
overlap misses.

## Die-to-die links (`link_ctrl.sv`)

The link layer between a die port's packets and a PHY that carries one flit
per cycle each way and may damage or lose some.

- **Training**: both ends exchange training flits until each knows that the
  other hears it. Silence for 256 cycles takes the link down and starts over.
- **Integrity**: a CRC-32 per packet, a CRC-16 per flit header, sequence
  numbers. A bad or missing packet is asked for again and sent again from a
  replay buffer, with everything after it.
- **Flow**: credits per channel (requests, completions), so nothing is dropped
  for lack of room and a full channel does not hold up the other.

Both ends are this package's own, so the flit is not PCIe's: 64 bytes of data
with address and checks are 101 bytes. `make link` damages one flit in 40, in
nine different ways, under random traffic both ways at three link latencies.

## NVMe port (`pcie_rc.sv`, `pcie_dl.sv`)

A PCI Express x4 root port. Here the other end is somebody else's drive, so the
formats are the specification's: TLPs, DLLPs, and the framing of 8 GT/s and
faster links.

| Layer | |
|---|---|
| Transaction | configuration requests (ECAM), memory requests to the drive, completions; the drive's DMA, INTx messages and MSI |
| Data link | sequence numbers, LCRC, Ack/Nak, retry buffer, replay timer, credits per class, framing tokens |
| Physical | not here: 128b/130b coding, scrambling, lane deskew and the training state machine come with the PHY |

At 1 GHz the port moves 16 bytes per cycle each way, a Gen5 x4 link.

In the CPU die's address space:

| Address | |
|---|---|
| `0x2000_0000` | `0x00` STATUS ([0] link up, [1] in L0, [7:4] INTA–INTD), `0x08` ERR, `0x10` MSI_PEND, `0x18` MSI_EN, `0x20` DMA_BASE, `0x28` DMA_LIMIT, `0x30` counts of damaged packets and replays |
| `0x2000_1000` | where the drive writes its MSI vector number |
| `0x2010_0000` | ECAM of bus 0; the drive is device 0 |
| `0x2800_0000` | 128 MB for its BARs |

The interrupt is PLIC source 3. The drive's DMA goes through the die's coherent
crossbar, so drivers flush nothing, and it can be limited to a window with
DMA_BASE and DMA_LIMIT: writes outside it are dropped, reads refused.
A device tree node `pci-host-ecam-generic` is all Linux needs (`linux/mkdts.py`).

The drive in the tests is `tb/nvme_device.hpp`, a model written separately
from the port: its own CRCs, framing and credit accounting (it stops the
simulation if the port sends more than its credits), configuration space, and
an NVMe 1.4 controller with admin and I/O queues and PRP lists.
`sw/nvme_test.c` drives it bare-metal, on a clean link and with one beat in 300
damaged each way.

Not checked against a real device, a bus analyzer or the PCI-SIG compliance
tests. The formats were written from knowledge of the specification, by the
same author on both sides, so a misreading of it would not show here.
Missing: a second device or bus, payloads over 128 bytes, atomics, advanced
error reporting, power management. Only the CPU die has a drive; the
specification wants one per die, and the port can be instantiated on the others.
