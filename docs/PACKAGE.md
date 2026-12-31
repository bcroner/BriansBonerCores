# BriansBonerCores package specification

One package, four dies, one of each:

| Die | Job | Source |
|---|---|---|
| **BriansAGIOptimizer** | RZNAI_AGI: integer network, Knowledge Bank, BFS planner; ~2.5 GiB L3 | this repo, `rtl/agi/` |
| **BriansArch** | graphics and the AGSI utility language (NAND-group programs) | bcroner/BriansArch |
| **BriansSupercompute** | 3SAT acceleration (getfactors) | bcroner/BriansChip as the base |
| **BriansRISCV-256** | 256 BriansRISCV cores, the Threadripper-class CPU die | bcroner/BriansRISCV |

Every die has its own memory and its own drive:

| Per die | Per package |
|---|---|
| 64 GB (4 × 16 GB) | 256 GB |
| 4 TB NVMe, attached directly (PCIe x4) | 16 TB |

## Die-to-die links

The four dies are fully connected: every die has a PCIe x16 link to each of the
other three (6 links per package). With the drive's x4 that is
**3 × 16 + 4 = 52 PCIe lanes per die, 208 per package**.

- PCIe 6.0 (64 GT/s, PAM4, FLIT mode): about 128 GB/s raw each way per x16
  link, about 121 GB/s after FLIT overhead. A die reaches the other three at
  roughly 360 GB/s each way in all.
- Inside one package the links are short traces on the substrate, so the PHYs
  can run in a short-reach, low-power mode. The PHYs and controllers are IP;
  the RTL here models the link the dies see through them (below).
- Memory is not shared. Each die runs out of its own 64 GB, and dies exchange
  work and data over the links as PCIe peers (doorbells plus DMA), which is
  how the OS sees them too (below).

### The links in RTL

| File | |
|---|---|
| `rtl/link/die_link_dir.sv`, `die_link.sv` | a link: in order, credited, never drops a flit; width, latency and credits are parameters |
| `rtl/link/die_port.sv` | a die's end of its three links: registers, doorbells, a copy engine, and a bus master that writes what arrives into the die's memory |
| `rtl/link/die_stub.sv` | a stand-in for BriansSupercompute and BriansArch, whose RTL is in their own repositories: a small memory and a mailbox that answers, no compute |
| `rtl/package/boner_package.sv` | the package: CPU die, AGI die, two stubs, six links |
| `sw/link.h` | the software side |

Dies are numbered 0 CPU, 1 AGI, 2 Supercompute, 3 BriansArch. A die's three
links are numbered by the die at the other end, skipping itself: die *d*'s link
*i* goes to die *i* if *i* < *d*, else *i* + 1 (`link_to()` in `sw/link.h`).

A flit is a doorbell (one 64-bit word) or a 64-byte line with a byte mask. A
die hands over work by writing the payload into the far die's memory and then
ringing:

- **When the doorbell is seen, the payload is there.** A link keeps its order,
  and the port takes a doorbell only after memory has accepted every write
  before it. The arriving writes keep the cores' L1s coherent on both dies.
- **Doorbells are not lost or merged.** One waits per link in the port; the
  next, and the writes behind it, wait in the link until software clears the
  first. A die that never clears its doorbells stalls that link, not the others.
- **A die cannot reach another die's devices.** An arriving write outside RAM
  is dropped and sets an error flag. Inside RAM there is no protection yet:
  any die may write anywhere in another's memory (an IOMMU's job).

Registers, at 0x3000_0000 on both dies (64-bit accesses):

| Offset | Name | |
|---|---|---|
| 0x000 | INFO | [7:0] links, [15:8] bytes in a line, [23:16] this die's number |
| 0x008 | IRQ_PEND | bit *l*: doorbell from link *l*; bit 8: copy finished; bit 9: a write or a copy fell outside RAM. Write 1 to clear |
| 0x010 | IRQ_EN | the events that interrupt |
| 0x018 | HART_IRQ | which of harts 0–63 take the interrupt (AGI die; on the CPU die it is PLIC source 2) |
| 0x020 + 8*l* | DB_WORD | the word of link *l*'s doorbell |
| 0x080 / 0x088 / 0x090 | DMA_SRC / DMA_DST / DMA_LINES | copy engine: from here, to the far die, 64-byte lines |
| 0x098 | DMA_BELL | the word to ring with after the last line |
| 0x0A0 | DMA_CMD | bit 0 start, bit 1 ring at the end, [9:8] link; reads busy |
| 0x100 + 0x40*l* | send bank | +0x00 address (or doorbell word), +0x08 data, +0x10 offset, +0x18 mask, +0x20 send (1 line, 2 doorbell; reads busy), +0x28 / +0x30 flits sent / taken |

Checks (`make package-test`):

| Check | Result |
|---|---|
| `make link`: two ports and a link, random traffic both ways, memory compared byte for byte at every doorbell, in three shapes (16 B/cycle, 64 B/cycle, and one with too few credits to run at full rate) | pass |
| `make package-lint`: the whole package, every warning on | clean |
| `make package-sw`: 2 CPU-die cores and the 4 AGI-die cores run `sw/pkg_cpu.c` and `sw/pkg_agi.c`; the AGI die's graph engine searches a Knowledge Bank the CPU die copied to it, a line goes round all four dies both ways, 40 doorbells pile up, a doorbell interrupts through the PLIC, a write at the other die's devices is refused | pass, at memory latency 100 and 7, with traffic on all 12 link directions |

What it does not have yet is speed: the copy engine has one read in flight, and
the receiver writes a line as eight doublewords, which caps a copy at 7 bytes
per cycle even with an ideal memory. PCIe 6.0 x16 needs whole-line writes into
the crossbar and many reads in flight. The links also run on the dies' clock
here; on the chip each die has its own.

## Two tiers

Same four dies, same software, two packages:

| | Low power ("mobile") | High power ("mini-ITX") |
|---|---|---|
| Uses | smartphones, tablets, laptops, robot brains | desktop / workstation |
| Memory | LPDDR5X, 4 × 16 GB per die | HBM, 4 × 16 GB stacks per die |
| Clocks | low, wide voltage-frequency range | high |
| Links | PCIe 6.0 short reach, link-state L1 when idle | PCIe 6.0 full speed |
| Power budget | phone ≈ 6 W sustained, tablet ≈ 10–15 W, laptop ≈ 30–60 W | 1,000–1,200 W package |
| Supply | battery | custom 80 Plus Platinum 1,600 W PSU |
| Cooling | passive, vapor chamber | liquid or very large air cooler |

### High-power tier (mini-ITX)

A rough power budget at high clocks: CPU die 350–450 W, BriansArch 300–400 W,
AGI die 150–250 W, Supercompute 150–250 W, HBM and links ~100 W. That is
roughly 1,000–1,200 W, which leaves headroom on a 1,600 W supply (Platinum is
about 90–92 % efficient at that load, so about 1,300 W at the wall). The hard
part is heat, not power: well over a kilowatt from one socket in a mini-ITX
case needs a large liquid loop and a case built around it.

### Low-power tier (phone, tablet, laptop, robot)

Same silicon, gated hard:

- Every die, every core cluster, every BriansArch group and every AGI engine
  sits in its own power domain. An idle die is off except its link and memory
  self-refresh; a die is woken by a doorbell from another die.
- Clocks run low and the voltage-frequency curve is used near its efficient
  point. The phone runs mostly on a few CPU cores, a few hundred BriansArch
  groups for the display, and the AGI die when the assistant is working.
- Links drop to L1 when idle and come back in microseconds.

What limits the phone, in order:

1. **Heat.** A phone body can get rid of only about 6 W for long without
   getting uncomfortable to hold. Four dies at full speed are hundreds of watts,
   so a phone gets short bursts on any die and long work on a small part of it.
   The package is built so that this is the normal mode, not a fault.
2. **Memory packages.** 16 GB per channel of LPDDR5X is a big mobile package
   today. 64 GB LPDDR5X packages (16 dies stacked) exist, but in data-center
   SOCAMM2 modules. The phone package uses 4 × 16 GB per die, so 16 LPDDR5X
   packages for 256 GB, in a package-on-package or side-by-side layout that a
   tablet board fits easily and a phone board only with a very large package.
3. **Storage.** M.2 2230 drives reach 2 TB commonly and 4 TB rarely, and the
   phone needs four 4 TB drives. The phone version uses BGA NVMe (the drive's
   controller and NAND in one soldered package) per die instead of M.2 cards,
   which is the usual way to put NVMe in a thin device.
4. **Battery.** At a few watts average the package runs a day; the dies that
   aren't working must be off.

Tablets, laptops and robots have more room for every one of these, so they are
the first targets; the phone is the stretch target.

## Software

- One Linux kernel boots on the CPU die (the 256-core BriansRISCV die is the
  host). The AGI, BriansArch and Supercompute dies appear to it as PCIe
  endpoints with their own drivers; each runs its own firmware out of its own
  memory and drive.
- Full Linux user space everywhere. On phones, tablets and robots the shell is
  an Android-style touch interface running on X11 or Wayland (the same idea as
  Linux phone shells such as Phosh or Plasma Mobile, with an Android look),
  drawn by the BriansArch die. Android apps can run in a container such as
  Waydroid. A plain command line is always available, as on any supercomputer
  node.
- On the mini-ITX tier the same image runs as a workstation or a headless
  compute node.

## What is in this repository now

- This specification.
- The **BriansAGIOptimizer die**: RTL for its CPU cluster, L3, RZN engine and
  graph engine, simulated end to end (`docs/AGI_DIE.md`).
- The **BriansRISCV-256 CPU die**: RTL for 256 cores, the crossbar, store
  broadcast coherence and 2 GiB of L3, linted at full size and simulated
  with 8 cores (`docs/CPU_DIE.md`).
- The **package**: the two dies above and stand-ins for the other two, joined
  by all six links and simulated together (above).
- BriansArch and BriansSupercompute are their own repositories. To join the
  package each needs a `die_port` on its fabric in place of its `die_stub`.
