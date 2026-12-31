# BriansBonerCores package specification

One package, four dies, one of each:

| Die | Job | Source |
|---|---|---|
| **BriansAGIOptimizer** | RZNAI_AGI: integer network, Knowledge Bank, BFS planner; ~2.5 GiB L3 | this repo, `rtl/agi/` |
| **BriansArch** | general GPU computing and the AGSI utility language (NAND-group programs) | bcroner/BriansArch |
| **BriansSupercompute** | 3SAT acceleration (getfactors) | bcroner/BriansChip as the base |
| **BriansRISCV-256** | 256 BriansRISCV cores, the Threadripper-class CPU die | bcroner/BriansRISCV |

Every die has its own memory and its own drive:

| Per die | Per package |
|---|---|
| 32 GB (4 × 8 GB) | 128 GB |
| 4 TB NVMe, attached directly (PCIe x4) | 16 TB |

This is package 1 of two. Package 2 holds two BriansOmnibus CPUs and two
BWGFGPU graphics dies, 32 GB each, and drives the screens; its specification
and RTL, and the link between the packages, are in
[bcroner/BriansChip](https://github.com/bcroner/BriansChip/blob/main/docs/PACKAGE2.md).
The eight dies hold 256 GB together.

## Die-to-die links

The four dies are fully connected: every die has a PCIe x16 link to each of the
other three (6 links per package). With the drive's x4 that is
**3 × 16 + 4 = 52 PCIe lanes per die, 208 per package**.

- PCIe 6.0 (64 GT/s, PAM4, FLIT mode): about 128 GB/s raw each way per x16
  link, about 121 GB/s after FLIT overhead. A die reaches the other three at
  roughly 360 GB/s each way in all.
- Inside one package the links are short traces on the substrate, so the PHYs
  can run in a short-reach, low-power mode. The PHYs are vendor IP; the
  controllers and everything above them are RTL here (`docs/CONTROLLERS.md`,
  `docs/LINKS.md`).
- Memory is not shared. Each die runs out of its own 32 GB, and dies exchange
  work and data over the links as PCIe peers (doorbells plus DMA), which is
  how the OS sees them too (below).

## Two tiers

Same four dies, same software, two packages:

| | Low power ("mobile") | High power ("mini-ITX") |
|---|---|---|
| Uses | smartphones, tablets, laptops, robot brains | desktop / workstation |
| Memory | LPDDR5X, 4 × 8 GB per die | HBM, 4 × 8 GB stacks per die |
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
  point. The phone runs mostly on a few CPU cores, one BWGFGPU
  (package 2) for the display, and the AGI die when the assistant is working.
- Links drop to L1 when idle and come back in microseconds.

What limits the phone, in order:

1. **Heat.** A phone body can get rid of only about 6 W for long without
   getting uncomfortable to hold. Four dies at full speed are hundreds of watts,
   so a phone gets short bursts on any die and long work on a small part of it.
   The package is built so that this is the normal mode, not a fault.
2. **Memory packages.** 8 GB LPDDR5X packages are common in phones, but there
   are four per die: 16 for this package's 128 GB and 16 more for the second
   package, in a package-on-package or side-by-side layout that a tablet board
   fits easily and a phone board only with a very large package.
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
  drawn by the BWGFGPU dies in package 2. Android apps can run in a container such as
  Waydroid. A plain command line is always available, as on any supercomputer
  node.
- On the mini-ITX tier the same image runs as a workstation or a headless
  compute node.

## What is in this repository now

- This specification.
- The **package** itself: `rtl/pkg/bonercores_pkg.sv`, four dies and the six
  links between them, simulated together with software running on the CPU die
  and firmware on the AGI die (`docs/LINKS.md`, `make pkg-test`).
- The **BriansAGIOptimizer die**: RTL for its CPU cluster, L3, RZN engine and
  graph engine (`docs/AGI_DIE.md`).
- The **BriansRISCV-256 CPU die**: RTL for 256 RV64GC cores, the crossbar, store
  broadcast coherence and 2 GiB of L3 (`docs/CPU_DIE.md`). SMP Linux boots on
  it to a shell (`docs/LINUX.md`).
- The **memory controllers** of all four dies, the **link controllers**, and the
  CPU die's **NVMe port** (`docs/CONTROLLERS.md`).
- The **Supercompute** and **BriansArch** dies, each with its own 32 GB behind its
  own L3 and controllers, computing with units from their repositories. They
  are smaller than the full designs:

| Die | In this package's RTL | The full die |
|---|---|---|
| Supercompute | 16 lanes of 16 workers (256), one BonerCore cluster with its CDCL engine; run by the CPU die | bcroner/BriansSupercompute: 65,536 workers in a mesh of units, with controllers that run their own Linux |
| BriansArch | one 16 × 16 NAND compute tile and one group of 256 units (65,536 gates), with loaders that run programs from memory | bcroner/BriansArch: many groups, joined by the hierarchical network |

What is not in RTL: the PHYs, NVMe ports on the other three dies, an LPDDR5X
variant of the memory controller, the power domains, and everything else about
the low-power tier except that it is the same logic.
