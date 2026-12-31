# BriansBonerCores

One package, four dies, one of each: the Threadripper-class answer for
BDECAD, from phones to mini-ITX workstations.

| Die | Job | RTL |
|---|---|---|
| **BriansAGIOptimizer** | RZNAI_AGI: integer network, Knowledge Bank, BFS planner; ~2.5 GiB of L3 | here, `rtl/agi/` |
| **BriansRISCV-256** | 256 BriansRISCV cores (RV64GC), 2 GiB of L3; SMP Linux boots here | here, `rtl/cpu_die/`, `rtl/cpu/` |
| **BriansSupercompute** | 3SAT acceleration for getfactors | here, the BonerCore accelerator (`rtl/boner_*`); full die in bcroner/BriansSupercompute |
| **BriansArch** | general GPU computing and the AGSI utility language | here, one NAND compute tile (`rtl/arch/`); full die in bcroner/BriansArch |

The package itself is `rtl/pkg/bonercores_pkg.sv`: the four dies and the six links
between them, running software together in simulation.

Every die has 32 GB of memory (4 × 8 GB) and its own 4 TB NVMe, and talks to
the other three over PCIe x16: 128 GB and 16 TB per package. A second package, two BriansOmnibus CPUs
and two BWGFGPU graphics dies in bcroner/BriansChip, adds 128 GB and drives the
screens; the BriansArch die holds the link to it. Two tiers of the
same silicon: low power (LPDDR5X, low clocks) for phones, tablets, laptops and
robot brains, and high power (HBM, high clocks) for mini-ITX with a custom
80 Plus Platinum 1,600 W supply. Full Linux on all of them, with an
Android-style touch shell on mobile and the command line always there.

## Documents

| | |
|---|---|
| [`docs/PACKAGE.md`](docs/PACKAGE.md) | the package: dies, links, memory, both tiers, power, software |
| [`docs/LINKS.md`](docs/LINKS.md) | the die-to-die links: doorbells, DMA, peer windows |
| [`docs/CPU_DIE.md`](docs/CPU_DIE.md) | the 256-core CPU die: crossbar, store-broadcast coherence, area |
| [`docs/CORE.md`](docs/CORE.md) | the BriansRISCV core: RV64GC, M/S/U, Sv39, PMP, PLIC |
| [`docs/AGI_DIE.md`](docs/AGI_DIE.md) | the AGI die: L3 sizing, RZN engine, graph engine, registers |
| [`docs/LINUX.md`](docs/LINUX.md) | OpenSBI, SMP Linux 6.6 and a BusyBox shell on the CPU die's RTL |
| [`docs/INTEGRATION.md`](docs/INTEGRATION.md) | the BonerCore accelerator: AXI4-Lite map, DMA, CDCL, 256-core array |

## Build and test

```bash
make test        # everything below except the full-size lints and Linux
make test-all    # test + the full-size lints + linux-boot

make sim         # C++20 cycle model, preemptive scheduler, semiprime factoring
make boner-test  # BonerCore: core cosim, cluster, MMIO, DMA, CDCL, 4K streamer, 256-core SoC
make agi-test    # AGI die: lint, hello/smp_demo/rzn_test/kb_test, riscv-tests
make cpu-test    # CPU die: lint, hello/smp_demo/coh_test/amo_test/priv_test, riscv-tests
make pkg-test    # the package: four dies, six links, software on two of them
make linux-boot  # build OpenSBI + Linux 6.6 + BusyBox and boot it on 2 cores of the CPU die RTL
make synth       # Yosys gate count of boner_omnibus_mmio (slow, see below)
```

Tools: cmake, g++ with C++20, Verilator 5, `riscv64-unknown-elf-gcc` with
picolibc. Linux also needs `riscv64-linux-gnu-gcc` (GCC 14 or older), `dtc`,
`flex`, `bison` and `bc`; synth needs Yosys. On Ubuntu 24.04:

```bash
sudo apt-get install cmake g++ verilator gcc-riscv64-unknown-elf picolibc-riscv64-unknown-elf \
                     gcc-riscv64-linux-gnu device-tree-compiler flex bison bc yosys
```

riscv-tests are fetched at a pinned commit on first use. CI runs the same
targets on every push, in five jobs (`.github/workflows/ci.yml`).

`make synth` maps `boner_omnibus_mmio` to gates. Since the CDCL engine and its
64-line clause RAM joined that block it runs for more than half an hour, so CI
leaves it out, and `synth/boner_omnibus_mmio_stats.txt` still counts the block
without CDCL.

## Results

| Check | Configuration | Result |
|---|---|---|
| riscv-tests rv64ui/um/ua/uf/ud/uc/mi/si, -p and -v | CPU die, 8 harts | 236 / 236 |
| riscv-tests rv64ui/um/uf/ud/uc/mi/si, -p and -v | AGI die (no A), 4 harts | 198 / 198 |
| `hello`, `smp_demo`, `coh_test`, `amo_test`, `priv_test` | CPU die, 8 harts | pass |
| `hello`, `smp_demo`, `rzn_test`, `kb_test` | AGI die, 4 harts | pass; RZN engine bit-exact with RZNAI_AGI, graph engine with `executeBFS` |
| DMA, doorbells, windows, interrupts, errors; RZN, CDCL and NAND work driven from the CPU die | package, all four dies | pass; results equal C models bit for bit |
| links: random DMA, window reads and doorbells both ways at once, checked against a model | 1, 8 and 20 cycle links | pass |
| SMP Linux 6.6, BusyBox shell, power-off | CPU die, 2 cores | pass; see `docs/LINUX.md` and `linux/boot.log` |
| lint, every warning on | both dies and the package, small and full size | clean |
| BonerCore cosim, cluster, MMIO, DMA, CDCL (SAT and UNSAT), 4K streamer | | pass |
| CDCL solver against brute force, models checked | 260 random formulas | pass |
| 256-core SoC (64 clusters × 4, chops = 8) | | pass |
| getfactors semiprime on 256 partitions | C++ model | 143 = 13 × 11 |

Not run, because the core leaves these out on purpose (`docs/CORE.md`):
`rv64mi-p-breakpoint` (no debug triggers) and `rv64ui-*-ma_data` (misaligned accesses trap instead of being done in
hardware).

## BonerCore custom ISA (`OP_BRIANS = 7'b0001011`)

The BonerCore is the getfactors accelerator core: 32 vector registers of 256
bits hold 8 packed 3SAT clauses, 2SAT edges, or a 256-variable truth, falsity
or search-space `Z` vector.

| Mnemonic | `funct3` | Operands | Cycles | Function |
| :--- | :---: | :--- | :---: | :--- |
| `SAT3_EVAL` | `000` | `rd, rs1, rs2` | 1 | one packed 3SAT clause (`rs1`) against a 64-bit assignment (`rs2`) |
| `BDB_PACK` | `001` | `rd, rs1, rs2` | 1 | 4 × 16-bit columnar deltas (`rs1 - rs2`) packed into 64 bits for BriansDB |
| `SAT3_EVAL_V8` | `010` | `rd, vs1, rs2` | 1 | 8 packed 3SAT clauses in parallel, 8-bit SAT mask |
| `VLOAD_3SAT` | `011` | `vd, rs1, imm` | 1 | 8 consecutive 32-bit clauses from `dmem` into `vd` |
| `IMP2_STEP_V8` | `100` | `vd, vs1, vs2` | 1 | 8 2SAT implication edges over 256-bit trues/falses; contradiction in `x31` |
| `Z_CARRY_ADV` | `101` | `vd, vs1, rs2` | 1 | clear bits below `ix` of `Z`, add `1 << ix` with carry; `ix_next` in `x30` |

## What next

From `docs/PACKAGE.md`, `docs/CPU_DIE.md` and `docs/LINUX.md`: non-blocking caches
with a private L2, directory coherence, out-of-order floating point and
vectors, a Linux driver for the links, NVMe, and the full Supercompute and
BriansArch dies in place of the blocks standing in for them here.

## License

AGPL-3.0 (`LICENSE`).
