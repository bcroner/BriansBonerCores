# BriansBonerCores

A four-die package: 256 RISC-V cores, an AGI die, a graphics die and a 3SAT
die, each with 64 GB of memory and its own 4 TB NVMe drive, connected by
PCIe x16. That is 256 GB and 16 TB per package. There are two tiers: LPDDR5X
at low clocks for phones, tablets, laptops and robot brains, and HBM at high
clocks for a mini-ITX workstation with a 1,600 W 80 Plus Platinum supply. Both
run full Linux. Phones and tablets use an Android-style interface, and the
command line is always available.

| Die | Job |
|---|---|
| BriansAGIOptimizer | RZNAI_AGI network, Knowledge Bank and BFS planner, ~2.5 GiB L3 |
| BriansArch | graphics and the AGSI utility language |
| BriansSupercompute | 3SAT acceleration |
| BriansRISCV-256 | 256 BriansRISCV cores |

- [docs/PACKAGE.md](docs/PACKAGE.md) covers the package: dies, links (52 PCIe lanes per die), memory, the two power tiers, what limits the phone, and software.
- [docs/AGI_DIE.md](docs/AGI_DIE.md) covers the AGI die: L3 sizing, the RZN and graph engines, and the register map.
- [docs/CPU_DIE.md](docs/CPU_DIE.md) covers the 256-core CPU die: area, how 256 cores stay coherent, and what it still needs to be a Threadripper-class part.

## The BriansAGIOptimizer die (RTL in this repo)

```
rtl/cpu/      BriansRISCV cores, L1I/L1D, 4-core cluster (from BriansChip)
rtl/common/   fabric, HBM queues, peripherals, reset
rtl/agi/      l3_slice, rzn_engine, graph_engine, agi_ctrl, agi_die (top)
sw/           crt0, hello, smp_demo, rzn_test, kb_test, agi.h
tb/           Verilator testbench with an HBM model per channel
```

To build and test, you need Verilator 5, g++ and riscv64-unknown-elf-gcc:

```
make test      # lint, build, sw, isa
make lint-full # the die at full size: 128 HBM channels, 2.5 GiB L3
```

### Results

| Check | Result |
|---|---|
| `make lint` (all warnings) | clean |
| `make lint-full` (full size, 2.5 GiB L3) | clean |
| `hello`, `smp_demo` on 4 harts | pass |
| `rzn_test`: 19 rounds (forward, reward, disincentive, 16 decays with reseeding) vs a C port of RZNAI_AGI | every firing bit, weight and target matches; forward passes take 22,807 cycles on the engine against 757,026 in C on one core |
| `kb_test`: 40 BFS searches over a 1,140-entry Knowledge Bank vs a C port of `executeBFS` | all match (16 found a path, 13 overflowed the map and were checked); 147,414 cycles against 461,606 |
| riscv-tests: rv64ui, um, mi, si, and ui, um under virtual memory | 156 / 156 |

The simulated network and Knowledge Bank are small so the simulation runs
fast. RZNAI_AGI's full network builds with
`-DIN_SZ=16 -DIN_Q=7 -DHIDDEN_CT=16`.

PCIe, NVMe and HBM PHYs are IP blocks and are not part of the RTL.

## The BriansRISCV-256 CPU die (RTL in this repo)

256 BriansRISCV cores, each with its own crossbar port, 128 L3 slices
(2 GiB), and a store broadcast of up to 8 stores per cycle that keeps the
write-through L1s coherent. RTL is in `rtl/cpu_die/`.

The cores are RV64IMA with M, S and U modes, Sv39 virtual memory and a PLIC,
which is the ISA Linux needs ([docs/CORE.md](docs/CORE.md)). The AGI die's
cores are the same, without atomics.

```
make cpu-lint-full  # 256 cores at full size (about 3.5 minutes, 11 GB of memory)
make cpu-build cpu-sw cpu-isa
```

| Check | Result |
|---|---|
| `make cpu-lint-full` (256 cores, 2 GiB L3), `make cpu-lint` | clean |
| `hello`, `smp_demo` on 8 harts | pass |
| `coh_test` on 8 harts: token ring, false sharing, message passing; memory latency 1 to 400 cycles; 1 and 2 store lanes | 0 errors; it fails when the snoop is disconnected |
| riscv-tests: rv64ui, um, ua, mi, si, and ui, um, ua under virtual memory | 194 / 194 |
| `amo_test` (atomics on 8 harts), `priv_test` (delegation, Sv39, page faults, PLIC) | pass |

## Linux

Linux 6.6 boots on the CPU die's RTL in Verilator: OpenSBI, the kernel and a
user-space `/init`, then power-off, in 41.5 million cycles, about five
minutes of simulation. See [docs/LINUX.md](docs/LINUX.md) and
[linux/boot.log](linux/boot.log). CI boots it on every push.

```
make linux-image linux-sim linux-boot
```

## License

AGPLv3, see [LICENSE](LICENSE).
