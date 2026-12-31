# Linux on the BriansRISCV-256 CPU die

Linux 6.6 boots **SMP** on the CPU die's RTL in Verilator, from reset to an
interactive BusyBox shell on the UART, mounts a file system on the NVMe drive,
and goes back to power-off. The full
console session is in [`linux/boot.log`](../linux/boot.log).

```
make linux-image   # OpenSBI v1.5.1 + Linux v6.6 + BusyBox + device tree -> build/linux/fw_payload.elf
make linux-sim     # the CPU die simulator with 2 cores
make linux-boot    # boot, type linux/console.txt at the shell, check the answers
make linux-boot LINUX_CORES=4      # after removing build/linux and obj_linux
```

Needs `riscv64-linux-gnu-gcc` (GCC 14 or older: Linux 6.6 does not build with
GCC 15) with its static C library, `dtc`, `flex`, `bison`, `bc`, `python3` and
Verilator 5, and `mke2fs` for the drive's contents. CI does all of it on every push.

## What runs

| Stage | Mode | What it shows about the hardware |
|---|---|---|
| OpenSBI v1.5.1, generic platform | M | finds `rv64imafdc` and the PMP, protects itself with it, sets up the PLIC, the CLINT, the UART and power-off, holds the second hart until Linux asks for it (HSM) |
| Linux 6.6 SMP (tinyconfig + `linux/kernel.config`) | S | Sv39 paging, both harts online, IPIs and TLB shootdowns through the CLINT, a timer per hart, the 8250 driver on the PLIC, FPU state per process |
| BusyBox (static, glibc, rv64gc) | U | stock compiled user space: compressed code, hardware floating point, atomics, signals and job control |
| the NVMe drive (`docs/CONTROLLERS.md`) | S | the stock `pci-host-generic`, `nvme` and `ext2` drivers: ECAM, BARs, INTx through the PLIC, DMA; a file is read, another written, unmounted, mounted and compared |
| the shell session (`linux/console.txt`) | U | typed into the UART's receive FIFO by the testbench, one line per prompt |
| power-off | S → M | SBI system reset → OpenSBI → the test device at 0x100000 → the testbench reports PASS |

```
[    0.469812] smp: Brought up 1 node, 2 CPUs
...
# nproc
2
# awk 'BEGIN { printf "pi %.15f  e %.15f  sqrt2 %.15f\n", 4*atan2(1,1), exp(1), sqrt(2) }'
pi 3.141592653589793  e 2.718281828459045  sqrt2 1.414213562373095
# for c in 1 2; do taskset $c awk ... & done; wait
cpu mask 1: zeta(2) ~ 1.644434191827
cpu mask 2: zeta(2) ~ 1.644434191827
```

`make linux-boot` fails unless both CPUs come up, those digits are right, each CPU
computes the sum, the files on the drive are right, and the machine powers off.

## The configuration

- **Simulated die:** 2 cores (the full 10-wide, 640-entry-ROB BriansRISCV),
  4 memory channels, a 256 KB L2 per core, a 2 MiB L3, memory latency 100
  cycles, and the modelled drive with 4 MB of ext2. The whole session
  takes 116 million cycles; the simulator runs 30,000 to 70,000 cycles per
  second depending on the host.
- **Device tree** (`linux/mkdts.py N`): N harts, 256 MB of the die's memory,
  the CLINT, the PLIC, the UART (ns16550a), the NVMe port
  (`pci-host-ecam-generic`) and the test device. The timebase is
  given as 10 MHz and `mtime` counts clock cycles, so one second of Linux time
  is 10 million cycles.
- **Kernel:** SMP for up to 256 CPUs, FPU, compressed instructions, console on
  the interrupt-driven 16550 (`earlycon=sbi console=ttyS0`), a built-in
  initramfs. `no4lvl` skips the Sv48/Sv57 probes.
- **BusyBox:** a small static set of applets (`linux/busybox.config`), pinned by
  commit.

## What next

- **More harts:** the kernel and the device tree take up to 256; the simulator is
  the limit.
- **Drivers for the other dies:** the link port (`docs/LINKS.md`) is reachable from
  Linux through `/dev/mem`; a driver would give the doorbells and the DMA engine
  a proper interface.
- **A distribution:** Debian riscv64 on the NVMe drive. It needs exactly this ISA.
