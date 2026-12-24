# Linux on the BriansRISCV-256 CPU die

Linux 6.6 boots on the CPU die's RTL in Verilator, from reset to a user-space
program and back to power-off, in **41.5 million cycles**: about five
minutes of simulation on one host core. The full console output is in
[`linux/boot.log`](../linux/boot.log).

```
make linux-image   # OpenSBI v1.5.1 + Linux v6.6 + device tree -> build/linux/fw_payload.elf
make linux-sim     # a 1-core CPU die simulator
make linux-boot    # boot; console on stdout, progress on stderr
```

Needs `riscv64-linux-gnu-gcc` (GCC 14 or older: Linux 6.6 does not build with
GCC 15), `dtc`, `flex`, `bison`, `bc` and Verilator 5.
CI does all three on every push.

## What runs

| Stage | Mode | What it shows about the hardware |
|---|---|---|
| OpenSBI v1.5.1, generic platform | M | finds the base ISA `rv64ima` and priv spec 1.12, no PMP; sets up the PLIC, the CLINT (`aclint-mswi`, `aclint-mtimer` at 10 MHz), the 8250 UART console and `syscon-poweroff`; delegates to S-mode |
| Linux 6.6 (tinyconfig + `linux/kernel.config`) | S | Sv39 paging (4- and 5-level probed, not present), the riscv-intc and the PLIC (31 sources, 2 contexts), the SBI timer and console, no ASIDs |
| `/init` (`linux/init.S`, no C library) | U | system calls, `mount` of `/proc`, reading `/proc/cpuinfo`, then `reboot(POWER_OFF)` |
| power-off | S → M | SBI system reset → OpenSBI → the test device at 0x100000 → the testbench reports PASS |

```
Hello from Linux user space on BriansRISCV!

processor	: 0
hart		: 0
isa		: rv64ima_zicsr_zifencei
mmu		: sv39

/init: powering off
[    2.404465] reboot: Power down
fw_payload.elf               PASS  41489736 cycles
```

## The configuration

- **Simulated die:** 1 core (the full 10-wide, 640-entry-ROB BriansRISCV),
  4 memory channels, a 2 MiB L3, memory latency 100 cycles. The core runs
  the boot at an IPC of about 1, and the simulator at about 120,000–160,000
  cycles per second.
- **Device tree** (`linux/briansriscv.dts`): 256 MB of the die's memory,
  `riscv,isa = "rv64ima_zicsr_zifencei"`, Sv39, the CLINT, the PLIC, the UART
  (ns16550a) and the test device. The timebase is 10 MHz and `mtime` counts
  clock cycles, so one second of Linux time is 10 million cycles. The map
  matches QEMU's `virt` machine, so the same image also boots there
  (`-M virt -cpu rv64,c=false,f=false,d=false,...`), which is a quick check of
  the software side.
- **Kernel:** no compressed instructions, no FPU, no SMP, console through
  SBI (`earlycon=sbi console=hvc0`), a built-in initramfs. `no4lvl` skips
  the Sv48/Sv57 probes.

## Changes to the platform for this

- UART: the line control register and the divisor latch (DLAB), so
  OpenSBI's 8250 init doesn't print its divisor as a character.
- The CPU die and its crossbar can be built with a single core.
- The testbench prints progress (`+progress=N`).

## What next

- **More harts:** boot with SMP (OpenSBI's HSM, Linux's IPIs through the
  CLINT), on 2, 4 and 8 cores.
- **A shell:** a UART that receives (RX FIFO, interrupt through the PLIC) and
  BusyBox, for an interactive console.
- **Floating point,** so stock distribution user spaces run.
