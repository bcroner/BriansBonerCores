#!/usr/bin/env python3
"""Device tree of the BriansRISCV-256 CPU die for N harts and M MB of memory.

    linux/mkdts.py N [M] > briansriscv.dts

mtime counts clock cycles and the timebase is given as 10 MHz, so one second
of Linux time is 10 million simulated cycles.
"""
import sys

n = int(sys.argv[1]) if len(sys.argv) > 1 else 1
mb = int(sys.argv[2]) if len(sys.argv) > 2 else 256

cpus = "".join(f"""
		cpu{h}: cpu@{h:x} {{
			device_type = "cpu";
			reg = <{h}>;
			status = "okay";
			compatible = "riscv";
			riscv,isa = "rv64imafdc_zicsr_zifencei";
			riscv,isa-base = "rv64i";
			riscv,isa-extensions = "i", "m", "a", "f", "d", "c", "zicsr", "zifencei";
			mmu-type = "riscv,sv39";

			cpu{h}_intc: interrupt-controller {{
				#interrupt-cells = <1>;
				interrupt-controller;
				compatible = "riscv,cpu-intc";
			}};
		}};
""" for h in range(n))
clint = ", ".join(f"<&cpu{h}_intc 3>, <&cpu{h}_intc 7>" for h in range(n))
plic = ", ".join(f"<&cpu{h}_intc 11>, <&cpu{h}_intc 9>" for h in range(n))

print(f"""/dts-v1/;

/ {{
	#address-cells = <2>;
	#size-cells = <2>;
	compatible = "bcroner,briansriscv-256";
	model = "BriansRISCV-256 CPU die ({n} of 256 harts, Verilator)";

	chosen {{
		bootargs = "earlycon=sbi console=ttyS0 loglevel=8 no4lvl";
		stdout-path = "/soc/serial@10000000";
	}};

	cpus {{
		#address-cells = <1>;
		#size-cells = <0>;
		timebase-frequency = <10000000>;
{cpus}	}};

	memory@80000000 {{
		device_type = "memory";
		reg = <0x0 0x80000000 0x0 {mb << 20:#x}>;
	}};

	poweroff {{
		compatible = "syscon-poweroff";
		regmap = <&test>;
		offset = <0x0>;
		value = <0x5555>;
	}};

	soc {{
		#address-cells = <2>;
		#size-cells = <2>;
		compatible = "simple-bus";
		ranges;

		clint@2000000 {{
			compatible = "sifive,clint0", "riscv,clint0";
			reg = <0x0 0x2000000 0x0 0x10000>;
			interrupts-extended = {clint};
		}};

		plic: interrupt-controller@c000000 {{
			compatible = "sifive,plic-1.0.0", "riscv,plic0";
			reg = <0x0 0xc000000 0x0 0x4000000>;
			#address-cells = <0>;
			#interrupt-cells = <1>;
			interrupt-controller;
			riscv,ndev = <31>;
			interrupts-extended = {plic};
		}};

		serial@10000000 {{
			compatible = "ns16550a";
			reg = <0x0 0x10000000 0x0 0x100>;
			clock-frequency = <10000000>;
			interrupt-parent = <&plic>;
			interrupts = <1>;
		}};

		/* the NVMe drive's root port (rtl/pcie/pcie_rc.sv) */
		pcie@20100000 {{
			compatible = "pci-host-ecam-generic";
			device_type = "pci";
			reg = <0x0 0x20100000 0x0 0x100000>;
			bus-range = <0 0>;
			#address-cells = <3>;
			#size-cells = <2>;
			ranges = <0x02000000 0x0 0x28000000 0x0 0x28000000 0x0 0x08000000>;
			dma-coherent;
			#interrupt-cells = <1>;
			interrupt-map-mask = <0 0 0 7>;
			interrupt-map = <0 0 0 1 &plic 3>;
		}};

		test: test@100000 {{
			compatible = "sifive,test1", "sifive,test0", "syscon";
			reg = <0x0 0x100000 0x0 0x1000>;
		}};
	}};
}};""")
