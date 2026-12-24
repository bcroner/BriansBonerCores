# BriansBonerCores: build and verification of the dies in this repository.
#
# BriansAGIOptimizer (AGI die):
#   make lint        Verilator lint of the whole die, all warnings (small configuration)
#   make lint-full   lint at full size: 128 HBM channels, 2.5 GiB of L3, 1024-neuron layers
#   make build       die simulator: 4 full cores, 4 HBM channels, 256 KiB of L3
#   make sw          C programs: hello, smp_demo, rzn_test, kb_test
#   make isa         official riscv-tests on the die's CPU (through L1s, L3 and the HBM model)
#
# BriansRISCV-256 (CPU die):
#   make cpu-lint      lint, all warnings (8 cores)
#   make cpu-lint-full lint at full size: 256 cores, 8 store lanes, 128 channels, 2 GiB of L3
#   make cpu-build     die simulator: 8 full cores, 2 store lanes, 4 channels, 64 KiB of L3
#   make cpu-sw        hello, smp_demo, coh_test on all 8 harts
#   make cpu-isa       official riscv-tests on the CPU die
#
# Linux on the CPU die (docs/LINUX.md):
#   make linux-image   OpenSBI + Linux 6.6 + device tree as build/linux/fw_payload.elf
#   make linux-sim     a 1-core CPU die simulator (2 MiB L3)
#   make linux-boot    boot it, console on stdout, progress on stderr
#
#   make test        everything above except the full-size lints and Linux

CPU := rtl/cpu/riscv_mclass_pkg.sv rtl/cpu/tage_predictor.sv rtl/cpu/fetch_10wide.sv rtl/cpu/decode_10wide.sv \
       rtl/cpu/rename_10wide.sv rtl/cpu/issue_queue.sv rtl/cpu/phys_regfile.sv rtl/cpu/exec_21pipe_engine.sv \
       rtl/cpu/rob_640.sv rtl/cpu/riscv_mclass_top.sv rtl/cpu/l1d_cache.sv rtl/cpu/l1i_cache.sv \
       rtl/cpu/mmu.sv rtl/cpu/riscv_soc_tile.sv rtl/cpu/cpu_cluster.sv
COMMON := rtl/common/reset_sync.sv rtl/common/hbm_queue.sv rtl/common/chip_fabric.sv rtl/common/plic.sv rtl/common/chip_periph.sv
AGI := rtl/agi/l3_slice.sv rtl/agi/rzn_engine.sv rtl/agi/graph_engine.sv rtl/agi/agi_ctrl.sv rtl/agi/agi_die.sv
RTL := $(CPU) $(COMMON) $(AGI)
CPU_RTL := $(CPU) rtl/common/reset_sync.sv rtl/common/hbm_queue.sv rtl/common/plic.sv rtl/common/chip_periph.sv \
           rtl/agi/l3_slice.sv rtl/cpu_die/cpu_xbar.sv rtl/cpu_die/cpu_die.sv
DEFS := +define+BRV_RESET_PC=64\'h1000

# simulated configuration
SIMP := -GNCH=4 -GL3_SETS=256 -GL3_WAYS=4 -GRZN_MAXN=256 -GRZN_NB=32 -GG_VCAP=512
SIMD := -DTB_NCH=4 -DTB_TW=3

JOBS  ?= 2
RVGCC ?= riscv64-unknown-elf-gcc
RVFLAGS := -march=rv64ima_zicsr_zifencei -mabi=lp64 -mcmodel=medany -static -nostdlib -nostartfiles
RVTESTS_COMMIT := d11abcf43810c3f3abcb3e033d4b7de165cd07e7
ISA_SKIP := rv64mi-p-breakpoint rv64mi-p-pmpaddr rv64ui-p-ma_data rv64ui-v-ma_data

# riscv-tests: $(1) output directory, $(2) -march, $(3) p suites, $(4) v suites
define build_isa
	mkdir -p $(1)
	rm -rf build/env && cp -r build/riscv-tests/env build/env && \
	  sed -i 's/fssr x0;/.word 0x00301073;/' build/env/v/vm.c
	cd build/riscv-tests/isa && for s in $(3); do for f in $$s/*.S; do \
	  n=$$s-p-$$(basename $$f .S); case " $(ISA_SKIP) " in *" $$n "*) continue;; esac; \
	  $(RVGCC) -march=$(2) -mabi=lp64 -mcmodel=medany -static -nostdlib -nostartfiles -fvisibility=hidden \
	    -I../env/p -Imacros/scalar -T../env/p/link.ld $$f -o $(CURDIR)/$(1)/$$n || exit 1; \
	done; done; \
	for s in $(4); do for f in $$s/*.S; do \
	  n=$$s-v-$$(basename $$f .S); case " $(ISA_SKIP) " in *" $$n "*) continue;; esac; \
	  $(RVGCC) -march=$(2) -mabi=lp64 -mcmodel=medany -static -nostdlib -nostartfiles -fvisibility=hidden \
	    -DENTROPY=0x$$(echo $$n | md5sum | cut -c 1-7) -std=gnu99 -O2 -I$(CURDIR)/build/env/v -I$(CURDIR)/sw/libc_shim -Imacros/scalar \
	    -T$(CURDIR)/build/env/v/link.ld $(CURDIR)/build/env/v/entry.S $(CURDIR)/build/env/v/*.c $$f -o $(CURDIR)/$(1)/$$n || exit 1; \
	done; done
endef
SIM := obj_dir/Vagi_die

# CPU die simulated configuration
CPU_CORES := 8
CPU_SIMP  := -GNUM_CORES=$(CPU_CORES) -GNCH=4 -GL3_SETS=64 -GL3_WAYS=4 -GSNOOP_K=2
CPU_SIM   := obj_cpu/Vcpu_die

.PHONY: lint lint-full build sw isa cpu-lint cpu-lint-full cpu-build cpu-sw cpu-isa isa-elfs cpu-isa-elfs linux-sim linux-image linux-boot test clean

lint:
	verilator --lint-only -Wall $(DEFS) -GNCH=4 -GL3_SETS=64 -GL3_WAYS=4 -GRZN_MAXN=256 -GG_VCAP=1024 --top-module agi_die $(RTL)

lint-full:
	verilator --lint-only -Wall $(DEFS) --top-module agi_die $(RTL)

$(SIM): $(RTL) tb/tb_agi.cpp
	verilator -O2 --cc --exe --build -j $(JOBS) -Wno-fatal -Wno-lint -Wno-style $(DEFS) $(SIMP) \
	  --top-module agi_die $(RTL) tb/tb_agi.cpp -CFLAGS "-O1 -std=c++20 $(SIMD)"

build: $(SIM)

build/sw/%.elf: sw/%.c sw/crt0.S sw/link.ld sw/brv.h sw/agi.h
	mkdir -p build/sw
	$(RVGCC) $(RVFLAGS) -O2 -ffreestanding -Wl,--no-warn-rwx-segments -T sw/link.ld sw/crt0.S $< -o $@

sw: $(SIM) build/sw/hello.elf build/sw/smp_demo.elf build/sw/rzn_test.elf build/sw/kb_test.elf
	$(SIM) +elf=build/sw/hello.elf +elf=build/sw/smp_demo.elf +maxcycles=50000000
	$(SIM) +elf=build/sw/rzn_test.elf +elf=build/sw/kb_test.elf +maxcycles=200000000

build/riscv-tests:
	git clone --recursive https://github.com/riscv-software-src/riscv-tests build/riscv-tests
	cd build/riscv-tests && git checkout -q $(RVTESTS_COMMIT) && git submodule update -q --init --recursive

# AGI die (cores without atomics): user, machine and supervisor tests, and the
# user tests again under virtual memory (env/v: S-mode kernel, U-mode test)
isa-elfs: build/riscv-tests
	rm -rf build/isa
	$(call build_isa,build/isa,rv64im_zicsr_zifencei,rv64ui rv64um rv64mi rv64si,rv64ui rv64um)

# CPU die: the same plus the A extension
cpu-isa-elfs: build/riscv-tests
	rm -rf build/isa_a
	$(call build_isa,build/isa_a,rv64ima_zicsr_zifencei,rv64ui rv64um rv64ua rv64mi rv64si,rv64ui rv64um rv64ua)

isa: $(SIM) isa-elfs
	$(SIM) $$(for e in build/isa/*; do echo +elf=$$e; done) +maxcycles=2000000

# ---------------- CPU die ----------------
cpu-lint:
	verilator --lint-only -Wall $(DEFS) -GNUM_CORES=8 -GNCH=4 -GL3_SETS=64 -GL3_WAYS=4 -GSNOOP_K=2 --top-module cpu_die $(CPU_RTL)

cpu-lint-full:
	verilator --lint-only -Wall $(DEFS) --top-module cpu_die $(CPU_RTL)

$(CPU_SIM): $(CPU_RTL) tb/tb_cpu.cpp
	verilator -O2 --cc --exe --build -j $(JOBS) --Mdir obj_cpu -Wno-fatal -Wno-lint -Wno-style $(DEFS) $(CPU_SIMP) \
	  --top-module cpu_die $(CPU_RTL) tb/tb_cpu.cpp -CFLAGS "-O1 -std=c++20 -DTB_NCH=4 -DTB_TW=3 -DTB_CORES=$(CPU_CORES)"

cpu-build: $(CPU_SIM)

build/sw_cpu/%.elf: sw/%.c sw/crt0.S sw/link.ld sw/brv.h
	mkdir -p build/sw_cpu
	$(RVGCC) $(RVFLAGS) -O2 -ffreestanding -DNUM_HARTS=$(CPU_CORES) -Wl,--no-warn-rwx-segments -T sw/link.ld sw/crt0.S $< -o $@

cpu-sw: $(CPU_SIM) build/sw_cpu/hello.elf build/sw_cpu/smp_demo.elf build/sw_cpu/coh_test.elf build/sw_cpu/amo_test.elf build/sw_cpu/priv_test.elf
	$(CPU_SIM) +elf=build/sw_cpu/hello.elf +elf=build/sw_cpu/smp_demo.elf +elf=build/sw_cpu/coh_test.elf \
	  +elf=build/sw_cpu/amo_test.elf +elf=build/sw_cpu/priv_test.elf +maxcycles=50000000

# ---------------- Linux on the CPU die ----------------
LINUX_SIMP := -GNUM_CORES=1 -GNCH=4 -GL3_SETS=1024 -GL3_WAYS=8 -GSNOOP_K=1
LINUX_SIM  := obj_linux/Vcpu_die

$(LINUX_SIM): $(CPU_RTL) tb/tb_cpu.cpp
	verilator -O3 --x-assign fast --x-initial fast --cc --exe --build -j $(JOBS) --Mdir obj_linux -Wno-fatal \
	  -Wno-lint -Wno-style $(DEFS) $(LINUX_SIMP) --top-module cpu_die $(CPU_RTL) tb/tb_cpu.cpp \
	  -CFLAGS "-O2 -std=c++20 -DTB_NCH=4 -DTB_TW=1 -DTB_CORES=1"

linux-sim: $(LINUX_SIM)

build/linux/fw_payload.elf: linux/build.sh linux/briansriscv.dts linux/kernel.config linux/init.S linux/initramfs.list
	linux/build.sh build/linux

linux-image: build/linux/fw_payload.elf

linux-boot: $(LINUX_SIM) build/linux/fw_payload.elf
	$(LINUX_SIM) +elf=build/linux/fw_payload.elf +verbose +progress=10000000 +maxcycles=4000000000

cpu-isa: $(CPU_SIM) cpu-isa-elfs
	$(CPU_SIM) $$(for e in build/isa_a/*; do echo +elf=$$e; done) +maxcycles=2000000

test: lint build sw isa cpu-lint cpu-build cpu-sw cpu-isa

clean:
	rm -rf obj_dir obj_cpu obj_linux build
