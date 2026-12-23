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
#   make test        everything above except the full-size lints

CPU := rtl/cpu/riscv_mclass_pkg.sv rtl/cpu/tage_predictor.sv rtl/cpu/fetch_10wide.sv rtl/cpu/decode_10wide.sv \
       rtl/cpu/rename_10wide.sv rtl/cpu/issue_queue.sv rtl/cpu/phys_regfile.sv rtl/cpu/exec_21pipe_engine.sv \
       rtl/cpu/rob_640.sv rtl/cpu/riscv_mclass_top.sv rtl/cpu/l1d_cache.sv rtl/cpu/l1i_cache.sv \
       rtl/cpu/riscv_soc_tile.sv rtl/cpu/cpu_cluster.sv
COMMON := rtl/common/reset_sync.sv rtl/common/hbm_queue.sv rtl/common/chip_fabric.sv rtl/common/chip_periph.sv
AGI := rtl/agi/l3_slice.sv rtl/agi/rzn_engine.sv rtl/agi/graph_engine.sv rtl/agi/agi_ctrl.sv rtl/agi/agi_die.sv
RTL := $(CPU) $(COMMON) $(AGI)
CPU_RTL := $(CPU) rtl/common/reset_sync.sv rtl/common/hbm_queue.sv rtl/common/chip_periph.sv \
           rtl/agi/l3_slice.sv rtl/cpu_die/cpu_xbar.sv rtl/cpu_die/cpu_die.sv
DEFS := +define+BRV_RESET_PC=64\'h1000

# simulated configuration
SIMP := -GNCH=4 -GL3_SETS=256 -GL3_WAYS=4 -GRZN_MAXN=256 -GRZN_NB=32 -GG_VCAP=512
SIMD := -DTB_NCH=4 -DTB_TW=3

JOBS  ?= 2
RVGCC ?= riscv64-unknown-elf-gcc
RVFLAGS := -march=rv64im_zicsr_zifencei -mabi=lp64 -mcmodel=medany -static -nostdlib -nostartfiles
RVTESTS_COMMIT := d11abcf43810c3f3abcb3e033d4b7de165cd07e7
ISA_SKIP := rv64mi-p-breakpoint rv64mi-p-pmpaddr rv64ui-p-ma_data
SIM := obj_dir/Vagi_die

# CPU die simulated configuration
CPU_CORES := 8
CPU_SIMP  := -GNUM_CORES=$(CPU_CORES) -GNCH=4 -GL3_SETS=64 -GL3_WAYS=4 -GSNOOP_K=2
CPU_SIM   := obj_cpu/Vcpu_die

.PHONY: lint lint-full build sw isa cpu-lint cpu-lint-full cpu-build cpu-sw cpu-isa isa-elfs test clean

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

isa-elfs: build/riscv-tests
	mkdir -p build/isa
	cd build/riscv-tests/isa && for s in rv64ui rv64um rv64mi; do for f in $$s/*.S; do \
	  n=$$s-p-$$(basename $$f .S); case " $(ISA_SKIP) " in *" $$n "*) continue;; esac; \
	  $(RVGCC) $(RVFLAGS) -fvisibility=hidden -I../env/p -Imacros/scalar -T../env/p/link.ld $$f -o $(CURDIR)/build/isa/$$n || exit 1; \
	done; done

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

cpu-sw: $(CPU_SIM) build/sw_cpu/hello.elf build/sw_cpu/smp_demo.elf build/sw_cpu/coh_test.elf
	$(CPU_SIM) +elf=build/sw_cpu/hello.elf +elf=build/sw_cpu/smp_demo.elf +elf=build/sw_cpu/coh_test.elf +maxcycles=50000000

cpu-isa: $(CPU_SIM) isa-elfs
	$(CPU_SIM) $$(for e in build/isa/*; do echo +elf=$$e; done) +maxcycles=2000000

test: lint build sw isa cpu-lint cpu-build cpu-sw cpu-isa

clean:
	rm -rf obj_dir obj_cpu build
