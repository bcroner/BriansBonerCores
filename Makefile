# BriansBonerCores build and test.
#
#   make test        everything CI runs on every push (fast enough for a laptop)
#   make test-all    test + full-size lints + the Linux boot
#
# Blocks:
#   boner-test       BonerCore cluster, MMIO, DMA, CDCL, 4K streamer, 256-core SoC
#   agi-test         BriansAGIOptimizer die: lint, programs, riscv-tests
#   cpu-test         BriansRISCV-256 CPU die: lint, programs, riscv-tests
#   pkg-test         the package: four dies and their links, end to end
#   linux-boot       OpenSBI + SMP Linux 6.6 + BusyBox on the CPU die's RTL (docs/LINUX.md)
#   synth            Yosys gate count of boner_omnibus_mmio
#
# Tools: cmake, g++ (C++20), Verilator 5, riscv64-unknown-elf-gcc and picolibc
# (for the bare-metal programs and riscv-tests); riscv64-linux-gnu-gcc, dtc,
# flex, bison, bc, python3 (for the Linux image); yosys (for synth).

SHELL     := /bin/bash
J         ?= $(shell nproc 2>/dev/null || sysctl -n hw.ncpu 2>/dev/null || echo 2)
VERILATOR ?= verilator
RV_PREFIX ?= riscv64-unknown-elf-
B         := build

.PHONY: all test test-all clean sim \
        boner-test cosim cluster mmio cdcl-mmio cdcl cdcl-fuzz hbm4k dma soc256 \
        link l3-test mem-test sc-test pkg-lint pkg-lint-full pkg-sim pkg-sw pkg-test \
        agi-lint agi-lint-full agi-sim agi-sw agi-isa agi-test \
        cpu-lint cpu-lint-full cpu-lint-flat cpu-bench cpu-sim cpu-sw cpu-dir cpu-nvme cpu-isa cpu-test \
        riscv-tests linux-image linux-sim linux-boot synth

all: test

test: sim boner-test agi-test cpu-test pkg-test
	@echo "== make test: all passed"

test-all: test agi-lint-full cpu-lint-full pkg-lint-full linux-boot
	@echo "== make test-all: all passed"

clean:
	rm -rf build obj_dir obj_*

# ---------------------------------------------------------------- C++ model
sim:
	cmake -S . -B $(B)/cmake -DCMAKE_BUILD_TYPE=Release
	cmake --build $(B)/cmake -j $(J)
	./$(B)/cmake/bbc_sim
	./$(B)/cmake/factor_semiprime
	./$(B)/cmake/tb_driver

# ------------------------------------------------------ BonerCore accelerator
BON_CORE  := rtl/boner_core.sv
BON_CL    := $(BON_CORE) rtl/boner_cluster.sv
BON_CDCL  := rtl/boner_hbm_streamer_4k.sv rtl/boner_cdcl_dispatcher.sv rtl/boner_cdcl_hbm_top.sv
BON_MMIO  := $(BON_CL) rtl/boner_dma_2sat.sv $(BON_CDCL) rtl/boner_omnibus_mmio.sv
BON_CF    := -CFLAGS -std=c++20 -CFLAGS -O2 -CFLAGS -I$(CURDIR)/sim -CFLAGS -I$(CURDIR)/include
BON_V      = $(VERILATOR) -Wall -Wno-UNUSEDSIGNAL --cc --exe --build -j $(J) $(BON_CF)

boner-test: cosim cluster mmio cdcl-mmio cdcl cdcl-fuzz hbm4k dma soc256

cosim:
	$(BON_V) --top-module boner_core --Mdir obj_cosim -o Vcosim $(BON_CORE) sim/CoreSim.cpp tests/tb_cosim.cpp
	./obj_cosim/Vcosim
cluster:
	$(BON_V) --top-module boner_cluster --Mdir obj_cluster -o Vcluster $(BON_CL) sim/CoreSim.cpp tests/tb_cluster.cpp
	./obj_cluster/Vcluster
mmio:
	$(BON_V) --top-module boner_omnibus_mmio --Mdir obj_mmio -o Vmmio $(BON_MMIO) sim/CoreSim.cpp tests/tb_mmio.cpp
	./obj_mmio/Vmmio
cdcl-mmio:
	$(BON_V) --top-module boner_omnibus_mmio --Mdir obj_cdclmmio -o Vcdclmmio $(BON_MMIO) sim/CoreSim.cpp tests/tb_cdcl_mmio.cpp
	./obj_cdclmmio/Vcdclmmio
cdcl:
	$(BON_V) --top-module boner_cdcl_hbm_top --Mdir obj_cdcl -o Vcdcl $(BON_CDCL) tests/tb_cdcl.cpp
	./obj_cdcl/Vcdcl
cdcl-fuzz:
	$(BON_V) --top-module boner_cdcl_hbm_top --Mdir obj_cdclfuzz -o Vcdclfuzz $(BON_CDCL) tests/tb_cdcl_fuzz.cpp
	./obj_cdclfuzz/Vcdclfuzz +n=200 +seed=1
	./obj_cdclfuzz/Vcdclfuzz +n=60 +seed=2 +lat=7
hbm4k:
	$(BON_V) --top-module boner_hbm_streamer_4k --Mdir obj_hbm4k -o Vhbm4k rtl/boner_hbm_streamer_4k.sv tests/tb_hbm4k.cpp
	./obj_hbm4k/Vhbm4k
dma:
	$(BON_V) --top-module boner_dma_2sat --Mdir obj_dma -o Vdma rtl/boner_dma_2sat.sv sim/CoreSim.cpp tests/tb_dma.cpp
	./obj_dma/Vdma
soc256:
	$(BON_V) --hierarchical --top-module boner_soc_256 --Mdir obj_soc256 -o Vsoc256 $(BON_CL) rtl/boner_soc_256.sv sim/CoreSim.cpp tests/tb_soc256.cpp
	./obj_soc256/Vsoc256

synth:
	yosys -q -s synth/run_yosys.ys
	@grep -m1 -A0 "Number of cells\|cells$$" synth/boner_omnibus_mmio_stats.txt | tail -1

# ------------------------------------------------------- BriansRISCV sources
RV_CORE := rtl/cpu/riscv_mclass_pkg.sv $(filter-out rtl/cpu/riscv_mclass_pkg.sv,$(wildcard rtl/cpu/*.sv)) \
           $(wildcard rtl/common/*.sv) rtl/agi/l3_slice.sv
LINK_RTL := rtl/pkg/die_port.sv
AGI_RTL := rtl/pkg/die_link_pkg.sv $(RV_CORE) $(firstword $(LINK_RTL)) rtl/agi/agi_ctrl.sv rtl/agi/rzn_engine.sv rtl/agi/graph_engine.sv rtl/agi/agi_die.sv
NVME_RTL := rtl/pcie/pcie_pkg.sv rtl/pcie/pcie_dl.sv rtl/pcie/pcie_rc.sv rtl/pkg/line_arb.sv
CPU_RTL := rtl/pkg/die_link_pkg.sv $(RV_CORE) $(LINK_RTL) $(NVME_RTL) rtl/cpu_die/coh_dir.sv rtl/cpu_die/cpu_xbar.sv rtl/cpu_die/cpu_die.sv
VSIM     = $(VERILATOR) -Wall -Wno-fatal --cc --exe --build -j $(J) -O3 --x-assign fast --x-initial fast

# Bare-metal programs. The AGI die has no atomics (EXT_A = 0).
RV_CFLAGS = -mabi=lp64 -mcmodel=medany -O2 -nostdlib -nostartfiles -ffreestanding -fno-builtin \
            -Wl,--no-warn-rwx-segments -Isw -Isw/libc_shim -T sw/link.ld
AGI_PROGS := hello smp_demo rzn_test kb_test
CPU_PROGS := hello smp_demo coh_test l2_test load_test store_test dir_test amo_test priv_test
$(B)/sw/agi/%.elf: sw/%.c sw/crt0.S sw/link.ld $(wildcard sw/*.h)
	@mkdir -p $(@D)
	$(RV_PREFIX)gcc -march=rv64imc_zicsr_zifencei -DNUM_HARTS=4 $(RV_CFLAGS) sw/crt0.S $< -o $@
$(B)/sw/cpu/%.elf: sw/%.c sw/crt0.S sw/link.ld $(wildcard sw/*.h)
	@mkdir -p $(@D)
	$(RV_PREFIX)gcc -march=rv64imac_zicsr_zifencei -DNUM_HARTS=$(CPU_SIM_CORES) $(RV_CFLAGS) sw/crt0.S $< -o $@

# riscv-tests, pinned, built twice: with A for the CPU die, without for the AGI die.
# Not run (features the core leaves out on purpose, docs/CORE.md):
#   rv64mi-p-breakpoint  (no debug trigger module)
#   rv64ui-*-ma_data     (misaligned accesses trap; they are not done in hardware)
RVT_REPO   := https://github.com/riscv-software-src/riscv-tests.git
RVT_COMMIT := 7cd98fb4c6c96ef2b9c98f232a3538d444eb089e
# the extensions are part of the build folder's name, so that a folder left from a
# core without them is not taken for this one's
RVT_FP     := fdc
RVT_SKIP   := breakpoint|ma_data
RVT_INC    := $(firstword $(wildcard /usr/lib/picolibc/riscv64-unknown-elf/include /usr/riscv64-unknown-elf/include))
RVT_OPTS    = -static -mcmodel=medany -fvisibility=hidden -nostdlib -nostartfiles -mabi=lp64 $(if $(RVT_INC),-isystem $(RVT_INC))

$(B)/riscv-tests/src/.ok:
	rm -rf $(@D) && git clone -q $(RVT_REPO) $(@D)
	cd $(@D) && git checkout -q $(RVT_COMMIT) && git submodule update -q --init
	# the vm environment's FP probe: emit fssr as a word so a no-F toolchain assembles it
	sed -i.bak 's/jal %0, 1f; fssr x0; 1:/jal %0, 1f; .word 0x00301073; 1:/' $(@D)/env/v/vm.c
	touch $@
$(B)/riscv-tests/%/.ok: $(B)/riscv-tests/src/.ok
	rm -rf $(@D) && mkdir -p $(@D) && cp -R $(B)/riscv-tests/src/env $(B)/riscv-tests/src/isa $(@D)/
	$(MAKE) -C $(@D)/isa -k -j $(J) XLEN=64 RISCV_PREFIX=$(RV_PREFIX) \
	    RISCV_GCC_OPTS="$(RVT_OPTS) -march=$(if $(filter noa-%,$*),rv64im$(RVT_FP),rv64ima$(RVT_FP))_zicsr_zifencei" \
	    rv64ui rv64um rv64uf rv64ud rv64uc rv64mi rv64si $(if $(filter noa-%,$*),,rv64ua) > $(@D)/build.log 2>&1 || true
	touch $@
riscv-tests: $(B)/riscv-tests/a-$(RVT_FP)/.ok $(B)/riscv-tests/noa-$(RVT_FP)/.ok
rvt_list = $(shell ls $(B)/riscv-tests/$(1)/isa 2>/dev/null | grep -E '^rv64($(2))-[pv]-[a-z_0-9]+$$' | grep -v -E '$(RVT_SKIP)')

# ------------------------------------------------ BriansAGIOptimizer die
AGI_SMALL := -GNCH=4 -GL3_SETS=256 -GL3_WAYS=4 -GRZN_MAXN=256 -GG_VCAP=1024
AGI_SIM   := obj_agi/Vagi_die

agi-lint:
	$(VERILATOR) --lint-only -Wall --top-module agi_die $(AGI_SMALL) $(AGI_RTL)
agi-lint-full:
	$(VERILATOR) --lint-only -Wall --top-module agi_die $(AGI_RTL)
$(AGI_SIM): $(AGI_RTL) tb/tb_agi.cpp
	$(VSIM) --top-module agi_die $(AGI_SMALL) -CFLAGS "-O2 -std=c++20 -DTB_NCH=4 -DTB_TW=3" \
	    --Mdir obj_agi -o Vagi_die $(AGI_RTL) tb/tb_agi.cpp
agi-sim: $(AGI_SIM)
agi-sw: $(AGI_SIM) $(AGI_PROGS:%=$(B)/sw/agi/%.elf)
	$(AGI_SIM) $(AGI_PROGS:%=+elf=$(B)/sw/agi/%.elf) +maxcycles=50000000
agi-isa: $(AGI_SIM) $(B)/riscv-tests/noa-$(RVT_FP)/.ok
	$(AGI_SIM) +maxcycles=5000000 $(addprefix +elf=$(B)/riscv-tests/noa-$(RVT_FP)/isa/,$(call rvt_list,noa-$(RVT_FP),ui|um|uf|ud|uc|mi|si))
agi-test: agi-lint agi-sw agi-isa

# ------------------------------------------------ BriansRISCV-256 CPU die
CPU_SIM_CORES := 8
CPU_SMALL := -GNUM_CORES=$(CPU_SIM_CORES) -GNCH=4 -GL3_SETS=16 -GL3_WAYS=16 -GL2_SETS=64 -GL2_WAYS=4
CPU_SIM   := obj_cpu/Vcpu_die

cpu-lint:
	$(VERILATOR) --lint-only -Wall --top-module cpu_die $(CPU_SMALL) $(CPU_RTL)
# 256 tiles flattened need about 20 GB. They are one module, whose body cpu-lint
# checks, so the full-size die is checked around an empty tile made from its
# real port list. cpu-lint-flat checks CORES whole tiles (64: 6 GB, 2 min).
TILE_SHELL := $(B)/lint/riscv_soc_tile.sv
$(TILE_SHELL): rtl/cpu/riscv_soc_tile.sv
	@mkdir -p $(@D)
	{ echo '/* verilator lint_off UNUSED */ /* verilator lint_off UNDRIVEN */'; \
	  sed -n '1,/^);/p' $<; echo 'endmodule : riscv_soc_tile'; } > $@
cpu-lint-full: $(TILE_SHELL)
	$(VERILATOR) --lint-only -Wall -Wno-UNUSEDPARAM --top-module cpu_die \
	    $(patsubst rtl/cpu/riscv_soc_tile.sv,$(TILE_SHELL),$(CPU_RTL))
CORES ?= 64
cpu-lint-flat:
	$(VERILATOR) --lint-only -Wall --top-module cpu_die -GNUM_CORES=$(CORES) $(CPU_RTL)
$(CPU_SIM): $(CPU_RTL) tb/tb_cpu.cpp tb/nvme_device.hpp
	$(VSIM) --top-module cpu_die $(CPU_SMALL) -CFLAGS "-O2 -std=c++20 -DTB_NCH=4 -DTB_CORES=$(CPU_SIM_CORES) -DTB_TW=3 -I$(CURDIR)/tb" \
	    --Mdir obj_cpu -o Vcpu_die $(CPU_RTL) tb/tb_cpu.cpp
cpu-sim: $(CPU_SIM)
cpu-sw: $(CPU_SIM) $(CPU_PROGS:%=$(B)/sw/cpu/%.elf)
	$(CPU_SIM) $(CPU_PROGS:%=+elf=$(B)/sw/cpu/%.elf) +maxcycles=50000000
cpu-isa: $(CPU_SIM) $(B)/riscv-tests/a-$(RVT_FP)/.ok
	$(CPU_SIM) +maxcycles=5000000 $(addprefix +elf=$(B)/riscv-tests/a-$(RVT_FP)/isa/,$(call rvt_list,a-$(RVT_FP),ui|um|ua|uf|ud|uc|mi|si))
# the NVMe drive on its PCIe port: on a clean link, and with one beat in 300 damaged
cpu-nvme: $(CPU_SIM) $(B)/sw/cpu/nvme_test.elf
	$(CPU_SIM) +elf=$(B)/sw/cpu/nvme_test.elf +nvme +verbose +maxcycles=50000000
	$(CPU_SIM) +elf=$(B)/sw/cpu/nvme_test.elf +nvme +noise=300 +verbose +maxcycles=50000000
# the same die with a directory of two lines per slice and one invalidation per tile
# and cycle, so that lines are taken away from the cores all the time
CPU_DIRSIM    := obj_cpu_dir/Vcpu_die
CPU_DIR_PROGS := coh_test l2_test load_test dir_test amo_test
$(CPU_DIRSIM): $(CPU_RTL) tb/tb_cpu.cpp tb/nvme_device.hpp
	$(VSIM) --top-module cpu_die $(CPU_SMALL) -GDIR_SETS=2 -GDIR_WAYS=1 -GINV_K=1 \
	    -CFLAGS "-O2 -std=c++20 -DTB_NCH=4 -DTB_CORES=$(CPU_SIM_CORES) -DTB_TW=3 -I$(CURDIR)/tb" \
	    --Mdir obj_cpu_dir -o Vcpu_die $(CPU_RTL) tb/tb_cpu.cpp
cpu-dir: $(CPU_DIRSIM) $(CPU_DIR_PROGS:%=$(B)/sw/cpu/%.elf)
	$(CPU_DIRSIM) $(CPU_DIR_PROGS:%=+elf=$(B)/sw/cpu/%.elf) +maxcycles=50000000
cpu-test: cpu-lint cpu-sw cpu-dir cpu-nvme cpu-isa

# one core with its full-size L2 (1 MiB), a 4 MiB L3 and memory at 100 cycles; then the
# same core without an L2; then eight cores that store at the same time
cpu-bench: $(B)/sw/cpu/mem_bench.elf $(B)/sw/cpu/dir_test.elf
	set -e; for sets in 2048 0; do \
	  $(VSIM) --top-module cpu_die -GNUM_CORES=1 -GNCH=16 -GL3_SETS=256 -GL3_WAYS=16 -GL2_SETS=$$sets \
	    -CFLAGS "-O2 -std=c++20 -DTB_NCH=16 -DTB_CORES=1 -DTB_TW=3" --Mdir obj_bench$$sets -o Vcpu_die $(CPU_RTL) tb/tb_cpu.cpp > /dev/null; \
	  echo "== L2 with $$sets sets"; obj_bench$$sets/Vcpu_die +elf=$< +maxcycles=20000000; done
	$(VSIM) --top-module cpu_die -GNUM_CORES=$(CPU_SIM_CORES) -GNCH=8 -GL3_SETS=64 -GL3_WAYS=16 -GL2_SETS=64 -GL2_WAYS=4 \
	    -CFLAGS "-O2 -std=c++20 -DTB_NCH=8 -DTB_CORES=$(CPU_SIM_CORES) -DTB_TW=3" --Mdir obj_bench_smp -o Vcpu_die $(CPU_RTL) tb/tb_cpu.cpp > /dev/null
	@echo "== $(CPU_SIM_CORES) cores, 8 slices"; obj_bench_smp/Vcpu_die +elf=$(B)/sw/cpu/dir_test.elf +maxcycles=20000000

# ------------------------------------------------ the package: four dies, six links
PKG_RTL   := rtl/arch/lint.vlt rtl/sc/lint.vlt rtl/pkg/die_link_pkg.sv rtl/pkg/link_phy_pkg.sv rtl/arch/brians_arch_pkg.sv \
             rtl/mem/mem_pkg.sv rtl/mem/mem_ctrl.sv rtl/mem/mem_channels.sv $(filter-out rtl/pkg/%,$(NVME_RTL)) $(RV_CORE) \
             rtl/agi/agi_ctrl.sv rtl/agi/rzn_engine.sv rtl/agi/graph_engine.sv rtl/agi/agi_die.sv \
             rtl/cpu_die/coh_dir.sv rtl/cpu_die/cpu_xbar.sv rtl/cpu_die/cpu_die.sv \
             $(filter-out %/brians_arch_pkg.sv,$(wildcard rtl/arch/*.sv)) $(wildcard rtl/sc/*.sv) $(BON_MMIO) \
             $(filter-out %_pkg.sv,$(wildcard rtl/pkg/*.sv)) rtl/pkg/bonercores_pkg.sv
PKG_SMALL := -GCPU_CORES=2 -GCPU_NCH=4 -GCPU_SETS=16 -GCPU_WAYS=16 \
             -GAGI_CORES=2 -GAGI_NCH=4 -GAGI_SETS=256 -GAGI_WAYS=4 -GRZN_MAXN=256 -GG_VCAP=1024 \
             -GCPU_L2_SETS=64 -GCPU_L2_WAYS=4 -GSC_LANES=1 -GSC_NCH=4 -GSC_SETS=64 -GSC_WAYS=4 \
             -GARCH_ROWS=2 -GARCH_COLS=2 -GARCH_GROUP=4 -GARCH_NCH=4 -GARCH_SETS=64 -GARCH_WAYS=4 -GMEM_QD=4
PKG_V     := --timescale 1ns/1ps
PKG_SIM   := obj_pkg/Vbonercores_pkg

pkg-lint:
	$(VERILATOR) --lint-only -Wall $(PKG_V) --top-module bonercores_pkg $(PKG_SMALL) $(PKG_RTL)
# in two runs, to stay within 15 GB: the package with a small BriansArch die, then
# that die with its full 16 x 16 tile. Its gate group has 16 units here: at 256 the
# network has 32,768 ports, more than Verilator can expand in that memory
pkg-lint-full: $(TILE_SHELL)
	$(VERILATOR) --lint-only -Wall -Wno-UNUSEDPARAM $(PKG_V) --top-module bonercores_pkg -GARCH_ROWS=4 -GARCH_COLS=4 -GARCH_GROUP=4 \
	    $(patsubst rtl/cpu/riscv_soc_tile.sv,$(TILE_SHELL),$(PKG_RTL))
	$(VERILATOR) --lint-only -Wall -Wno-UNUSEDPARAM $(PKG_V) --top-module arch_die -GGROUP_UNITS=16 $(PKG_RTL)
$(PKG_SIM): $(PKG_RTL) tb/tb_pkg.cpp tb/dram.hpp tb/nvme_device.hpp
	$(VSIM) $(PKG_V) --top-module bonercores_pkg $(PKG_SMALL) -CFLAGS "-O2 -std=c++20 -I$(CURDIR)/tb" \
	    --Mdir obj_pkg -o Vbonercores_pkg $(PKG_RTL) tb/tb_pkg.cpp
pkg-sim: $(PKG_SIM)
$(B)/sw/pkg/%.elf: sw/%.c sw/crt0.S sw/link.ld $(wildcard sw/*.h)
	@mkdir -p $(@D)
	$(RV_PREFIX)gcc -march=rv64imc_zicsr_zifencei -DNUM_HARTS=2 $(RV_CFLAGS) sw/crt0.S $< -o $@
# the package test carries the Supercompute workers' program and a compiled gate-group program
$(B)/sw/pkg/worker_sat3.bin: sw/sc/worker_sat3.c sw/sc/entry.S sw/sc/link.ld
	@mkdir -p $(@D)
	$(RV_PREFIX)gcc -march=rv64imac_zicsr_zifencei_zicbom -mabi=lp64 -mcmodel=medany -O2 -ffreestanding -static -nostdlib \
	    -nostartfiles -T sw/sc/link.ld sw/sc/entry.S sw/sc/worker_sat3.c -o $(@:.bin=.elf)
	$(RV_PREFIX)objcopy -O binary $(@:.bin=.elf) $@
	test $$(stat -c %s $@) -le 1984
$(B)/sw/pkg/group_adder.h: tools/gen_group.cpp $(wildcard tools/*.hpp)
	@mkdir -p $(@D)
	$(CXX) -std=c++20 -O2 $< -o $(B)/gen_group
	$(B)/gen_group 4 24 > $@
$(B)/sw/pkg/pkg_test.elf: sw/pkg_test.c sw/pkg_blobs.S $(B)/sw/pkg/worker_sat3.bin $(B)/sw/pkg/group_adder.h sw/crt0.S sw/link.ld $(wildcard sw/*.h)
	$(RV_PREFIX)gcc -march=rv64imc_zicsr_zifencei -DNUM_HARTS=2 $(RV_CFLAGS) -I$(B)/sw/pkg -Wa,-I$(B)/sw/pkg sw/crt0.S sw/pkg_blobs.S $< -o $@
pkg-sw: $(PKG_SIM) $(B)/sw/pkg/pkg_test.elf $(B)/sw/pkg/pkg_agi.elf
	$(PKG_SIM) +cpu=$(B)/sw/pkg/pkg_test.elf +agi=$(B)/sw/pkg/pkg_agi.elf
# two die ports and a link under random traffic, at three link latencies
link:
	set -e; for lat in 1 8 30; do \
	  $(VERILATOR) -Wall --cc --exe --build -j $(J) -O3 -CFLAGS "-O2 -std=c++20" --top-module link_pair -GLAT=$$lat \
	    --Mdir obj_link_$$lat -o Vlink_pair rtl/pkg/die_link_pkg.sv rtl/pkg/link_phy_pkg.sv rtl/pkg/link_ctrl.sv rtl/pkg/die_link.sv \
	    rtl/pkg/die_port.sv tb/link_pair.sv tests/tb_link.cpp > /dev/null; \
	  for seed in 1 2 3; do ./obj_link_$$lat/Vlink_pair +seed=$$seed || exit 1; done; done
# the Supercompute die alone: 3SAT workers against brute force
SC_RTL    := rtl/sc/lint.vlt rtl/pkg/die_link_pkg.sv rtl/agi/l3_slice.sv rtl/common/reset_sync.sv rtl/common/chip_fabric.sv \
             rtl/common/hbm_queue.sv $(wildcard rtl/sc/*.sv) $(BON_MMIO) rtl/pkg/die_port.sv rtl/pkg/die_memory.sv rtl/pkg/lane_mem.sv \
             rtl/pkg/sc_die.sv
sc-test: $(B)/sw/pkg/worker_sat3.bin
	$(VSIM) $(PKG_V) --top-module sc_die -GNL=1 -GNCH=4 -GL3_SETS=64 -GL3_WAYS=4 -CFLAGS "-O2 -std=c++20" --Mdir obj_sc -o Vsc_die \
	    $(SC_RTL) tests/tb_sc.cpp > /dev/null
	obj_sc/Vsc_die $< 10 5
	obj_sc/Vsc_die $< 4 8
# an L3 slice against a reference memory: tiny caches, so that lines fight
l3-test:
	set -e; for v in "-GSETS=4 -GWAYS=4" "-GSETS=4 -GWAYS=2 -GNMSHR=4" "-GSETS=2 -GWAYS=5"; do d=obj_l3_$$(echo $$v | tr -dc 0-9); \
	  $(VERILATOR) -Wall --cc --exe --build -j $(J) -O3 -GCAW=16 -GTW=7 $$v -CFLAGS "-O2 -std=c++20" --top-module l3_slice \
	    --Mdir $$d -o Vl3_slice rtl/agi/l3_slice.sv tests/tb_l3.cpp > /dev/null; \
	  for seed in 1 2 3; do ./$$d/Vl3_slice $$seed || exit 1; done; done
# a memory controller against a DRAM model that checks the timing rules: the
# defaults, refresh every 300 cycles, and a small queue
mem-test:
	set -e; i=0; for v in "-CFLAGS -DTB_FAST" "-GtREFI=300 -GtRFC=60 -CFLAGS -DTB_REFI=300 -CFLAGS -DTB_RFC=60" "-GQD=4"; do i=$$((i + 1)); \
	  $(VERILATOR) -Wall --cc --exe --build -j $(J) -O3 -GTW=6 $$v -CFLAGS "-O2 -std=c++20 -I$(CURDIR)/tb" --top-module mem_ctrl \
	    --Mdir obj_mem_$$i -o Vmem_ctrl rtl/mem/mem_pkg.sv rtl/mem/mem_ctrl.sv tests/tb_mem.cpp > /dev/null; \
	  ./obj_mem_$$i/Vmem_ctrl 1 && ./obj_mem_$$i/Vmem_ctrl 2; done
pkg-test: link l3-test mem-test sc-test pkg-lint pkg-sw

# ------------------------------------------------ Linux on the CPU die
# harts: 1, 2 or 4
LINUX_CORES := 2
LINUX_SIM := obj_linux/Vcpu_die
LINUX_ELF := $(B)/linux/fw_payload.elf

linux-image: $(LINUX_ELF)
$(LINUX_ELF): linux/build.sh linux/mkdts.py $(addprefix linux/,init initramfs.list busybox.config kernel.config)
	linux/build.sh $(B)/linux $(LINUX_CORES)
# the drive: 4 MB of ext2 with one file in it
$(B)/linux/disk.img: Makefile
	@mkdir -p $(B)/linux/disk
	echo "Hello from the NVMe drive!" > $(B)/linux/disk/hello.txt
	rm -f $@ && mke2fs -q -t ext2 -d $(B)/linux/disk $@ 4M
$(LINUX_SIM): $(CPU_RTL) tb/tb_cpu.cpp tb/nvme_device.hpp
	$(VSIM) --top-module cpu_die -GNUM_CORES=$(LINUX_CORES) -GNCH=4 -GL3_SETS=512 -GL3_WAYS=16 -GL2_SETS=512 -GL2_WAYS=8 \
	    -CFLAGS "-O2 -std=c++20 -DTB_NCH=4 -DTB_CORES=$(LINUX_CORES) -DTB_TW=3 -I$(CURDIR)/tb" \
	    --Mdir obj_linux -o Vcpu_die $(CPU_RTL) tb/tb_cpu.cpp
linux-sim: $(LINUX_SIM)
linux-boot: $(LINUX_SIM) $(LINUX_ELF) $(B)/linux/disk.img
	$(LINUX_SIM) +elf=$(LINUX_ELF) +disk=$(B)/linux/disk.img +maxcycles=300000000 +progress=5000000 +verbose +type=linux/console.txt | tee $(B)/linux/boot.log
	@for want in "smp: Brought up 1 node, $(LINUX_CORES) CPUs" "Hello from Linux user space" "Hello from the NVMe drive!" \
	    "the file on the drive is right" "pi 3.141592653589793  e 2.718281828459045" \
	    $(if $(filter 1,$(LINUX_CORES)),,"cpu mask 1: zeta(2) ~ 1.644434191827" "cpu mask 2: zeta(2) ~ 1.644434191827") "ALL TESTS PASSED"; do \
	    grep -q -F "$$want" $(B)/linux/boot.log || { echo "missing from the boot log: $$want"; exit 1; }; done
