# BriansBonerCores build and test.
#
#   make test        everything CI runs on every push (fast enough for a laptop)
#   make test-all    test + full-size lints + the Linux boot
#
# Blocks:
#   boner-test       BonerCore cluster, MMIO, DMA, CDCL, 4K streamer, 256-core SoC
#   agi-test         BriansAGIOptimizer die: lint, programs, riscv-tests
#   cpu-test         BriansRISCV-256 CPU die: lint, programs, riscv-tests
#   package-test     the die-to-die links, and all four dies working together
#   linux-boot       OpenSBI + Linux 6.6 on the CPU die's RTL (see docs/LINUX.md)
#   synth            Yosys gate count of boner_omnibus_mmio
#
# Tools: cmake, g++ (C++20), Verilator 5, riscv64-unknown-elf-gcc and picolibc
# (for the bare-metal programs and riscv-tests); riscv64-linux-gnu-gcc, dtc,
# flex, bison, bc (for the Linux image); yosys (for synth).

SHELL     := /bin/bash
J         ?= $(shell nproc 2>/dev/null || sysctl -n hw.ncpu 2>/dev/null || echo 2)
VERILATOR ?= verilator
RV_PREFIX ?= riscv64-unknown-elf-
B         := build

.PHONY: all test test-all clean sim \
        boner-test cosim cluster mmio cdcl-mmio cdcl cdcl-fuzz hbm4k dma soc256 \
        agi-lint agi-lint-full agi-sim agi-sw agi-isa agi-test \
        cpu-lint cpu-lint-full cpu-sim cpu-sw cpu-isa cpu-test \
        link package-lint package-sim package-sw package-test \
        riscv-tests linux-image linux-sim linux-boot synth

all: test

test: sim boner-test agi-test cpu-test package-test
	@echo "== make test: all passed"

test-all: test agi-lint-full cpu-lint-full linux-boot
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
           $(wildcard rtl/common/*.sv) rtl/agi/l3_slice.sv rtl/link/die_port.sv
AGI_RTL := $(RV_CORE) rtl/agi/agi_ctrl.sv rtl/agi/rzn_engine.sv rtl/agi/graph_engine.sv rtl/agi/agi_die.sv
CPU_RTL := $(RV_CORE) rtl/cpu_die/cpu_xbar.sv rtl/cpu_die/cpu_die.sv
VSIM     = $(VERILATOR) -Wall -Wno-fatal --cc --exe --build -j $(J) -O3 --x-assign fast --x-initial fast

# Bare-metal programs. The AGI die has no atomics (EXT_A = 0).
RV_CFLAGS = -mabi=lp64 -mcmodel=medany -O2 -nostdlib -nostartfiles -ffreestanding -fno-builtin \
            -Wl,--no-warn-rwx-segments -Isw -Isw/libc_shim -T sw/link.ld
AGI_PROGS := hello smp_demo rzn_test kb_test
CPU_PROGS := hello smp_demo coh_test amo_test priv_test
$(B)/sw/agi/%.elf: sw/%.c sw/crt0.S sw/link.ld $(wildcard sw/*.h)
	@mkdir -p $(@D)
	$(RV_PREFIX)gcc -march=rv64im_zicsr_zifencei -DNUM_HARTS=4 $(RV_CFLAGS) sw/crt0.S $< -o $@
$(B)/sw/cpu/%.elf: sw/%.c sw/crt0.S sw/link.ld $(wildcard sw/*.h)
	@mkdir -p $(@D)
	$(RV_PREFIX)gcc -march=rv64ima_zicsr_zifencei -DNUM_HARTS=$(CPU_SIM_CORES) $(RV_CFLAGS) sw/crt0.S $< -o $@

# riscv-tests, pinned, built twice: with A for the CPU die, without for the AGI die.
# Not run (features the core leaves out on purpose, docs/CORE.md):
#   rv64mi-p-breakpoint  (no debug trigger module)
#   rv64mi-p-pmpaddr     (no PMP)
#   rv64ui-*-ma_data     (misaligned accesses trap; they are not done in hardware)
RVT_REPO   := https://github.com/riscv-software-src/riscv-tests.git
RVT_COMMIT := 7cd98fb4c6c96ef2b9c98f232a3538d444eb089e
RVT_SKIP   := breakpoint|pmpaddr|ma_data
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
	    RISCV_GCC_OPTS="$(RVT_OPTS) -march=$(if $(filter noa,$*),rv64im,rv64ima)_zicsr_zifencei" \
	    rv64ui rv64um rv64mi rv64si $(if $(filter noa,$*),,rv64ua) > $(@D)/build.log 2>&1 || true
	touch $@
riscv-tests: $(B)/riscv-tests/a/.ok $(B)/riscv-tests/noa/.ok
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
agi-isa: $(AGI_SIM) $(B)/riscv-tests/noa/.ok
	$(AGI_SIM) +maxcycles=5000000 $(addprefix +elf=$(B)/riscv-tests/noa/isa/,$(call rvt_list,noa,ui|um|mi|si))
agi-test: agi-lint agi-sw agi-isa

# ------------------------------------------------ BriansRISCV-256 CPU die
# TB_TW below is clog2(cores + 1): the package links have a crossbar port too
CPU_SIM_CORES := 8
CPU_SMALL := -GNUM_CORES=$(CPU_SIM_CORES) -GNCH=4 -GL3_SETS=16 -GL3_WAYS=16 -GSNOOP_K=2
CPU_SIM   := obj_cpu/Vcpu_die

cpu-lint:
	$(VERILATOR) --lint-only -Wall --top-module cpu_die $(CPU_SMALL) $(CPU_RTL)
cpu-lint-full:
	$(VERILATOR) --lint-only -Wall --top-module cpu_die $(CPU_RTL)
$(CPU_SIM): $(CPU_RTL) tb/tb_cpu.cpp
	$(VSIM) --top-module cpu_die $(CPU_SMALL) -CFLAGS "-O2 -std=c++20 -DTB_NCH=4 -DTB_CORES=$(CPU_SIM_CORES) -DTB_TW=4" \
	    --Mdir obj_cpu -o Vcpu_die $(CPU_RTL) tb/tb_cpu.cpp
cpu-sim: $(CPU_SIM)
cpu-sw: $(CPU_SIM) $(CPU_PROGS:%=$(B)/sw/cpu/%.elf)
	$(CPU_SIM) $(CPU_PROGS:%=+elf=$(B)/sw/cpu/%.elf) +maxcycles=50000000
cpu-isa: $(CPU_SIM) $(B)/riscv-tests/a/.ok
	$(CPU_SIM) +maxcycles=5000000 $(addprefix +elf=$(B)/riscv-tests/a/isa/,$(call rvt_list,a,ui|um|ua|mi|si))
cpu-test: cpu-lint cpu-sw cpu-isa

# ------------------------------------------------ the package: four dies and six links
LINK_RTL  := rtl/link/die_link_dir.sv rtl/link/die_link.sv
PKG_RTL   := $(CPU_RTL) $(filter-out $(RV_CORE),$(AGI_RTL)) $(LINK_RTL) rtl/link/die_stub.sv rtl/package/boner_package.sv
PKG_CORES := 2
PKG_SMALL := -GCPU_CORES=$(PKG_CORES) -GNCH=4 -GCPU_L3_SETS=16 -GCPU_L3_WAYS=16 -GSNOOP_K=2 \
             -GAGI_L3_SETS=256 -GAGI_L3_WAYS=4 -GRZN_MAXN=256 -GG_VCAP=1024
PKG_SIM   := obj_pkg/Vboner_package
LINK_CFGS := 16-8-8 64-1-1 8-20-4

link:
	set -e; for c in $(LINK_CFGS); do IFS=- read w l n <<< $$c; \
	  $(VERILATOR) -Wall --cc --exe --build -j $(J) -O3 -CFLAGS "-O2 -std=c++20" --top-module link_pair \
	    -GWIDTH=$$w -GLAT=$$l -GCREDITS=$$n --Mdir obj_link_$$c -o Vlink_pair \
	    $(LINK_RTL) rtl/link/die_port.sv tb/link_pair.sv tests/tb_link.cpp > /dev/null; \
	  ./obj_link_$$c/Vlink_pair +name=$$c; done
package-lint:
	$(VERILATOR) --lint-only -Wall --top-module boner_package $(PKG_SMALL) $(PKG_RTL)
$(PKG_SIM): $(PKG_RTL) tb/tb_package.cpp
	$(VSIM) --top-module boner_package $(PKG_SMALL) -CFLAGS "-O2 -std=c++20 -DTB_NCH=4 -DTB_CTW=2 -DTB_ATW=3" \
	    --Mdir obj_pkg -o Vboner_package $(PKG_RTL) tb/tb_package.cpp
package-sim: $(PKG_SIM)
$(B)/sw/pkg/pkg_cpu.elf: sw/pkg_cpu.c sw/crt0.S sw/link.ld $(wildcard sw/*.h)
	@mkdir -p $(@D)
	$(RV_PREFIX)gcc -march=rv64ima_zicsr_zifencei -DNUM_HARTS=$(PKG_CORES) $(RV_CFLAGS) sw/crt0.S $< -o $@
$(B)/sw/pkg/pkg_agi.elf: sw/pkg_agi.c sw/crt0.S sw/link.ld $(wildcard sw/*.h)
	@mkdir -p $(@D)
	$(RV_PREFIX)gcc -march=rv64im_zicsr_zifencei -DNUM_HARTS=4 $(RV_CFLAGS) sw/crt0.S $< -o $@
package-sw: $(PKG_SIM) $(B)/sw/pkg/pkg_cpu.elf $(B)/sw/pkg/pkg_agi.elf
	$(PKG_SIM) +cpu=$(B)/sw/pkg/pkg_cpu.elf +agi=$(B)/sw/pkg/pkg_agi.elf
	$(PKG_SIM) +cpu=$(B)/sw/pkg/pkg_cpu.elf +agi=$(B)/sw/pkg/pkg_agi.elf +hbmlat=7
package-test: link package-lint package-sw

# ------------------------------------------------ Linux on the CPU die
LINUX_SIM := obj_linux/Vcpu_die
LINUX_ELF := $(B)/linux/fw_payload.elf

linux-image: $(LINUX_ELF)
$(LINUX_ELF): linux/build.sh linux/init.S linux/initramfs.list linux/kernel.config linux/briansriscv.dts
	linux/build.sh $(B)/linux
$(LINUX_SIM): $(CPU_RTL) tb/tb_cpu.cpp
	$(VSIM) --top-module cpu_die -GNUM_CORES=1 -GNCH=4 -GL3_SETS=512 -GL3_WAYS=16 -GSNOOP_K=1 \
	    -CFLAGS "-O2 -std=c++20 -DTB_NCH=4 -DTB_CORES=1 -DTB_TW=1" \
	    --Mdir obj_linux -o Vcpu_die $(CPU_RTL) tb/tb_cpu.cpp
linux-sim: $(LINUX_SIM)
linux-boot: $(LINUX_SIM) $(LINUX_ELF)
	$(LINUX_SIM) +elf=$(LINUX_ELF) +maxcycles=100000000 +progress=5000000 +verbose | tee $(B)/linux/boot.log
	@grep -q "Hello from Linux user space" $(B)/linux/boot.log && grep -q "ALL TESTS PASSED" $(B)/linux/boot.log
