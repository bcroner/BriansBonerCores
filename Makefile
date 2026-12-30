.PHONY: all sim rtl cosim cluster mmio dma synth soc256 clean

all: sim

sim:
	cmake -S . -B build
	cmake --build build -j
	./build/bbc_sim

rtl:
	@which verilator > /dev/null || brew install verilator
	verilator --lint-only -Wall rtl/boner_core.sv rtl/boner_cluster.sv

cosim:
	@which verilator > /dev/null || brew install verilator
	verilator -Wall --cc --exe --build -j 0 \
		-CFLAGS "-std=c++20 -O3 -I$(CURDIR)/sim -I$(CURDIR)/include" \
		rtl/boner_core.sv sim/CoreSim.cpp tests/tb_cosim.cpp \
		-o Vboner_core
	./obj_dir/Vboner_core

cluster:
	@which verilator > /dev/null || brew install verilator
	verilator -Wall -Wno-UNUSEDSIGNAL --cc --exe --build -j 0 --top-module boner_cluster \
		-CFLAGS "-std=c++20 -O3 -I$(CURDIR)/sim -I$(CURDIR)/include" \
		rtl/boner_core.sv rtl/boner_cluster.sv sim/CoreSim.cpp tests/tb_cluster.cpp \
		-o Vboner_cluster
	./obj_dir/Vboner_cluster

clean:
	rm -rf build obj_dir

mmio:
	@which verilator > /dev/null || brew install verilator
	verilator -Wall -Wno-UNUSEDSIGNAL --cc --exe --build -j 0 --top-module boner_omnibus_mmio \
		-CFLAGS "-std=c++20 -O3 -I$(CURDIR)/sim -I$(CURDIR)/include" \
		rtl/boner_core.sv rtl/boner_dma_2sat.sv rtl/boner_cluster.sv rtl/boner_omnibus_mmio.sv sim/CoreSim.cpp tests/tb_mmio.cpp \
		-o Vboner_omnibus_mmio
	./obj_dir/Vboner_omnibus_mmio

dma:
	@which verilator > /dev/null || brew install verilator
	verilator -Wall --cc --exe --build -j 0 --top-module boner_dma_2sat \
		-CFLAGS "-std=c++20 -O3 -I$(CURDIR)/sim -I$(CURDIR)/include" \
		rtl/boner_dma_2sat.sv sim/CoreSim.cpp tests/tb_dma.cpp \
		-o Vboner_dma_2sat
	./obj_dir/Vboner_dma_2sat

synth:
	@which yosys > /dev/null || brew install yosys
	yosys -s synth/run_yosys.ys

soc256:
	@which verilator > /dev/null || brew install verilator
	verilator --hierarchical -Wall -Wno-UNUSEDSIGNAL --cc --exe --build -j 0 --top-module boner_soc_256 \
		-CFLAGS "-std=c++20 -O3 -I$(CURDIR)/sim -I$(CURDIR)/include" \
		rtl/boner_core.sv rtl/boner_cluster.sv rtl/boner_soc_256.sv sim/CoreSim.cpp tests/tb_soc256.cpp \
		-o Vboner_soc_256
	./obj_dir/Vboner_soc_256
