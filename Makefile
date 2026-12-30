.PHONY: all sim rtl cosim clean

all: sim

sim:
	cmake -S . -B build
	cmake --build build -j
	./build/bbc_sim

rtl:
	@which verilator > /dev/null || brew install verilator
	verilator --lint-only -Wall rtl/boner_core.sv

cosim:
	@which verilator > /dev/null || brew install verilator
	verilator -Wall --cc --exe --build -j 0 \
		-CFLAGS "-std=c++20 -O3 -I$(CURDIR)/sim" \
		rtl/boner_core.sv sim/CoreSim.cpp tests/tb_cosim.cpp \
		-o Vboner_core
	./obj_dir/Vboner_core

clean:
	rm -rf build obj_dir
