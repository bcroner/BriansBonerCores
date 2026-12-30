.PHONY: all sim rtl clean

all: sim

sim:
	cmake -S . -B build
	cmake --build build -j
	./build/bbc_sim

rtl:
	@which verilator > /dev/null || (echo "Install verilator via: brew install verilator" && exit 1)
	verilator --lint-only -Wall rtl/boner_core.sv

clean:
	rm -rf build obj_dir
