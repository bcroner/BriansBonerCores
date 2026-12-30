# BriansBonerCores (`v1.0.0`)

Custom multi-core SystemVerilog RTL & cycle-accurate C++20 hardware/software co-design accelerator built for **`bcroner/getfactors`** (256-variable 3SAT-to-2SAT implication propagation and search-space carry advancement), **`BriansDB`** delta-compressed columnar storage, and general-purpose preemptive scheduling on **`BriansOmnibus`**.

## Architecture Highlights
- **4-Core Coherent Cluster (`rtl/boner_cluster.sv`):** Four `boner_core` instances with round-robin shared L1 cache arbitration (`0 -> 1 -> 2 -> 3`) and cycle-accurate write-snoop invalidation broadcasts.
- **256-Bit Vector Register File (`vregs[0..31]`):** Holds 8× 32-bit 3SAT clauses/2SAT edges or 256-bit variable truth/falsity and search-space `Z` vectors directly in registers without spilling.
- **Preemptive Hardware Trap Controller:** Supports `irq_sched`, `mepc` (`0x341`), `mcause` (`0x342`), `mtvec` (`0x305`), `CSRRW`, and `MRET` for zero-overhead task slicing in `CoreScheduler`.
- **100% Cycle-Accurate Verilator Cosimulation:** Lockstep verification between `rtl/boner_core.sv` and `bbc::BonerCore` (`make cosim` and `make cluster`).

## `BriansArch` Custom ISA (`OP_BRIANS = 7'b0001011`)

| Mnemonic | `funct3` | Operands | Cycle Latency | Hardware Function |
| :--- | :---: | :--- | :---: | :--- |
| **`SAT3_EVAL`** | `3'b000` | `rd, rs1, rs2` | 1 | Evaluates 1 packed 3SAT clause (`rs1`) against 64-bit assignment (`rs2`). |
| **`BDB_PACK`** | `3'b001` | `rd, rs1, rs2` | 1 | Packs 4× 16-bit columnar deltas (`rs1 - rs2`) into 64 bits for `BriansDB`. |
| **`SAT3_EVAL_V8`** | `3'b010` | `rd, vs1, rs2` | 1 | Evaluates 8 packed 3SAT clauses (`vs1[255:0]`) in parallel -> 8-bit SAT mask. |
| **`VLOAD_3SAT`** | `3'b011` | `vd, rs1, imm` | 1 | Streams 8 consecutive 32-bit 3SAT clauses (256 bits) from `dmem` into `vd`. |
| **`IMP2_STEP_V8`** | `3'b100` | `vd, vs1, vs2` | 1 | Fires 8× 2SAT implication edges (`vs1`) across 256-bit `trues`/`falses` (`vs2`/`vs2+1`); flags contradiction in `x31`. |
| **`Z_CARRY_ADV`** | `3'b101` | `vd, vs1, rs2` | 1 | Clears bits `< ix` (`rs2`) of 256-bit `Z` (`vs1`), adds `1 << ix` with carry, writes `Z_next` to `vd` & `ix_next` to `x30`. |

## Quickstart

```bash
make sim                   # Build & run C++20 preemptive 4-core scheduler
./build/factor_semiprime   # Run 4-core chops semiprime factorization benchmark
make cosim                 # Run Verilator RTL vs C++20 cycle-accurate cosimulation
make cluster               # Run 4-core coherent cluster RR arbiter & snoop testbench
```
