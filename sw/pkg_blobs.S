# The Supercompute workers' program (sw/sc), as the CPU die sends it to the die.
    .section .rodata
    .balign 64
    .globl sc_worker, sc_worker_end
sc_worker:
    .incbin "worker_sat3.bin"
    .balign 64
sc_worker_end:
