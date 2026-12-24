# /init for the BriansRISCV Linux boot test: no C library.
# Prints a line, reads /proc/cpuinfo to the console, then powers off.
    .section .text
    .globl _start
_start:
    li    a7, 64                  # write(1, msg, len)
    li    a0, 1
    la    a1, msg
    la    a2, msg_end
    sub   a2, a2, a1
    ecall

    li    a7, 40                  # mount("proc", "/proc", "proc", 0, 0)
    la    a0, procfs
    la    a1, procdir
    la    a2, procfs
    li    a3, 0
    li    a4, 0
    ecall

    li    a7, 56                  # openat(AT_FDCWD, "/proc/cpuinfo", O_RDONLY)
    li    a0, -100
    la    a1, path
    li    a2, 0
    ecall
    bltz  a0, 2f
    mv    s0, a0
1:  li    a7, 63                  # read(fd, buf, 512)
    mv    a0, s0
    la    a1, buf
    li    a2, 512
    ecall
    blez  a0, 2f
    mv    a2, a0                  # write(1, buf, n)
    li    a7, 64
    li    a0, 1
    la    a1, buf
    ecall
    j     1b

2:  li    a7, 64
    li    a0, 1
    la    a1, bye
    la    a2, bye_end
    sub   a2, a2, a1
    ecall

    li    a7, 142                 # reboot(MAGIC1, MAGIC2, POWER_OFF)
    li    a0, 0xfee1dead
    li    a1, 672274793
    li    a2, 0x4321fedc
    ecall
3:  j     3b

    .section .rodata
msg:    .ascii "\nHello from Linux user space on BriansRISCV!\n\n"
msg_end:
path:   .asciz "/proc/cpuinfo"
procfs: .asciz "proc"
procdir: .asciz "/proc"
bye:    .ascii "\n/init: powering off\n"
bye_end:
    .section .bss
buf:    .space 512
