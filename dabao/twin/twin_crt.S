/* Startup of the QEMU twin: qemu-system-riscv32 -M virt -bios none, M-mode. */

    .section .twin.start, "ax"
    .globl _start
_start:
    la      sp, __twin_stack_top
    la      t0, twin_trap_entry
    csrw    mtvec, t0
    csrw    mcountinhibit, zero
    call    twin_main
1:  j       1b

    .balign 4
twin_trap_entry:
    la      sp, __twin_stack_top
    csrr    a0, mcause
    csrr    a1, mepc
    csrr    a2, mtval
    call    twin_trap
1:  j       1b
