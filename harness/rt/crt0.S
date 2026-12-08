/* Startup for qemu-system-riscv32 -M virt -bios none: M-mode, RAM at 0x80000000. */

    .section .text.start, "ax"
    .globl _start
_start:
    .option push
    .option norelax
    la      gp, __global_pointer$
    .option pop
    la      sp, __stack_top
    la      t0, rt_trap_entry
    csrw    mtvec, t0
    csrw    mcountinhibit, zero

    la      t0, __bss_start
    la      t1, __bss_end
1:  bgeu    t0, t1, 2f
    sw      zero, 0(t0)
    addi    t0, t0, 4
    j       1b
2:
    call    main
    call    exit

    .balign 4
rt_trap_entry:
    la      sp, __stack_top
    csrr    a0, mcause
    csrr    a1, mepc
    csrr    a2, mtval
    call    rt_trap

/* One instruction: the calibration target for bench_count_once(). */
    .section .text.bench_empty, "ax"
    .globl bench_empty
    .type bench_empty, @function
bench_empty:
    ret
    .size bench_empty, . - bench_empty
