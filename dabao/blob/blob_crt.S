/* Header and entry point of a benchmark blob (see fc_host.h). */

    .section .blob_header, "a"
    .globl blob_header
blob_header:
    .word 0x31424346
    .word __blob_start
    .word __blob_load_size
    .word blob_entry

/* int blob_entry(const struct fc_host *host): a normal C function for the caller. */
    .section .text.blob_entry, "ax"
    .globl blob_entry
    .type blob_entry, @function
blob_entry:
    addi    sp, sp, -64
    sw      ra, 60(sp)
    sw      gp, 56(sp)
    sw      s0, 8(sp)
    sw      s1, 12(sp)
    sw      s2, 16(sp)
    sw      s3, 20(sp)
    sw      s4, 24(sp)
    sw      s5, 28(sp)
    sw      s6, 32(sp)
    sw      s7, 36(sp)
    sw      s8, 40(sp)
    sw      s9, 44(sp)
    sw      s10, 48(sp)
    sw      s11, 52(sp)
    .option push
    .option norelax
    la      gp, __global_pointer$
    .option pop

    la      t0, __data_lma
    la      t1, __data_start
    la      t2, __data_end
1:  bgeu    t1, t2, 2f
    lw      t3, 0(t0)
    sw      t3, 0(t1)
    addi    t0, t0, 4
    addi    t1, t1, 4
    j       1b
2:  la      t1, __bss_start
    la      t2, __bss_end
3:  bgeu    t1, t2, 4f
    sw      zero, 0(t1)
    addi    t1, t1, 4
    j       3b
4:  la      t0, blob_saved_sp
    sw      sp, 0(t0)
    call    blob_main
blob_return:
    lw      ra, 60(sp)
    lw      gp, 56(sp)
    lw      s0, 8(sp)
    lw      s1, 12(sp)
    lw      s2, 16(sp)
    lw      s3, 20(sp)
    lw      s4, 24(sp)
    lw      s5, 28(sp)
    lw      s6, 32(sp)
    lw      s7, 36(sp)
    lw      s8, 40(sp)
    lw      s9, 44(sp)
    lw      s10, 48(sp)
    lw      s11, 52(sp)
    addi    sp, sp, 64
    ret
    .size blob_entry, . - blob_entry

/* noreturn void blob_exit(int code): unwinds to blob_entry's caller. */
    .globl blob_exit
    .type blob_exit, @function
blob_exit:
    la      t0, blob_saved_sp
    lw      sp, 0(t0)
    j       blob_return
    .size blob_exit, . - blob_exit

/* One instruction: the calibration target for bench_count_once(). */
    .section .text.bench_empty, "ax"
    .globl bench_empty
    .type bench_empty, @function
bench_empty:
    ret
    .size bench_empty, . - bench_empty

    .section .sbss.blob_saved_sp, "aw", @nobits
    .balign 4
blob_saved_sp:
    .word 0
