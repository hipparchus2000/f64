/*
 * Emulator harness (stage A only, NOT the kernel): installs a
 * trap handler so the real ecall syscall path runs in f64-emu
 * before a V6 kernel exists.  Dispatch is in harness.c.
 * F64 notes: sstatus SPP=1 means previous mode U (inverted vs
 * RISC-V); we run in S, trap entry records SPP=0, sret/ERET
 * returns to S.  RISC-V syntax for clang; rv2f64 translates.
 */
    .section .text.boot, "ax"
    .globl _start
    .align 2
_start:
    la      sp, __stack_top
    la      t0, __trap_entry
    csrw    stvec, t0
    la      t0, __trap_stack_top
    csrw    sscratch, t0
    /* Copy the exec ABI block to the top of the real stack:
     * crt0 leaves sp at the block and main's frames grow down
     * from there, so the block must not sit above .rodata
     * (first version overwrote vfprintf's jump table). */
    la      sp, __stack_top
    addi    sp, sp, -256
    la      t0, __argv_block
    mv      t1, sp
    li      t2, 32              /* 32 quads: argc+argv+envp */
1:  ld      t3, 0(t0)
    sd      t3, 0(t1)
    addi    t0, t0, 8
    addi    t1, t1, 8
    addi    t2, t2, -1
    bnez    t2, 1b
    j       _v6_start

    .section .text.trap, "ax"
    .globl __trap_entry
    .align 2
__trap_entry:
    csrrw   sp, sscratch, sp    /* sp=trap stack, sscratch=user sp */
    addi    sp, sp, -128
    sd      ra, 0(sp)
    sd      t0, 8(sp)
    sd      t1, 16(sp)
    sd      t2, 24(sp)
    sd      a0, 32(sp)
    sd      a1, 40(sp)
    sd      a2, 48(sp)
    sd      a3, 56(sp)
    sd      a4, 64(sp)
    sd      a5, 72(sp)
    sd      a6, 80(sp)
    sd      a7, 88(sp)
    /* dispatch(nr=a7, a0..a5): shift into a0..a6 */
    mv      a6, a5
    mv      a5, a4
    mv      a4, a3
    mv      a3, a2
    mv      a2, a1
    mv      a1, a0
    mv      a0, a7
    call    __harness_dispatch
    sd      a0, 32(sp)          /* result into saved a0 slot */
    csrr    t0, sepc
    addi    t0, t0, 4           /* skip ecall */
    csrw    sepc, t0
    ld      ra, 0(sp)
    ld      t0, 8(sp)
    ld      t1, 16(sp)
    ld      t2, 24(sp)
    ld      a0, 32(sp)
    ld      a1, 40(sp)
    ld      a2, 48(sp)
    ld      a3, 56(sp)
    ld      a4, 64(sp)
    ld      a5, 72(sp)
    ld      a6, 80(sp)
    ld      a7, 88(sp)
    addi    sp, sp, 128
    csrrw   sp, sscratch, sp
    sret                        /* F64 ERET after rv2f64 */

    .section .bss.trap_stack, "aw", @nobits
    .align 4
    .space 8192
    .globl __trap_stack_top
__trap_stack_top:
