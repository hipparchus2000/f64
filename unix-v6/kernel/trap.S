/*
 * Trap entry, context switch (savu/retu), spl -- replaces bkunix
 * mch.S.  Frame layout is struct trapframe in v6f64.h (32 slots).
 *
 * Contract: while any task/user code runs, sscratch holds the
 * trap-stack top.  Entry swaps sp<->sscratch, saves the full
 * integer context on the interrupted stack, runs trap_handler()
 * on the trap stack, restores, ERETs.  Nested traps are not
 * supported (hardware clears SIE on entry; a fault inside the
 * handler is fatal) -- same policy as the F64 FreeRTOS port.
 */
    .section .text.trap, "ax"
    .globl trap_entry
    .align 2
trap_entry:
    csrrw   sp, sscratch, sp    /* sp = trap stack, sscratch = old sp */
    addi    sp, sp, -32
    sd      t0, 0(sp)
    sd      t1, 8(sp)
    sd      t2, 16(sp)
    csrr    t1, sscratch        /* interrupted sp */
    addi    t1, t1, -256        /* t1 = trapframe */
    sd      ra, 16(t1)
    sd      gp, 24(t1)
    sd      tp, 32(t1)
    ld      t2, 0(sp)
    sd      t2, 40(t1)          /* t0 */
    ld      t2, 8(sp)
    sd      t2, 48(t1)          /* t1 */
    ld      t2, 16(sp)
    sd      t2, 56(t1)          /* t2 */
    sd      s0, 64(t1)
    sd      s1, 72(t1)
    sd      a0, 80(t1)
    sd      a1, 88(t1)
    sd      a2, 96(t1)
    sd      a3, 104(t1)
    sd      a4, 112(t1)
    sd      a5, 120(t1)
    sd      a6, 128(t1)
    sd      a7, 136(t1)
    sd      s2, 144(t1)
    sd      s3, 152(t1)
    sd      s4, 160(t1)
    sd      s5, 168(t1)
    sd      s6, 176(t1)
    sd      s7, 184(t1)
    sd      s8, 192(t1)
    sd      s9, 200(t1)
    sd      s10, 208(t1)
    sd      s11, 216(t1)
    sd      t3, 224(t1)
    sd      t4, 232(t1)
    sd      t5, 240(t1)
    sd      t6, 248(t1)
    csrr    t2, sepc
    sd      t2, 0(t1)
    csrr    t2, sstatus
    sd      t2, 8(t1)
    addi    sp, sp, 32          /* trap stack top */
    addi    sp, sp, -16
    sd      t1, 0(sp)           /* save tf across the C call */
    mv      a0, t1              /* trap_handler(tf) */
    call    trap_handler
    /* Restore from the (possibly edited) frame, unless the
     * handler switched stacks via retu and never returned. */
    ld      sp, 0(sp)
    ld      t0, 0(sp)
    csrw    sepc, t0
    ld      t0, 8(sp)
    csrw    sstatus, t0
    la      t0, cur_kstack_top
    ld      t0, 0(t0)
    csrw    sscratch, t0
    ld      ra, 16(sp)
    ld      gp, 24(sp)
    ld      tp, 32(sp)
    ld      t1, 48(sp)
    ld      t2, 56(sp)
    ld      s0, 64(sp)
    ld      s1, 72(sp)
    ld      a0, 80(sp)
    ld      a1, 88(sp)
    ld      a2, 96(sp)
    ld      a3, 104(sp)
    ld      a4, 112(sp)
    ld      a5, 120(sp)
    ld      a6, 128(sp)
    ld      a7, 136(sp)
    ld      s2, 144(sp)
    ld      s3, 152(sp)
    ld      s4, 160(sp)
    ld      s5, 168(sp)
    ld      s6, 176(sp)
    ld      s7, 184(sp)
    ld      s8, 192(sp)
    ld      s9, 200(sp)
    ld      s10, 208(sp)
    ld      s11, 216(sp)
    ld      t3, 224(sp)
    ld      t4, 232(sp)
    ld      t5, 240(sp)
    ld      t6, 248(sp)
    ld      t0, 40(sp)
    addi    sp, sp, 256
    sret                        /* F64 ERET after translation */

/*
 * savu(label) / retu(label): V6 kernel context switch, cleaned up.
 * PDP-11 savu saved only sp+r5 and retu returned through the
 * caller's frame; here the full callee-saved set is saved and
 * savu returns 0 first time, 1 when resumed by retu.  Callers in
 * slp.c (sleep/psig path) must be adjusted to test the return --
 * recorded in BLOCKERS.md.
 * struct label { long ra, sp, s[12]; }
 */
    .globl savu
    .align 2
savu:
    sd      ra, 0(a0)
    sd      sp, 8(a0)
    sd      s0, 16(a0)
    sd      s1, 24(a0)
    sd      s2, 32(a0)
    sd      s3, 40(a0)
    sd      s4, 48(a0)
    sd      s5, 56(a0)
    sd      s6, 64(a0)
    sd      s7, 72(a0)
    sd      s8, 80(a0)
    sd      s9, 88(a0)
    sd      s10, 96(a0)
    sd      s11, 104(a0)
    li      a0, 0
    ret

    .globl retu
    .align 2
retu:
    ld      ra, 0(a0)
    ld      sp, 8(a0)
    ld      s0, 16(a0)
    ld      s1, 24(a0)
    ld      s2, 32(a0)
    ld      s3, 40(a0)
    ld      s4, 48(a0)
    ld      s5, 56(a0)
    ld      s6, 64(a0)
    ld      s7, 72(a0)
    ld      s8, 80(a0)
    ld      s9, 88(a0)
    ld      s10, 96(a0)
    ld      s11, 104(a0)
    li      a0, 1               /* savu() resumes returning 1 */
    ret

/* spl7/spl0/splx: V6 priority levels collapse to SIE on/off.
 * spl7 returns the old sstatus; splx restores its SIE bit. */
    .globl spl7
    .align 2
spl7:
    csrrci  a0, sstatus, 1      /* clear SIE (bit0), return old */
    ret
    .globl spl0
    .align 2
spl0:
    csrrsi  zero, sstatus, 1
    ret
    .globl splx
    .align 2
splx:
    andi    a0, a0, 1
    beqz    a0, 1f
    csrrsi  zero, sstatus, 1
    ret
1:  csrrci  zero, sstatus, 1
    ret

    .section .bss.trap_stack, "aw", @nobits
    .align 4
    .globl __trap_stack_bottom
__trap_stack_bottom:
    .space 8192
    .globl __trap_stack_top
__trap_stack_top:

    .section .text.trap, "ax"
/* resume_user(tf, usp): restore full frame, sp=usp, ERET to U. */
    .globl resume_user
    .align 2
resume_user:
    mv      sp, a0
    mv      t3, a1
    ld      t0, 0(sp)
    csrw    sepc, t0
    ld      t0, 8(sp)
    csrw    sstatus, t0
    la      t0, cur_kstack_top
    ld      t0, 0(t0)
    csrw    sscratch, t0
    ld      ra, 16(sp)
    ld      gp, 24(sp)
    ld      tp, 32(sp)
    ld      t1, 48(sp)
    ld      t2, 56(sp)
    ld      s0, 64(sp)
    ld      s1, 72(sp)
    ld      a0, 80(sp)
    ld      a1, 88(sp)
    ld      a2, 96(sp)
    ld      a3, 104(sp)
    ld      a4, 112(sp)
    ld      a5, 120(sp)
    ld      a6, 128(sp)
    ld      a7, 136(sp)
    ld      s2, 144(sp)
    ld      s3, 152(sp)
    ld      s4, 160(sp)
    ld      s5, 168(sp)
    ld      s6, 176(sp)
    ld      s7, 184(sp)
    ld      s8, 192(sp)
    ld      s9, 200(sp)
    ld      s10, 208(sp)
    ld      s11, 216(sp)
    ld      t4, 232(sp)
    ld      t5, 240(sp)
    ld      t6, 248(sp)
    ld      t0, 40(sp)
    mv      sp, t3
    sret
