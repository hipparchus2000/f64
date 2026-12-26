/*
 * F64 FreeRTOS port: boot, trap entry, context save/restore.
 *
 * Written in RISC-V assembly syntax because that is what clang's
 * integrated assembler accepts; tools/rv2f64.py translates every word
 * to the F64 encoding (same registers, same CSR numbers, F64 sstatus
 * bit positions -- see portmacro.h).  "sret" below becomes F64 ERET.
 *
 * Context frame: 32 x 8-byte slots at the top of the interrupted
 * task's stack; TCB->pxTopOfStack (first TCB member) points at it.
 *   [0] pc (sepc)        [1] sstatus
 *   [2] ra  [3] gp  [4] tp  [5] t0  [6] t1  [7] t2
 *   [8] s0  [9] s1  [10..17] a0..a7  [18..27] s2..s11  [28..31] t3..t6
 * Restored sp = frame + 256.  No FP/vector state: FS/VS stay 0.
 *
 * Trap stack: one dedicated stack, its top kept in sscratch while a
 * task runs.  Trap entry swaps sp<->sscratch, saves the task context
 * on the task stack, then runs the C handler on the trap stack.
 * Nested traps are not supported (SIE is cleared by hardware on
 * entry; a fault inside the handler is fatal and reported by the
 * emulator trace) -- same policy as the F64 BSP shim.
 *
 * SPDX-License-Identifier: MIT
 */

    .section .text.boot, "ax"
    .globl _start
    .align 2
_start:
    la      sp, __stack_top
    la      gp, __global_pointer$
    la      t0, __bss_start
    la      t1, __bss_end
1:  bgeu    t0, t1, 2f
    sd      zero, 0(t0)
    addi    t0, t0, 8
    j       1b
2:  call    main
    /* main only returns on a fatal error path. */
    csrw    stvec, zero
    ebreak
3:  j       3b

    .globl f64_halt
    .align 2
f64_halt:
    csrw    stvec, zero
    ebreak
1:  j       1b

    .section .text.trap, "ax"
    .globl f64_trap_entry
    .align 2
f64_trap_entry:
    csrrw   sp, sscratch, sp        /* sp = trap stack, sscratch = task sp */
    addi    sp, sp, -32
    sd      t0, 0(sp)
    sd      t1, 8(sp)
    sd      t2, 16(sp)
    la      t0, pxCurrentTCB
    ld      t0, 0(t0)               /* t0 = pxCurrentTCB */
    csrr    t1, sscratch            /* t1 = interrupted task sp */
    addi    t1, t1, -256            /* t1 = context frame */
    sd      t1, 0(t0)               /* pxCurrentTCB->pxTopOfStack = frame */
    sd      ra, 16(t1)
    sd      gp, 24(t1)
    sd      tp, 32(t1)
    ld      t2, 0(sp)
    sd      t2, 40(t1)              /* t0 */
    ld      t2, 8(sp)
    sd      t2, 48(t1)              /* t1 */
    ld      t2, 16(sp)
    sd      t2, 56(t1)              /* t2 */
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
    sd      t2, 0(t1)               /* resume pc */
    csrr    t2, sstatus
    sd      t2, 8(t1)               /* SPIE holds the task's SIE */
    addi    sp, sp, 32              /* back to trap stack top */
    call    f64_trap_handler        /* may switch pxCurrentTCB */
    /* fall through to restore */

    .globl f64_restore_context
    .align 2
f64_restore_context:
    la      t0, pxCurrentTCB
    ld      t0, 0(t0)
    ld      sp, 0(t0)               /* sp = frame of task to run */
    ld      t0, 0(sp)
    csrw    sepc, t0
    ld      t0, 8(sp)
    csrw    sstatus, t0             /* ERET: SIE <- SPIE, mode <- SPP */
    la      t0, __trap_stack_top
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
    sret                            /* F64 ERET after translation */

    .section .bss.trap_stack, "aw", @nobits
    .align 4
    .globl __trap_stack_bottom
__trap_stack_bottom:
    .space 4096
    .globl __trap_stack_top
__trap_stack_top:
