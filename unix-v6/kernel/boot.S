/*
 * F64 boot for the V6 stage-B skeleton.  Replaces bkunix high.S
 * (PDP-11 vector setup + unixmain call + rti into user mode).
 *
 * Written in RISC-V assembly syntax for clang's integrated
 * assembler; rv2f64.py translates each word to the F64 encoding
 * (same registers/CSR numbers, F64 sstatus bits).  "sret" becomes
 * F64 ERET.  See README.md.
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
2:  call    unixmain        /* V6 name retained; never returns */
3:  j       3b

    .globl f64_halt
    .align 2
f64_halt:
    csrw    stvec, zero
    ebreak
1:  j       1b

/*
 * enter_user(pc, sp): drop to U mode at pc with stack sp.
 * F64 SPP polarity: SPP=1 means "previous mode was U", so ERET
 * with SPP=1 enters U.  SPIE=1 so interrupts come on in user mode.
 * sscratch must already hold the trap-stack top (trap_init does it,
 * and trap entry restores it before every return).
 */
    .globl enter_user
    .align 2
enter_user:
    csrw    sepc, a0
    mv      sp, a1
    mv      a0, a2          /* arg for user code (msg pointer) */
    li      t0, 6           /* SPIE(2) | SPP(4): ERET -> U, SIE on */
    csrw    sstatus, t0
    sret

/*
 * user_stub: the stage-B "icode".  Runs in U mode; every service
 * is an ecall with the V6 syscall number in a7, args in a0..a2
 * (PDP-11 V6 passed args inline after the trap instruction; that
 * convention cannot survive separate I/D or paging, so registers).
 *   getpid (20) -> a0
 *   write  (4)  fd=1, buf, len
 *   exit   (1)  status = pid + 41  (so the banner proves getpid)
 */
    .section .text.user, "ax"
    .globl user_stub
    .align 2
user_stub:
    mv      s1, a0          /* msg pointer, copied with the stub */
    li      a7, 20
    ecall                   /* getpid */
    mv      s0, a0
    li      a7, 4
    li      a0, 1
    mv      a1, s1
    li      a2, 41
    ecall                   /* write(1, user_msg, 41) */
    li      a7, 1
    addi    a0, s0, 41
    ecall                   /* exit(pid+41); kernel does not return */
1:  j       1b
    .section .rodata
    .globl user_msg
    .globl user_end
user_msg:
    .ascii "user: hello via ecall write, pid in exit\n"
    /* length above must match: count checked: 41 */
user_end:
