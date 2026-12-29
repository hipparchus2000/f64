/*
 * F64/LP64 crt0 for V6 userland.  Derived from bkunix (MIT,
 * see LICENSE-bkunix); V6 under the Caldera licence
 * (Caldera-License).  Written in RISC-V syntax for clang;
 * rv2f64 translates it word-for-word to F64.
 *
 * Exec ABI (kernel -> user, DESIGN.md): sp points at
 *   [argc][argv[0]]...[argv[argc-1]][0][envp[0]]...[0]
 * all 8-byte slots, sp 16-byte aligned.  Replaces the PDP-11
 * crt0 stack walk (argc in a 16-bit word, argv after it).
 */
    .section .text.boot, "ax"
    .globl _v6_start
    .weak _start
    .align 2
_start:
_v6_start:
    la      gp, __global_pointer$
    /* zero .bss (loader may already have; harmless either way) */
    la      t0, __bss_start
    la      t1, __bss_end
1:  bgeu    t0, t1, 2f
    sd      zero, 0(t0)
    addi    t0, t0, 8
    j       1b
2:  ld      a0, 0(sp)           /* argc */
    addi    a1, sp, 8           /* argv */
    slli    t0, a0, 3
    add     a2, a1, t0
    addi    a2, a2, 8           /* envp = &argv[argc+1] */
    andi    sp, sp, -16
    call    main
    call    exit                /* exit(main's return in a0) */
3:  j       3b
