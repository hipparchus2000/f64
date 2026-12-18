; fib.s -- f64 Stage 1: compute fib(20) and print it in decimal.
; UART data 0x10000000 (TX write), status 0x10000008 (bit1 TX-ready).
; Expected output: "fib(20) = 6765\n", then EBREAK halts.

        li    sp, 0x10000
        li    s0, 0x10000000

        ; iterative Fibonacci: a0 = fib(n-2), a1 = fib(n-1), a2 = count
        li    a0, 0
        li    a1, 1
        li    a2, 20
loop:   beqz  a2, done
        add   a3, a0, a1
        mv    a0, a1
        mv    a1, a3
        addi  a2, a2, -1
        j     loop
done:   mv    s1, a0            ; result

        la    a0, prefix
        call  puts
        mv    a0, s1
        call  print_dec
        li    a0, '\n'
        call  putc
        ebreak

; print_dec: a0 = unsigned value.  Digits are built backwards in a
; stack buffer, then printed forwards.  Clobbers t0-t3, a0-a2.
print_dec:
        addi  sp, sp, -48
        sd    ra, 40(sp)
        addi  t2, sp, 32        ; buffer end (exclusive)
        mv    t3, t2            ; write cursor, moves down
        bnez  a0, digits
        li    a0, '0'
        call  putc
        j     pd_done
digits: beqz  a0, emit
        li    t0, 10
        remu  t1, a0, t0
        divu  a0, a0, t0
        addi  t1, t1, '0'
        addi  t3, t3, -1
        sb    t1, 0(t3)
        j     digits
emit:   beq   t3, t2, pd_done
        lbu   a0, 0(t3)
        addi  t3, t3, 1
        sd    t2, 8(sp)
        sd    t3, 0(sp)
        call  putc
        ld    t2, 8(sp)
        ld    t3, 0(sp)
        j     emit
pd_done:
        ld    ra, 40(sp)
        addi  sp, sp, 48
        ret

; puts: a0 = NUL-terminated string.  Clobbers t0, t1, a0.
puts:   lbu   t1, 0(a0)
        beqz  t1, puts_done
        addi  sp, sp, -16
        sd    ra, 0(sp)
        sd    a0, 8(sp)
        mv    a0, t1
        call  putc
        ld    a0, 8(sp)
        ld    ra, 0(sp)
        addi  sp, sp, 16
        addi  a0, a0, 1
        j     puts
puts_done:
        ret

; putc: a0 = byte.  Polls TX-ready.  Clobbers t0.
putc:   lbu   t0, 8(s0)
        andi  t0, t0, 2
        beqz  t0, putc
        sb    a0, 0(s0)
        ret

prefix: .asciz "fib(20) = "
        .align 4
