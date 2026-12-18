; hello.s -- f64 Stage 1: polled UART output.
; UART data 0x10000000 (TX write), status 0x10000008 (bit1 TX-ready).
; Expected output: "Hello from f64!\n", then EBREAK halts.

        li    sp, 0x10000
        li    s0, 0x10000000
        la    a0, msg
        call  puts
        ebreak

; puts: a0 = NUL-terminated string.  Clobbers t0, t1, a0.
puts:   lbu   t1, 0(a0)
        beqz  t1, done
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
done:   ret

; putc: a0 = byte.  Polls TX-ready.  Clobbers t0.
putc:   lbu   t0, 8(s0)
        andi  t0, t0, 2
        beqz  t0, putc
        sb    a0, 0(s0)
        ret

msg:    .asciz "Hello from f64!\n"
        .align 4
