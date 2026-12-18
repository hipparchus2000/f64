; hangman.s -- f64 Stage 1: hangman over polled UART I/O.
; UART data 0x10000000 (TX write / RX read), status 0x10000008
; (bit0 RX-ready, bit1 TX-ready).  The word is deterministic: APPLE.
; 6 lives.  Guesses are single letters (lowercase is folded to upper;
; whitespace in the input is skipped; a repeated wrong guess costs
; another life, a repeated right guess is just another hit).
; Scripted input "XAPLE" wins with 5 lives left; "BCDFGH" loses.

        li    sp, 0x10000
        li    s0, 0x10000000
        li    s1, 6             ; lives

        la    a0, title
        call  puts

round:  ; print "<pattern> lives=<n>\n"
        la    a0, pattern
        call  puts
        la    a0, lives_str
        call  puts
        addi  a0, s1, '0'
        call  putc
        li    a0, '\n'
        call  putc

        ; win?  no '_' left in pattern
        la    t0, pattern
win_scan:
        lbu   t1, 0(t0)
        beqz  t1, win
        li    t2, '_'
        beq   t1, t2, not_win
        addi  t0, t0, 1
        j     win_scan
win:    la    a0, win_str
        call  puts
        ebreak
not_win:
        beqz  s1, lose

        la    a0, prompt
        call  puts
guess:  call  getc              ; a0 = byte
        li    t0, '\n'
        beq   a0, t0, guess
        li    t0, '\r'
        beq   a0, t0, guess
        li    t0, ' '
        beq   a0, t0, guess
        li    t0, 'a'           ; fold lowercase to uppercase
        blt   a0, t0, have_guess
        li    t0, 'z'
        bgt   a0, t0, have_guess
        addi  a0, a0, -32
have_guess:
        mv    s3, a0            ; s3 = guess
        call  putc              ; echo
        li    a0, '\n'
        call  putc

        ; reveal every occurrence in the word
        li    s4, 0             ; hits
        la    t0, word
        la    t1, pattern
scan:   lbu   t2, 0(t0)
        beqz  t2, scanned
        bne   t2, s3, next
        sb    s3, 0(t1)
        addi  s4, s4, 1
next:   addi  t0, t0, 1
        addi  t1, t1, 1
        j     scan
scanned:
        bnez  s4, hit
        addi  s1, s1, -1
        la    a0, miss_str
        call  puts
        j     round
hit:    la    a0, hit_str
        call  puts
        j     round

lose:   la    a0, lose_str
        call  puts
        ebreak

; getc: returns a0 = received byte.  Polls RX-ready.  Clobbers t0.
getc:   lbu   t0, 8(s0)
        andi  t0, t0, 1
        beqz  t0, getc
        lbu   a0, 0(s0)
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

title:     .asciz "HANGMAN\n"
lives_str: .asciz " lives="
prompt:    .asciz "Guess: "
hit_str:   .asciz "Hit!\n"
miss_str:  .asciz "Miss!\n"
win_str:   .asciz "You win!\n"
lose_str:  .asciz "You lose! Word was APPLE\n"
word:      .asciz "APPLE"
pattern:   .ascii "_____"
           .byte 0
           .align 4
