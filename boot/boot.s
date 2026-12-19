; f64 boot ROM (Stage 6f, DECISIONS #26, flagged for Jeff).
;
; Assembled by golden/f64_asm.py at origin BOOTROM_BASE+0x80 by
; tools/make_bootrom.py, which prepends the 0x80-byte header whose
; first word is the reset vector (jal to _boot_start here) and
; emits golden/bootrom_image.py + rtl/f64_bootrom_pkg.vhd from the
; same bytes.  Reset enters S mode at BOOTROM_BASE, interrupts
; masked, paging/PMP off.
;
; Contract: discover RAM size from the DDR stub (0x10007008), set
; sp to the top of RAM, banner on UART, SD INIT, read the image
; header sector at fixed LBA 64, validate it (magic "F64IMG1",
; version 1, 8-aligned load >= 0x1000, 4-aligned entry inside the
; image, image ends at least 64 KiB below RAM top -- that reserve
; is the boot/kernel stack), load the payload sectors from LBA 65
; into RAM, verify FNV-1a/32 over the payload, cache-clean the
; loaded lines, fence.i, and jump to entry with a0=hartid (0),
; a1=boot-ROM base (header), a2=RAM size, a3=load address.
; SD completion is awaited by WFI on the PLIC source-3 level
; (sie=SE, sstatus.SIE=0: wake without taking the interrupt), so
; BUSY duration is never observed and model/RTL commit traces
; agree exactly.  Any failure prints "no valid image (n)" with
; n = 1 SD error, 2 bad magic, 3 bad header, 4 bad checksum,
; leaves n in a0 and parks in WFI (sie=ST, mtimecmp=~0).
;
; s0=UART base, s1=SD base, s2=RAM size, s3=load, s4=entry,
; s5=length, s6=expected checksum; subroutines clobber t*/a* only.

_boot_start:
    li    s0, uart_data
    li    s1, sd_base
    li    t0, 0x10007000        ; DDR stub (#24)
    ld    s2, 8(t0)             ; SIZE = configured RAM bytes
    mv    sp, s2
    andi  sp, sp, -16
    la    a0, msg_banner
    call  puts
    ; PLIC source 3 (SD DONE) as the WFI wake level.
    li    t0, plic_base
    li    t1, 1
    sd    t1, 24(t0)            ; priority[3] = 1
    li    t1, 8
    sd    t1, 0x1000(t0)        ; enable ctx0 bit3
    li    t1, 1
    sd    t1, 0x18(s1)          ; SD irq_enable
    li    t1, 512               ; sie = SE
    csrw  sie, t1
    li    a0, 1                 ; INIT
    call  sd_cmd_wait
    bnez  a0, fail_sd
    li    a0, 64                ; image header LBA
    call  sd_read
    bnez  a0, fail_sd
    addi  t0, s1, 0x200         ; sector buffer
    ld    t1, 0(t0)
    li    t2, 0x31474d49343646  ; "F64IMG1\0" little-endian
    bne   t1, t2, fail_magic
    ld    t1, 8(t0)             ; version
    li    t2, 1
    bne   t1, t2, fail_hdr
    ld    s3, 16(t0)            ; load address
    ld    s4, 24(t0)            ; entry
    ld    s5, 32(t0)            ; payload length
    ld    s6, 40(t0)            ; FNV-1a/32 checksum
    beqz  s5, fail_hdr
    andi  t1, s3, 7
    bnez  t1, fail_hdr
    andi  t1, s4, 3
    bnez  t1, fail_hdr
    li    t1, 0x1000
    bltu  s3, t1, fail_hdr      ; keep low 4 KiB clear
    add   t1, s3, s5            ; image end
    bltu  t1, s3, fail_hdr      ; wrapped
    li    t2, 0x10000
    sub   t2, s2, t2            ; RAM top - 64 KiB stack reserve
    bltu  t2, t1, fail_hdr
    bltu  s4, s3, fail_hdr      ; entry below image
    bgeu  s4, t1, fail_hdr      ; entry at/past image end
    ; Load payload: s7=dest, s8=remaining, s9=LBA (65 onwards).
    mv    s7, s3
    mv    s8, s5
    li    s9, 65
load_loop:
    beqz  s8, load_done
    mv    a0, s9
    call  sd_read
    bnez  a0, fail_sd
    addi  t0, s1, 0x200
    mv    t1, s7
    li    t2, 512
    bgeu  s8, t2, copy_loop
    mv    t2, s8                ; final partial sector
copy_loop:
    li    t3, 8
    bltu  t2, t3, copy_bytes
    ld    t4, 0(t0)
    sd    t4, 0(t1)
    addi  t0, t0, 8
    addi  t1, t1, 8
    addi  t2, t2, -8
    j     copy_loop
copy_bytes:
    beqz  t2, copy_done
    lbu   t4, 0(t0)
    sb    t4, 0(t1)
    addi  t0, t0, 1
    addi  t1, t1, 1
    addi  t2, t2, -1
    j     copy_bytes
copy_done:
    li    t2, 512
    bgeu  s8, t2, advance
    mv    t2, s8
advance:
    add   s7, s7, t2
    sub   s8, s8, t2
    addi  s9, s9, 1
    j     load_loop
load_done:
    ; FNV-1a/32 over the loaded payload.
    mv    t0, s3
    add   t1, s3, s5
    li    t2, 2166136261
    li    t3, 16777619
ck_loop:
    bgeu  t0, t1, ck_done
    lbu   t4, 0(t0)
    xor   t2, t2, t4
    mul   t2, t2, t3
    li    t4, 0xffffffff
    and   t2, t2, t4
    addi  t0, t0, 1
    j     ck_loop
ck_done:
    bne   t2, s6, fail_ck
    ; Write back the loaded lines, drop stale I-cache lines.
    mv    t0, s3
    andi  t0, t0, -32
    add   t1, s3, s5
clean_loop:
    bgeu  t0, t1, clean_done
    cache clean, 0(t0)
    addi  t0, t0, 32
    j     clean_loop
clean_done:
    fence.i
    csrw  sie, zero
    li    a0, 0                 ; hartid
    li    a1, bootrom_base      ; header pointer
    mv    a2, s2                ; RAM size
    mv    a3, s3                ; load address
    jalr  zero, 0(s4)

fail_sd:
    li    a0, 1
    j     fail
fail_magic:
    li    a0, 2
    j     fail
fail_hdr:
    li    a0, 3
    j     fail
fail_ck:
    li    a0, 4
fail:
    mv    s10, a0
    la    a0, msg_fail
    call  puts
    addi  a0, s10, 48           ; '0' + code
    call  putc
    li    a0, 41                ; ')'
    call  putc
    li    a0, 10
    call  putc
    mv    a0, s10
    li    t0, timer_base
    li    t1, -1
    sd    t1, 0x40(t0)          ; mtimecmp[0] = never
    li    t1, 32                ; sie = ST
    csrw  sie, t1
park:
    wfi
    j     park

; sd_read: a0 = LBA -> a0 = 0 ok / 1 error.  Tail-calls sd_cmd_wait.
sd_read:
    sd    a0, 0x10(s1)          ; LBA register
    li    a0, 2                 ; READ (CMD17)
    j     sd_cmd_wait

; sd_cmd_wait: a0 = command -> a0 = 0 ok / 1 error.  WFI until the
; SD DONE level wakes us; BUSY is never polled (see header).
sd_cmd_wait:
    sd    a0, 0(s1)             ; CONTROL
sd_wait:
    wfi
    ld    t0, 8(s1)             ; STATUS
    andi  t1, t0, 1             ; BUSY: spurious wake, wait again
    bnez  t1, sd_wait
    andi  t1, t0, 4             ; ERROR
    bnez  t1, sd_err
    li    a0, 0
    ret
sd_err:
    li    a0, 1
    ret

; puts: a0 = NUL-terminated string in ROM.  Clobbers t0/t1/a0.
puts:
    addi  sp, sp, -16
    sd    ra, 0(sp)
    sd    a0, 8(sp)
puts_loop:
    ld    a0, 8(sp)
    lbu   t1, 0(a0)
    beqz  t1, puts_done
    mv    a0, t1
    call  putc
    ld    a0, 8(sp)
    addi  a0, a0, 1
    sd    a0, 8(sp)
    j     puts_loop
puts_done:
    ld    ra, 0(sp)
    addi  sp, sp, 16
    ret

; putc: a0 = byte.  Polls TX-ready (always ready in simulation).
putc:
    lbu   t0, 8(s0)
    andi  t0, t0, 2
    beqz  t0, putc
    sb    a0, 0(s0)
    ret

msg_banner:
    .asciz "f64 boot\n"
msg_fail:
    .asciz "no valid image ("
    .align 4
