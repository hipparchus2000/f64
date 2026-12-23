; f64 BSP boot / trap / CSR shim (19 Dec 2026).
;
; Why hand assembly: cg_clif inline asm!() emits text for an external
; (riscv-shaped) assembler, so it cannot produce f64 instructions yet
; (LenaOS-compiling prerequisite, toolchain README). This shim is
; assembled by golden/f64_asm.py and placed by the flat linker at
; SHIM_BASE (0x1000 in the gate harness); the linker substitutes the
; __PLACEHOLDER_HI/LO__ constants below after layout (fixed
; lui+addi pairs so shim symbol offsets never shift with layout). Everything else in
; the BSP is Rust.
;
; Boot contract (CRANELIFT-ABI.md section 6, DECISIONS #26):
; reset enters the boot ROM (S mode), which loads this image
; from SD and jumps here with a0=hartid, a1=boot-ROM base,
; a2=RAM size, a3=load address, sp=RAM top. _boot_entry sets
; sp/gp/tp, sstatus.FS/VS, stvec,
; sscratch (trap stack top), zeroes BSS, calls Rust _start, and
; returns to the harness stub, which executes ebreak. .data needs
; no relocation copy in simulation (load address == run address,
; RAM-resident image); a ROM/XIP board image will add that copy
; here, driven by linker symbols, before the BSS zero.
;
; SMP (docs/SMP-BSP.md): _boot_entry branches on the hartid CSR
; before touching stack/BSS. Hart 0 runs the legacy path above.
; A secondary hart (1..3; none wired yet) sets up its own
; tp/trap-stack/stack from the SMP arena and parks on its
; fixed-address release mailbox (0x360000 + 64*hartid, layout in
; smp::MailboxSlot), waking on msip, until hart 0 publishes
; magic+RELEASED+entry/arg/stack. It never zeroes BSS and never
; calls _start. Out-of-map hartids park in WFI forever.

_boot_entry:
    csrr  t0, hartid
    bnez  t0, _secondary_entry
    li    sp, 0x3f0000          ; stack top (memmap STACK_TOP)
    li    gp, 0x200000          ; heap/static base (memmap HEAP_BASE)
    li    tp, 0x3d0000          ; hart context page (memmap TP_BASE)
    li    t0, 0xa0              ; sstatus FS=1 (bit5) | VS=1 (bit7)
    csrw  sstatus, t0
    la    t0, _trap_entry
    csrw  stvec, t0
    li    t0, 0x3e0000          ; trap stack top (memmap TRAP_STACK_TOP)
    csrw  sscratch, t0
    lui   t0, __BSS_START_HI__
    addi  t0, t0, __BSS_START_LO__
    lui   t1, __BSS_END_HI__
    addi  t1, t1, __BSS_END_LO__
_bss_loop:
    bgeu  t0, t1, _bss_done
    sd    zero, 0(t0)
    addi  t0, t0, 8
    j     _bss_loop
_bss_done:
    addi  sp, sp, -16
    sd    ra, 0(sp)
    lui   t0, __START_HI__
    addi  t0, t0, __START_LO__
    jalr  ra, 0(t0)
    ld    ra, 0(sp)
    addi  sp, sp, 16
    csrw  stvec, zero           ; harness ebreak must halt, not vector
    ret

; Secondary-hart entry (hartid in s0). Layout mirrors
; smp::hart_layout: arena 0x300000 + (hartid-1)*0x20000,
; tp=base, trap stack top=base+0x10000, stack top=base+0x20000.
; Mailbox words: +0 state, +8 entry, +16 arg, +24 stack_top,
; +32 generation, +40 ack_generation, +48 magic, +56 reserved.
; States: 1 PARKED, 2 RELEASED, 3 RUNNING (smp::mailbox_state).
_secondary_entry:
    csrr  s0, hartid
    li    t0, 4
    bgeu  s0, t0, _secondary_park_forever
    addi  t0, s0, -1
    slli  t0, t0, 17            ; (hartid-1) * 0x20000
    li    t1, 0x300000
    add   s2, t1, t0            ; layout base
    mv    tp, s2
    li    t0, 0x20000
    add   sp, s2, t0
    li    gp, 0x200000
    li    t0, 0xa0              ; FS=1 | VS=1, SIE=0
    csrw  sstatus, t0
    la    t0, _trap_entry
    csrw  stvec, t0
    li    t0, 0x10000
    add   t0, s2, t0
    csrw  sscratch, t0          ; trap stack top
    li    t0, 2                 ; sie.SS: msip wakes WFI, SIE=0
    csrw  sie, t0               ; so no trap is taken in the park
    slli  t0, s0, 6             ; hartid * 64
    li    t1, 0x360000
    add   s1, t1, t0            ; mailbox slot
_secondary_poll:
    ; Cache flush/clean in this park loop are the pre-C2
    ; fallback (docs/SMP-BSP.md coherence contract): required
    ; until dirty lines are peer-visible, harmless
    ; over-maintenance under C2, kept so one shim serves both.
    cache flush, 0(s1)          ; pre-coherence: see RAM, not stale
    ld    t0, 48(s1)            ; magic
    li    t1, 0x0031504d53343646
    bne   t0, t1, _secondary_wait
    ld    t0, 0(s1)             ; state
    li    t1, 2                 ; RELEASED
    bne   t0, t1, _secondary_wait
    ld    t2, 8(s1)             ; entry
    beqz  t2, _secondary_wait
    ld    t0, 32(s1)            ; generation
    sd    t0, 40(s1)            ; ack_generation
    li    t0, 3                 ; RUNNING
    sd    t0, 0(s1)
    cache clean, 0(s1)
    fence
    li    t0, 0x10001010        ; msip[0] (TIMER_BASE+0x10)
    slli  t1, s0, 3
    add   t0, t0, t1
    sd    zero, 0(t0)           ; clear own msip
    ld    t0, 24(s1)            ; stack override (0 = default)
    beqz  t0, _secondary_go
    mv    sp, t0
_secondary_go:
    ld    a1, 16(s1)            ; arg
    mv    a0, s0                ; hartid
    jalr  ra, 0(t2)             ; entry(hartid, arg), must not return
_secondary_park_forever:
    csrw  sie, zero
_secondary_park_loop:
    wfi
    j     _secondary_park_loop
_secondary_wait:
    ; Clear msip, re-check the mailbox once, then WFI: a release
    ; racing the clear is seen by the re-check, and a release
    ; after it re-rings msip and wakes the WFI.
    li    t0, 0x10001010
    slli  t1, s0, 3
    add   t0, t0, t1
    sd    zero, 0(t0)
    cache flush, 0(s1)
    ld    t0, 48(s1)
    li    t1, 0x0031504d53343646
    bne   t0, t1, _secondary_wfi
    ld    t0, 0(s1)
    li    t1, 2
    beq   t0, t1, _secondary_poll
_secondary_wfi:
    wfi
    j     _secondary_poll

; Trap entry: swap to the trap stack via sscratch, save every
; general register the Rust dispatcher or its callees may clobber
; (ra, t0-t6, a0-a7, s0-s11; gp/tp are never written by compiled
; code, sp is saved from sscratch), call f64_trap_dispatch which
; returns the resume PC in a0, write sepc, restore, eret.
; No FP/vector state is saved: the dispatcher and drivers are
; integer-only by policy (no alloc, no FP in interrupt handlers);
; if that policy changes, save v0-v31 here first.
; Nested traps are not supported: SIE is cleared on entry, and an
; exception inside the handler would clobber sscratch. The Rust
; dispatcher therefore never faults by construction (fixed rings,
; no alloc, bounded MMIO).
_trap_entry:
    csrrw sp, sscratch, sp
    addi  sp, sp, -256
    sd    ra, 0(sp)
    sd    t0, 8(sp)
    sd    t1, 16(sp)
    sd    t2, 24(sp)
    sd    s0, 32(sp)
    sd    s1, 40(sp)
    sd    a0, 48(sp)
    sd    a1, 56(sp)
    sd    a2, 64(sp)
    sd    a3, 72(sp)
    sd    a4, 80(sp)
    sd    a5, 88(sp)
    sd    a6, 96(sp)
    sd    a7, 104(sp)
    sd    s2, 112(sp)
    sd    s3, 120(sp)
    sd    s4, 128(sp)
    sd    s5, 136(sp)
    sd    s6, 144(sp)
    sd    s7, 152(sp)
    sd    s8, 160(sp)
    sd    s9, 168(sp)
    sd    s10, 176(sp)
    sd    s11, 184(sp)
    sd    t3, 192(sp)
    sd    t4, 200(sp)
    sd    t5, 208(sp)
    sd    t6, 216(sp)
    csrr  t0, sscratch          ; interrupted sp
    sd    t0, 224(sp)
    lui   t0, __TRAP_DISPATCH_HI__
    addi  t0, t0, __TRAP_DISPATCH_LO__
    jalr  ra, 0(t0)
    csrw  sepc, a0              ; resume PC from dispatcher
    ld    t0, 224(sp)
    csrw  sscratch, t0
    ld    ra, 0(sp)
    ld    t0, 8(sp)
    ld    t1, 16(sp)
    ld    t2, 24(sp)
    ld    s0, 32(sp)
    ld    s1, 40(sp)
    ld    a0, 48(sp)
    ld    a1, 56(sp)
    ld    a2, 64(sp)
    ld    a3, 72(sp)
    ld    a4, 80(sp)
    ld    a5, 88(sp)
    ld    a6, 96(sp)
    ld    a7, 104(sp)
    ld    s2, 112(sp)
    ld    s3, 120(sp)
    ld    s4, 128(sp)
    ld    s5, 136(sp)
    ld    s6, 144(sp)
    ld    s7, 152(sp)
    ld    s8, 160(sp)
    ld    s9, 168(sp)
    ld    s10, 176(sp)
    ld    s11, 184(sp)
    ld    t3, 192(sp)
    ld    t4, 200(sp)
    ld    t5, 208(sp)
    ld    t6, 216(sp)
    addi  sp, sp, 256
    csrrw sp, sscratch, sp
    eret

; CSR accessors: CSR numbers are instruction immediates, so there
; is no generic read-by-id; one tiny function per CSR the BSP uses.
f64_csr_read_sstatus:
    csrr  a0, sstatus
    ret
f64_csr_write_sstatus:
    csrw  sstatus, a0
    ret
f64_csr_read_sie:
    csrr  a0, sie
    ret
f64_csr_write_sie:
    csrw  sie, a0
    ret
f64_csr_read_sip:
    csrr  a0, sip
    ret
f64_csr_write_sip:
    csrw  sip, a0
    ret
f64_csr_read_stvec:
    csrr  a0, stvec
    ret
f64_csr_read_sscratch:
    csrr  a0, sscratch
    ret
f64_csr_read_sepc:
    csrr  a0, sepc
    ret
f64_csr_read_scause:
    csrr  a0, scause
    ret
f64_csr_read_stval:
    csrr  a0, stval
    ret
f64_csr_read_stimecmp:
    csrr  a0, stimecmp
    ret
f64_csr_write_stimecmp:
    csrw  stimecmp, a0
    ret
f64_csr_read_hartid:
    csrr  a0, hartid
    ret
f64_csr_read_sarch:
    csrr  a0, sarch
    ret
f64_csr_read_cycle:
    csrr  a0, cycle
    ret
f64_csr_read_time:
    csrr  a0, time
    ret
f64_csr_read_instret:
    csrr  a0, instret
    ret

f64_wfi:
    wfi
    ret
f64_fence:
    fence
    ret
f64_fence_i:
    fence.i
    ret
f64_sfence_vma:
    sfence.vma
    ret
f64_cache_clean:
    cache clean, 0(a0)
    ret
f64_cache_invalidate:
    cache invalidate, 0(a0)
    ret
f64_cache_flush:
    cache flush, 0(a0)
    ret
f64_ecall:
    ecall
    ret
f64_read_gp:
    mv    a0, gp
    ret
f64_read_tp:
    mv    a0, tp
    ret
f64_read_sp:
    mv    a0, sp
    ret
