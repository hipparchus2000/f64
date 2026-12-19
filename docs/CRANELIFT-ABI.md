# f64 Cranelift ABI — frozen for slice 1, slice 2 landed (19 Dec 2026)

Status: **slice-1 freeze plus slice-2 scalar FP + mem* state, flagged
for Jeff.** This document freezes the
calling convention the Cranelift backend (fork in
`~/workspace/f64-toolchain/`, outside this repo) will implement, so
backend work stops re-deciding it per session. Items marked
**UNFROZEN** are explicitly not decided; everything else is frozen
until Jeff changes it. Register assignments come from `F64-ISA.md` §3
and DECISIONS #1 (vector ABI provisional-kept, now confirmed for
backend purposes by this freeze, still Jeff's to reshuffle before
real code depends on it).

Target identity: proper triple **`f64-unknown-none`** (not a riscv64
masquerade — relocations and `cfg(target_arch)` would be poisoned).
Output: **flat binary + symbol table first, ELF later.** Non-PIC, no
GOT, no TLS, `panic=abort`, no unwind tables in slice 1.

## 1. Registers

Integer (ISA §3, unchanged):

| Reg | Name | Role | Saved by |
|---|---|---|---|
| r0 | `zero` | hardwired 0 | — |
| r1 | `ra` | return address | caller |
| r2 | `sp` | stack pointer, 16-byte aligned at call boundaries | callee |
| r3 | `gp` | global pointer (LenaOS static data) | never changed after boot |
| r4 | `tp` | thread/app context pointer | never changed by compiled code |
| r5–r7 | `t0`–`t2` | temporaries | caller |
| r8 | `fp`/`s0` | frame pointer | callee |
| r9 | `s1` | saved | callee |
| r10–r17 | `a0`–`a7` | arguments / returns (`a0`, `a1`) | caller |
| r18–r27 | `s2`–`s11` | saved | callee |
| r28–r31 | `t3`–`t6` | temporaries | caller |

Vector/FP (DECISIONS #1): `v0`–`v7` caller-saved temporaries,
`v8`–`v15` argument/return (scalar FP in low halves, f32 NaN-boxed),
`v16`–`v23` callee-saved, `v24`–`v31` caller-saved. Mask registers
`k0`–`k7` all caller-saved; `k0` is hardwired all-ones and is never
allocated. The backend must never allocate `r0`, `gp`, `tp`, or `k0`.
`sp` is adjusted only by prologue/epilogue and outgoing-arg setup.

## 2. Argument passing

- Integer/pointer args: `a0`–`a7` in order, then stack (see §4).
  Sub-64-bit integer args are sign- or zero-extended to 64 bits by
  the caller per signedness; callee may assume extension. **UNFROZEN:**
  whether the backend may rely on extension for `bool`/enum payloads
  beyond Rust's own guarantees — slice 1 extends, slice 3 confirms
  against `rustc_codegen_cranelift` expectations.
- Scalar FP args: `v8`–`v15` in order, independent counter from
  integer args. f32 NaN-boxed in the low 32 bits.
- 128-bit vector args: `v8`–`v15`, same counter as scalar FP.
  Decided in slice 2: scalar FP and vectors share one counter and
  one regalloc class (below), so mixed FP/vector args allocate
  `v8`, `v9`, … in argument order regardless of kind.
- Aggregates ≤ 16 bytes: passed in integer registers if all-integer
  (two regs max), else by reference to a caller-allocated copy.
  Aggregates > 16 bytes: by reference. **UNFROZEN:** exact aggregate
  classification mirroring Rust's `PassMode` — slice 3 decision,
  recorded here so slice 1 does not invent one.
- Returns: integer/pointer in `a0` (second word `a1`), scalar FP in
  `v8`, a second FP return in `v9`; a 128-bit vector return occupies
  the whole of `v8` (no pair splitting).
- **sret:** aggregates returned by memory take a hidden first integer
  argument in `a0` (pointer to caller-allocated result slot),
  shifting explicit integer args by one; the same pointer is returned
  in `a0`. This matches the RISC-V psABI shape the backend template
  already implements.

## 3. Variadics

Variadic callees receive named args per §2; variadic args continue in
the same register counters, then stack. FP variadic args pass in
`v8`–`v15` (not promoted to integer regs — no legacy C varargs
promotion, LenaOS has no such ABI debt). **UNFROZEN:** `va_list`
layout; no slice-1 code needs it. First user (printf-style logging)
freezes it.

## 4. Stack and frames

- Stack grows down. `sp` is 16-byte aligned at every call boundary
  (after the call instruction, in the callee prologue, `sp` is
  16-byte aligned; the return address is in `ra`, not pushed by
  hardware).
- Stack arguments: 8-byte slots at `0(sp)`, `8(sp)`, … in the
  caller's outgoing area at the call point; 128-bit vector stack
  args take a 16-byte-aligned 16-byte slot. Callee reads them at
  positive offsets from its incoming `sp`.
- Frame layout (callee): saved `ra`/`fp`/callee-saved regs at the
  top of the frame, locals below, outgoing args at the bottom.
  `fp` (`s0`), when established, points at the saved-`fp` slot,
  with saved `ra` at `fp+8` (Jeff, 19 Dec 2026: keep the code
  convention, amend this doc to match — frame chains walk via
  the saved-`fp` link at `0(fp)`). Leaf functions may omit `fp`
  and `ra` saves.
- Red zone: **none.** Interrupt/trap entry saves nothing to the
  interrupted stack (ISA §9.2, `sscratch` swap), but compiled code
  must not assume bytes below `sp` survive a call.
- Alignment is **strict**: natural alignment required for every
  load/store (ISA §6.3, DECISIONS #3 trap-and-emulate). The backend
  and the Rust target spec must declare strict alignment; unaligned
  accesses are lowered to byte sequences or library calls, never
  emitted as single misaligned instructions. Slice 2 mem* state:
  this Cranelift has no CLIF `memory_copy`/`memory_fill`/
  `memory_move` opcode — dynamic or large copies are frontend
  libcalls (`call_memcpy`/`call_memset`/`call_memmove`, lowered to
  direct calls with args in `a0`–`a2`, result in `a0`), small fixed
  copies are frontend load/store sequences, and `gen_memcpy`
  (StructArg stack copy; sarg params currently panic loud, as on
  riscv64/aarch64) inlines a byte copy up to 32 bytes and libcalls
  above that. The runtime/`compiler_builtins` must provide
  byte-safe `memcpy`/`memset`/`memmove`/`memcmp`: wide accesses in
  a libcall would trap on unaligned buffers in bare metal, where
  no trap-and-emulate firmware (DECISIONS #3) is running. Note the
  backend emits a single LD/SD for a load/store whose `aligned`
  flag is clear; architecturally that relies on trap-and-emulate
  for misaligned addresses, so bare-metal code must only form
  naturally-aligned accesses (frontend small-copy sequences with
  proven alignment < access width are the known sharp edge).

## 4a. Scalar FP (slice 2, landed 19 Dec 2026)

- One regalloc2 Float class covers all of `v0`–`v31` (scalar FP in
  the low halves, 128-bit vectors in the whole register; aarch64
  model). The Vector class is empty, so a scalar value and a vector
  value can never be allocated the same register independently.
  Canonical Float type is F64 with one 8-byte spill slot (FSD/FLD);
  the vector slice must flip canonical type to I8X16 and spill slots
  to 2 together.
- NaN-box invariant: every f32 value in a `v` register is NaN-boxed
  by hardware (all f32-producing instructions box, FLW boxes), so
  no backend fixup sequences exist. Moves preserve the box
  (FSGNJ.D). f16 is unsupported everywhere.
- Rounding: static RNE for arithmetic/conversions, RTZ for
  float→int. FMA uses dynamic rounding only, which assumes
  `fcsr.rm = RNE` — compiled code never writes `fcsr`, and the
  boot/runtime contract is that `rm` stays RNE (flag/rm state is
  caller-saved in effect: a callee may set exception flags).
- Semantic sequences where Cranelift and ISA differ: `fmin`/`fmax`
  are NaN-propagating (ordered check + fadd-NaN select; ISA
  FMIN/FMAX return the non-NaN operand); `fcvt_*_sat` maps NaN→0
  via an feq mask (ISA maps NaN→maximum; overflow saturates in
  hardware); trapping `fcvt` is bounds-checked in ISLE;
  ceil/floor/trunc/nearest go via an fcvt round-trip.
- Callee-saved `v16`–`v23` are saved/restored **low-64 only**
  (FSD/FLD), and FLD zeroes bits [127:64]. So a 128-bit vector in
  `v16`–`v23` does **not** survive a call to a scalar-FP callee
  that allocates that register. **OPEN, Jeff decision for the
  vector slice:** save the full 128 bits in every prologue that
  touches `v16`–`v23` (cost: wider saves for scalar code), or
  declare the upper halves caller-saved (cost: vector code spills
  around calls), or split the callee-saved set. Until decided,
  vector code must treat [127:64] of `v16`–`v23` as caller-saved.
- Gate 2 passed 19 Dec 2026: CLIF Leibniz pi (1000 terms, exact
  bits 0x40091fef0a9265eb), Mandelbrot escape count 16 with fcmp
  branch, f32 add + promote, fcvt, FMA helper with ten FP values
  live across a nested call (callee-saved v16 save exercised),
  twelve FP values live across the helper call in main, and
  memcpy/memset/memmove libcalls on unaligned/overlapping buffers,
  on the golden model with boot-stub `sstatus.FS=1`; UART
  "FP gate ok", ebreak, instret 10462. Harness:
  `f64-toolchain/gate/{gate2.clif,run_gate2.py}`, emitter
  `src/main.rs` gate2 mode.

## 5. Relocations (flat-binary emitter, slice 1)

The slice-1 emitter produces a flat binary plus a symbol table; the
relocation set is the minimum that needs patching at link/load time:

| Name | Meaning | Patch |
|---|---|---|
| `Abs64` | 64-bit absolute address of symbol + addend | 8-byte field in data |
| `AuipcPair` | `AUIPC rd, hi` + `ADDI/LD/JALR rd, lo(rd)` | delta = S + A − P; hi = (delta + 0x800) >> 12; lo = delta − (hi << 12) in −2048…2047 |
| `CallFar` | far call: `AUIPC t, hi` + `JALR ra, lo(t)` | same split as `AuipcPair`, P = AUIPC pc |
| `Branch` / `Jal` | PC-relative imm15<<2 / imm20<<2 | resolved at emit time, no relocation record unless cross-section |

The imm15 split is **not** RISC-V's imm12 split: lo is a signed
15-bit field (−16384…16383), but `AUIPC` still shifts hi by 12, so
the golden assembler's decomposition is the byte-exact contract:
`hi = (delta + 0x800) >> 12`, `lo = delta − (hi << 12)`, giving
lo in −2048…2047 (a subset of imm15) with hi range-checked to
signed imm20. Corrected 19 Dec 2026: an earlier draft's
`+0x4000` adjustment also reaches the right address but emits
different bytes, so it must not be used. This is the single
easiest place to silently emit wrong addresses; the slice-1 gate
(fib + UART hello byte-exact vs assembler) must include a far call
and a global access beyond imm15 range to prove it.

Slice 1b gate passed 19 Dec 2026: CLIF fib(20)=6765 + UART hello
on the golden model, far call to putc at 0x400000 (CallFar),
colocated msg at 0x401000 (AuipcPair), non-colocated counter
(Abs64); byte-exact per-instruction vs assembler in emit/encode
unit tests (whole-program byte-exact is not claimed: regalloc and
prologue differ). Backend fork local commits: wasmtime 2580137,
target-lexicon 4bd7365, gate harness in f64-toolchain/gate/.

No GOT, no PLT, no TLS relocations. **UNFROZEN:** ELF `e_machine`
value and `R_F64_*` numbering — needed only when ELF output lands;
flat binary carries the names above in its symbol/reloc table.

## 6. Boot contract

Compiled code may assume, on entry to the first compiled function:

- `sp` valid, 16-byte aligned, pointing at usable RAM stack.
- `gp` set to the LenaOS static-data base (or 0 in bare-metal hello;
  compiled code must not dereference `gp` unless the image declares
  a gp base — slice 1 emits no gp-relative accesses).
- `tp` set by runtime (app/context pointer) or 0 bare-metal.
- `sstatus.FS` and `sstatus.VS` nonzero (initialised, e.g. FS=VS=1)
  before any FP/vector instruction executes (ISA §7/§8: FS=VS=0 at
  reset traps illegal). Integer-only slice-1 code does not need
  this, but the boot stub sets it so slice 2 does not rediscover it.
- `stvec` installed by firmware/runtime before compiled code runs;
  compiled code never installs trap vectors.
- Interrupts may be on or off per runtime; compiled code must be
  interrupt-safe at instruction boundaries (precise traps, ISA §9).

## 7. Traps and panic

- Backend trap lowering (`ud2`-equivalent, unreachable, explicit
  trap): **`EBREAK`** (cause 3). With `stvec` installed and dispatch
  on, EBREAK vectors to S mode; in the golden model with dispatch
  off or `stvec = 0` it halts/raises — that is the hello-world exit
  signal, deliberately.
- `panic=abort`: panic lowers to a call to the runtime panic handler
  or EBREAK; no unwinding, no landing pads, no `.eh_frame` in
  slice 1. **UNFROZEN:** DWARF/unwind format for later debugging;
  frame-pointer chains (§4) are the interim backtrace mechanism.
- Division by zero and overflow follow ISA semantics (no trap,
  defined results, §6.1); the backend must not insert checks the
  ISA makes unnecessary, and must insert them where Rust semantics
  require (overflow checks in debug builds trap via EBREAK path).

## 8. Atomics — interim rule

LR/SC/AMO are specified (ISA §5, opcodes 0x48–0x4A) but **trap
illegal today**; they are not implemented in model or RTL. Rust
`core`/`alloc` need atomics. Interim slice-1/3 rule: atomic
operations lower to plain load/store plus `FENCE`, correct only
single-core with no preemption inside the sequence, and every such
lowering site is flagged in code comments as interim. **LR/SC/AMO
must be implemented in golden model + RTL before `alloc` is
claimed.** No LenaOS compile claim rests on the interim lowering.

## 9. Slice gates

- Slice 1 gate: hand-written CLIF (fib + UART hello, including a
  far call and a beyond-imm15 global access) compiles through the
  f64 backend to a flat binary that runs on the golden model and
  matches assembler output byte-for-byte where the same code is
  expressed in assembly.
- Slice 2: scalar FP + `mem*` — **done 19 Dec 2026** (gate 2
  above; FP/vector share one arg counter and regalloc class, §2/§4a).
- Slice 3: `rustc_codegen_cranelift` fork + custom target spec +
  `compiler_builtins`; gate is `no_std` Rust hello. LenaOS
  compiling is a separate programme beyond slice 3.

## 10. Decisions needing Jeff

1. Confirm vector ABI freeze (DECISIONS #1) or reshuffle now.
2. Proper `f64-unknown-none` triple vs riscv64 masquerade
   (recommendation: proper; this doc assumes it).
3. Flat-binary-first vs ELF-first (recommendation: flat first).
4. Atomics in model+RTL before `alloc` (recommendation: yes;
   interim lowering only for hello).
5. Fork pin/rebase appetite: Wasmtime release pin vs tracking main
   (slice 1 pins a release; rebase cadence is Jeff's call).
6. Vector upper-half callee-save (§4a): full 128-bit saves vs
   upper halves caller-saved vs split set — needed before the
   vector slice, not before slice 3.
