# f00/64 — ISA decisions (Stage 1, + Stage 1.5 caches)

*18 December 2026. This resolves or explicitly defers the 11 open
questions that were in `F64-ISA.md` §15. Each entry takes the smallest
sensible reversible option and is **flagged for Jeff** — none of these
is presented as Jeff's own call until he confirms it. Where a decision
is implemented in Stage 1, that is stated; where it is only a
direction for a later stage, that is stated too.*

## 1. Vector ABI — provisional, kept

**Decision:** keep the provisional split (`v0`–`v7` caller-saved
temporaries, `v8`–`v15` argument/return, `v16`–`v23` callee-saved,
`v24`–`v31` caller-saved; scalar FP args in `v8`–`v15` low halves;
masks caller-saved). Confirm at Cranelift backend time, when it stops
being free to change. Nothing in Stage 1 depends on it.
*Flagged for Jeff: confirm or reshuffle before the backend freezes it.*

## 2. Compressed instructions — reserve the escape, build none

**Decision:** fixed 32-bit instructions only. The reserved major-opcode
space stays reserved so a future 16-bit parcel escape remains possible
without breaking existing encodings, but no compressed subset is
designed or built. Code size is not the constraint on the target
boards; decode simplicity is worth more.
*Flagged for Jeff: reversible until/unless a small-SRAM target appears.*

## 3. Misaligned accesses — trap and emulate

**Decision:** natural alignment required; misaligned load/store/fetch
traps precisely (causes 4/6/0, `stval` = faulting address) and the
S-mode handler emulates or kills the app. No unaligned handling in the
LSQ. Revisit only if profiling LenaOS on the model shows emulation
hot spots. **Implemented in the Stage 1 golden model.**
*Flagged for Jeff.*

## 4. FP semantics — IEEE, trap-and-emulate allowed, FTZ opt-in

**Decision:** full IEEE 754 binary32/binary64 semantics including
subnormals are the architectural requirement. An implementation that
finds subnormal (or any FP) hardware too expensive may trap-and-emulate
in S mode provided the architectural result is identical —
determinism is the requirement, not the mechanism. Flush-to-zero is
available only as the explicit `fcsr.FTZ` opt-in, default off.
FP itself is Stage 4+; in Stage 1 FP instructions trap illegal and
`sarch` reports no FP.
*Flagged for Jeff.*

## 5. Vector width — 128-bit committed, 256-bit is a new revision

**Decision:** 128-bit vectors (32 × 128-bit registers, 8 × 16-bit
masks) are the commitment. Widening to 256-bit is **not** designed in
via register pairs; if it is ever wanted it is a new ISA revision,
with the rename-file / load-store-width / mask-width consequences
faced then. SIMD is Stage 4+; Stage 1 traps it illegal, `sarch`
VLEN field = 0.
*Flagged for Jeff.*

## 6. Vector gather/strided — none

**Decision:** no gather and no strided vector loads/stores. They are
LSQ-expensive and LenaOS's inference/media kernels are dense.
Revisit only if a LenaOS kernel proves it needs them.
*Flagged for Jeff.*

## 7. A/D bits — fault to OS (doc flipped)

**Decision:** page-table accessed/dirty bits are **not** hardware
updated. A load/store through a PTE with A (or D, for a store) clear
faults to the OS, which sets the bit and retries. Simpler FPGA logic;
LenaOS barely uses A/D. `F64-ISA.md` §10 has been flipped from
"hardware-updated" to this. Paging itself is a later stage; Stage 1
has PMP only.
*Flagged for Jeff.*

## 8. Crypto extension — CRC32C + CLMUL first, none in Stage 1

**Decision:** the optional XCRYPTO group stays optional and
`sarch`-advertised. When LUTs allow, implement **CRC32C and
CLMUL/CLMULH first** (checksums + GHASH), AES/SHA helpers only if the
budget still allows. Constant-time behaviour remains an architectural
requirement for anything implemented. **None of it is in Stage 1**:
crypto instructions trap illegal, the assembler rejects the mnemonics,
`sarch` reports absent.
*Flagged for Jeff: order is a LUT-budget call at FPGA build time.*

## 9. Deterministic counter freeze — `sstatus.CFREEZE`

**Decision:** yes. `sstatus` bit 9, `CFREEZE`, freezes the `cycle`
and `time` counters (sampled at commit in the model) for reproducible
runs; `instret` still counts retired instructions, since that is
architectural progress rather than wall time. **Implemented in the
Stage 1 golden model** and in the shared model/RTL contract for the
RTL worker; verified here in the model only.
*Flagged for Jeff.*

## 10. Boot map, Stage 1 — reset PC 0, RAM at 0, UART at 0x10000000

**Decision (Stage 1 only):**

| Address | Meaning |
|---|---|
| `0x00000000` | reset PC; RAM base (code and data) |
| `0x10000000` | UART data: store = TX byte (low byte), load = RX byte (consumed; 0 if none) |
| `0x10000008` | UART status (read-only): bit0 RX-ready, bit1 TX-ready (= 1) |

Aligned accesses only; every other MMIO address access-faults. The
real board/DDR/interrupt-controller map is **deferred** to the SoC
document once the board decision (ULX3S vs Arty class) firms up.
**Implemented in the Stage 1 golden model** (captured `uart_out`,
queued `uart_in`).
*Flagged for Jeff: this is a bring-up map, not the SoC map.*

## 11. Name — repo `f64`, prose f00/64, keep

**Decision:** keep both. The repository and filenames say `f64`; prose
says f00/64. The collision with Rust's `f64` type is accepted and
managed by context rather than by renaming the project.
*Flagged for Jeff: entirely his call if it starts to grate.*

---

## Stage 1 contract notes (model/RTL shared, for the record)

These were fixed as the shared Stage 1 contract so the golden model
and the RTL agree; they are recorded here because two of them are
easy to get wrong by RISC-V habit:

- **SPP polarity:** `sstatus.SPP` = 1 means the previous mode was
  **U**, 0 means S — the opposite polarity to RISC-V. Trap/interrupt
  dispatch sets it that way; `ERET` returns to U iff SPP = 1, sets
  `SIE ← SPIE`, `SPIE ← 1`. `ERET` in U traps illegal.
- **Trap dispatch is opt-in in the model** (`F64(dispatch_traps=True)`)
  so the original self-tests keep their raise-to-caller behaviour.
  Dispatch sets `sepc`/`scause`/`stval`/`SPP`/`SPIE`, clears `SIE`,
  enters S, and vectors to `stvec` (direct, or base + 4×cause when
  `stvec[1:0] = 1`; interrupt vector index is the interrupt number).
  With `stvec = 0`, EBREAK still halts/raises.
- **PMP:** 8 regions, `pmpcfg0` (0x3A0) byte per region
  (R/W/X, mode[4:3]: 0 OFF, 1 TOR, 3 NAPOT, lock bit 7),
  `pmpaddr0–7` (0x3B0–0x3B7) hold `addr >> 2`. First matching region
  decides; U mode is always checked, in S mode only a locked region
  can deny; no match faults in U and is allowed in S. Fault causes:
  fetch 1, load 5, store 7. Applies to RAM and MMIO. Locked cfg/addr
  writes are ignored.
- **Interrupts:** `sie`/`sip` bits SS=1, ST=5, SE=9; taken at an
  instruction boundary when `sstatus.SIE` and `sie & sip`, priority
  SE > ST > SS, `scause = (1<<63) | n`, `sepc` = next PC. Timer pends
  when `time >= stimecmp` (CSR 0x14D, resets to 2⁶⁴−1 so it cannot
  fire spuriously). In `sip` only SS is software-writable; hardware
  pending is ORed in on read.
- **CSRs added:** `stimecmp` 0x14D, `pmpcfg0`, `pmpaddr0–7`, and
  read-only `sarch` 0xF15 = 0 (no FP/SIMD/atomics/crypto in Stage 1,
  VLEN 0). U mode: `s*`/privileged CSRs trap illegal;
  `fcsr`/`cycle`/`time`/`instret`/`hartid`/`sarch` are U-readable.
- **Three-source ALU:** opcode 0x11, funct[4:0]: `ADDC` (0)
  `rd = rs1 + rs2 + rs3[0]`, `SUBB` (1) `rd = rs1 − rs2 − rs3[0]`,
  `MADD` (2) `rd = rs1×rs2 + rs3` (low 64).
- **Still illegal in Stage 1:** FP, SIMD, atomics and crypto trap
  illegal in the model and are rejected by the assembler (Stage 4+).


---

## 12. Caches (Stage 1.5, 18 Dec 2026) — geometry and maintenance semantics

Implemented in the RTL (see `rtl/README.md` for the full description);
the ISA already defined `CACHE clean/invalidate/flush` by address,
`FENCE.I`, non-automatic I/D coherence and uncached MMIO, so this
records the microarchitectural choices and the few semantic corners
the ISA left open. **Flagged for Jeff.**

- **Geometry/policy:** split I/D, 8 KiB each, 128 sets × 2 ways ×
  32-byte lines, LRU. D-cache write-back + write-allocate with dirty
  eviction writeback (write-through would waste the DDR bandwidth the
  cache exists to save; the stale-RAM consequence is the documented
  software-managed coherence). I-cache read-only. Physically
  indexed/tagged — there is no translation yet; revisit VIPT/PIPT
  when paging lands. Sizes are not architectural and `sarch` does not
  advertise them; if LenaOS ever needs cache geometry discovery, that
  is a new CSR/`sarch` decision, not assumed here.
- **`CACHE` semantics:** executes in MEM in program order; clean =
  write back if dirty, keep line; invalidate = drop line, **dirty
  data discarded** (DMA semantics); flush = clean then invalidate.
  Non-RAM addresses and selectors other than 0/1/2 are NOPs (the
  golden model has no cache state, so it cannot predict
  invalidate-of-dirty, which is directed-tested in RTL only).
  **`CACHE` is PMP-checked like a store** — Jeff's decision
  18 Dec 2026 ("fix it now rather than later"): the address must
  have write permission under PMP, so U mode may only maintain
  lines inside its own regions; violation traps precisely with
  cause 7 (store access fault), `stval` = address. This closes
  the hole where a U-mode app could invalidate another context's
  dirty lines or flush lines for cache-timing side channels.
  Implemented in golden model and RTL; U-mode allowed/denied
  directed tests in `tests/instruction_suite.py` and the GHDL
  harness (`cache_pmp_user`).
- **`FENCE.I`** invalidates the whole I-cache (no by-address form in
  the ISA) and serialises. **`FENCE`** remains a NOP (single core,
  in-order, TSO: nothing to order against yet; it does not clean the
  D-cache — `CACHE clean` is the mechanism). **`PREFETCH`** remains a
  NOP hint; a real prefetch into D-cache is possible later.
- **Miss handling** blocks the whole pipeline (no miss-under-miss,
  no store buffer). Correct and simple for the in-order core; the
  superscalar/OOO stages will need to revisit it, as they will the
  combinational-read cache arrays (synchronous BRAM read changes hit
  latency).


---

## 13. Stage 3 out-of-order core (18 Dec 2026) — rename scheme and serialisation

Implemented in the RTL (see `rtl/README.md` for the full
description); these are microarchitectural choices, not ISA changes,
recorded because two of them are easy to second-guess later.
**Flagged for Jeff.**

- **Rename is ROB-as-rename, not a physical register file.** The RAT
  maps each architectural register to the ROB tag of its youngest
  uncommitted writer; values live in ROB entries and the
  architectural file is written only at commit. A PRF with free list
  and retirement-RAT/checkpoint recovery would give the same
  WAW/WAR elimination, but ROB-as-rename needs no free-list
  accounting and recovery is simply "rebuild the RAT from the
  surviving ROB", which is much less state to keep consistent in a
  simulation-grade core. The cost is a wider ROB entry and operand
  capture at dispatch. Sizes: ROB 96, unified issue queue 32, LSQ
  32, fetch queue 8, BTB 64, gshare PHT 512 with 9-bit history —
  masterplan P1 scale, parameterisable later.
- **Serialisation is conservative.** CACHE/FENCE.I/CSR/SYSTEM stop
  fetch and dispatch behind them and execute at the commit head;
  MMIO loads/stores act only at commit. This makes precise traps,
  interrupts and UART side effects straightforwardly correct at
  the cost of draining the machine on handler-heavy code. Relaxing
  CSR reads first is the obvious later optimisation if profiling
  ever shows it matters.
- **Cache-miss handling stays blocking for the memory port** (one
  fill/writeback FSM, no miss-under-miss), but ALU/branch issue,
  dispatch, fetch hits and non-memory commit continue during a
  fill. A non-blocking cache/MSHR redesign is deferred until real
  DDR latency exists to measure against (SoC stage); against the
  zero-latency testbench RAM it would be unmeasurable complexity.
- **SPP polarity fixed to the ISA.** Stage 2 RTL stored `SPP`
  inverted relative to §10 of the ISA and the golden model
  (internally consistent, so ERET worked, but the bit software read
  was backwards) and two directed PMP tests were written to match
  the RTL. Stage 3 implements `SPP = 1` iff previous mode was U and
  updates those tests. No ISA change; the RTL now matches the spec
  that was already written.

---

## 14. Stage 4a scalar FP (18 Dec 2026) — encodings and semantics corners

Implemented in golden model, assembler and RTL (see `rtl/README.md`):
IEEE 754 binary32 + binary64 scalar FP in the low half of the
128-bit `v` registers — FLW/FLD/FSW/FSD, FADD/FSUB/FMUL/FDIV/FSQRT/
FMIN/FMAX/FEQ/FLT/FLE/FSGNJ/FSGNJN/FSGNJX, the FMADD family, FCVT
(fp↔fp, fp↔i32/u32/i64/u64), FMV bit moves, FCLASS. SIMD/VDOT is
Stage 4b and still traps illegal. The ISA (§7) specified the
instruction list and the headline semantics; the corners below were
open and are decided here, smallest sensible reversible options,
**flagged for Jeff** — each is a one-line change in model+RTL if he
wants it the other way, until a compiler backend freezes them.

- **Encodings.** FP_R funct[3:0] operation order as listed in §7
  (FADD=0 … FSGNJX=12; 13–15 illegal), format funct[9:7]
  (0=f32, 1=f64, else illegal), rounding funct[6:4]. FP_R3:
  funct[4]=format, funct[3:2]=variant (FMADD/FMSUB/FNMADD/FNMSUB),
  funct[1:0] must be 0, always dynamic rounding. FP_MV (the ISA
  left this entirely open): funct[9:7]=rounding mode, funct[6:0]=
  operation (0 FCVT.S.D, 1 FCVT.D.S, 2–5 FCVT.{W,WU,L,LU}.S,
  6–9 FCVT.{W,WU,L,LU}.D, 10–13 FCVT.S.{W,WU,L,LU},
  14–17 FCVT.D.{W,WU,L,LU}, 18 FMV.X.W, 19 FMV.W.X, 20 FMV.X.D,
  21 FMV.D.X, 22 FCLASS.S, 23 FCLASS.D), rs2 field must be 0.
  FSQRT's rs2 field must be 0. Rounding modes 0 RNE, 1 RTZ, 2 RDN,
  3 RUP, 4 RMM, 7 dynamic; 5/6 illegal, and a dynamic mode naming
  5/6/7 in fcsr traps illegal at the FP instruction.
- **fcsr flags** [4:0] = NV DZ OF UF NX in that bit order
  (NV=bit4 … NX=bit0, RISC-V order); rounding [7:5], FTZ [8] as §7.
- **NaN results are the canonical positive quiet NaN**
  (0x7FF8000000000000 / 0x7FC00000) for every arithmetic operation
  and conversion; payloads are not propagated. FSGNJ/FMV/FLW/FLD/
  FSW/FSD preserve bits; FMIN/FMAX return the non-NaN operand
  (both NaN → canonical). sNaN input sets NV everywhere;
  FEQ is quiet (NV only for sNaN), FLT/FLE signal on any NaN.
- **NaN-boxing:** an f32 operand whose upper 32 bits are not all
  ones reads as the canonical qNaN (arithmetic, compare, min/max,
  class, conversions). Bit moves and FSW use the raw low 32 bits.
  Scalar FP writes zero bits [127:64] of the v register.
- **Underflow** is tininess-after-rounding (RISC-V choice): UF+NX
  when the rounded result is subnormal or zero and inexact; an
  exact subnormal sets no flags. Overflow sets OF+NX and delivers
  infinity or the largest finite per rounding mode, IEEE-style.
- **FTZ** (fcsr[8], default off) flushes subnormal *inputs* to
  signed zero for arithmetic and conversions (not compare/min/max/
  sign/class/moves/loads/stores) and subnormal *outputs* to signed
  zero with UF+NX. A result that rounds up to the minimum normal
  is kept.
- **Conversions:** FP→int saturates (per §7) and sets NV on
  overflow/NaN/infinity, NX when inexact in range. NaN converts
  to the maximum value of the destination type (signed and
  unsigned alike). W/WU results sign-extend from bit 31 into the
  64-bit GPR (RISC-V style, JS int32 friendly). Int→FP and
  fp↔fp round per the instruction/dynamic mode.
- **FCLASS** mask is the RISC-V bit order: −inf, −normal,
  −subnormal, −zero, +zero, +subnormal, +normal, +inf, sNaN, qNaN
  in bits 0–9.
- **FS gating:** FP instructions trap illegal while
  `sstatus.FS = 0` (reset state, §7), and so does any `fcsr` CSR
  access — lazy-save coherence, so an app cannot touch FP state
  the OS has not enabled. Any nonzero FS enables FP; a committed
  FP instruction (or fcsr write) sets FS = 3 (Dirty). Flag updates
  and the Dirty marking happen at commit in the RTL, so
  wrong-path/younger-than-trap FP work is architecturally
  invisible and FP traps/interrupts are precise.
- **sarch** layout: bit0 FP, bit1 SIMD, bit2 atomics, bit3 crypto,
  bits[15:8] VLEN in bytes. Stage 4a value is 0x0001 (FP present,
  VLEN 0 until SIMD lands).
- **Assembler syntax:** `.s`/`.d` suffix required, optional
  trailing rounding operand (`fadd.d v3, v1, v2, rne`; default
  dynamic), `v0`–`v31` with `f0`–`f31` as alias, `fmv.s/.d`,
  `fabs.s/.d`, `fneg.s/.d` pseudos, `.float`/`.double` directives.
- **Microarchitecture (not ISA):** second rename table for the v
  file, same ROB-as-rename scheme; FP issues on lane A only,
  single-cycle combinational execute in simulation (exact-integer
  behavioural datapath, like the combinational divider — a
  pipelined sticky-narrowed unit is FPGA-stage work). FLW/FLD/
  FSW/FSD share the LSQ/forwarding/cache/MMIO paths with integer
  loads/stores. Commit trace encodes an FP write as rd = 32+vd.

---

## 15. Stage 4b SIMD (18 Dec 2026) — encodings and semantics corners

Implemented in golden model, assembler and RTL (see `rtl/README.md`):
128-bit vectors in the unified `v0`–`v31` file — VLD/VST (masked),
V_R lane arithmetic (VADD…VFMA), V_R2 second rank (saturating,
widening, VQMOVN, VDOT_U8S8, VABS/VNOT, interleave/deinterleave),
VDOT.S8, VSHUFFLE, broadcast, immediate splat/shifts, mask
registers `k0`–`k7` with compare-to-mask and mask logic. The ISA
(§8) specified the instruction list, the V-format field layout and
the headline semantics; the corners below were open and are decided
here, smallest sensible reversible options, **flagged for Jeff** —
each is a small change in model+RTL if he wants it the other way,
until a compiler backend freezes them.

- **Encodings.** V_R funct[6:3] operation order as listed in §8.1
  (VADD=0 … VFMA=15, filling the field exactly). V_R2:
  VADD_SAT=0, VSUB_SAT=1, VMUL_WIDE=2, VQMOVN=3, VDOT_U8S8=4,
  VABS=5, VNOT=6, VINTERLEAVE=7, VDEINTERLEAVE=8; 9–15 reserved
  (element extract/insert and horizontal ops are the obvious
  future tenants — not in 4b, see gaps below). Width codes as
  §8.1 (0=i8 … 5=f64, 6–7 illegal). V_BCAST funct[6:3] = source
  kind (0 GPR, 1 FP scalar low bits, 2 vector element with the
  index in the vs2 field [3:0], [4] must be 0; unused vs2 must be
  0 for kinds 0/1). V_I: imm5 in the vs2 field, funct[6:3] =
  VSPLAT=0, VSLL_I=1, VSRL_I=2, VSRA_I=3, KAND=8, KOR=9, KXOR=10,
  KNOT=11, KMOV_K_X=12, KMOV_X_K=13 (4–7, 14–15 reserved).
  Unary ops (VABS/VNOT/VDEINTERLEAVE) require vs2 = 0; VSPLAT
  requires vs1 = 0; mask-logic ops require width/mask fields 0
  and kd/ks fields' high bits 0. Reserved-field violations trap
  illegal, as everywhere else.
- **KMOV added beyond the §8 list.** §8.1 named KAND/KOR/KXOR/KNOT
  in V_I space but no way to move a mask to/from a GPR, which
  makes mask state unsaveable by an OS and untestable by software.
  KMOV.K.X / KMOV.X.K fill that hole in the same funct space.
  Flagged as an addition, not a reading of the spec.
- **Mask semantics.** `k0` hardwired all-ones (writes discarded),
  mask field 0 = unmasked. Lane `i` is governed by `k` bit `i`
  (element lanes; byte lanes for VLD/VST/VSHUFFLE). Inactive
  lanes are **undisturbed** (§8.1) — including for VLD (old `vd`
  bytes kept) — with one exception: **compare-to-mask writes 0
  to inactive lanes** (the destination is a mask, and
  active-and-true is the value a compiler wants; undisturbed
  would need the old `kd` as a fourth source). Compare writes
  zero the `k` bits above the lane count. Masked-off FP lanes
  raise no `fcsr` flags, and masked-off load/store byte lanes do
  not fault (PMP/bus checked on active bytes only; a mask=0
  VLD/VST never faults, even misaligned at MMIO). Alignment is
  still checked whenever any lane is active.
- **VLD/VST encoding.** imm12 in bits [14:3], mask in [2:0],
  byte offset = sext(imm12) << 4 (16-byte scaling, ±32 KiB
  range). There is **no vector MMIO**: VLD/VST with any active
  lane outside RAM access-faults (cause 5/7), UART included.
- **Accumulate forms.** VDOT, VDOT_U8S8 and VFMA accumulate into
  `vd` (there is no third source register in the V format);
  masked-off lanes do not accumulate. VFMA is f32×4/f64×2,
  dynamic rounding, FTZ honoured, flags as scalar FMA. A
  compiler that must preserve the accumulator copies first
  (`vmv.v` pseudo). VDOT/VDOT_U8S8 require width code i32
  (destination geometry); VSHUFFLE requires i8 (index byte
  masked to 0–15); shifts are integer-width only, shift amount
  masked to the lane width (i8: 3 bits … i64: 6 bits), register
  and immediate forms alike.
- **Second-rank geometry.** VADD_SAT/VSUB_SAT are signed
  saturating (no unsigned variants specified; VMIN/VMAX likewise
  signed-only). VMUL_WIDE widens the **low half** of each source
  (i8×8→i16×8, i16×4→i32×4; width field = source width, mask
  bits index destination lanes) — the high half needs a
  shuffle/unzip first. VQMOVN is i32×4→i8 into bytes 0–3 only
  (upper bytes undisturbed), per-lane rounding shift from the
  vs2 i32 lanes (low 5 bits), rounding is add-half-then-floor
  (half up), then clamp to i8. VINTERLEAVE interleaves the low
  halves; VDEINTERLEAVE puts even elements in the low half and
  odd in the high. VABS is signed (INT_MIN wraps to itself) and
  sign-clearing for FP widths; VNOT/VAND/VOR/VXOR are bitwise at
  any width including FP.
- **FP SIMD semantics** are scalar FP per lane: canonical qNaN,
  FMIN/FMAX NaN rules, VCMP_EQ quiet / VCMP_LT signalling,
  dynamic rounding only (no rounding field in the V format),
  FTZ honoured, flags OR-accumulated across active lanes. No
  NaN-boxing inside a vector — f32 lanes are raw 32-bit values.
- **VS/FS gating.** Every vector instruction (mask ops and
  KMOV included — mask state is vector state) traps illegal
  while `sstatus.VS = 0`; a committed vector instruction sets
  VS = Dirty. FP-width vector *arithmetic* (VADD/VSUB/VMUL/
  VMIN/VMAX/VCMP/VFMA at f32/f64) additionally requires
  `FS ≠ 0` and marks FS Dirty, because it touches `fcsr`;
  bitwise/shuffle/zip/broadcast at FP widths are data movement
  and need VS only. (Inherited asymmetry, noted not changed:
  scalar FP writes the low half of a `v` register under FS
  alone and does not mark VS Dirty — DECISIONS #14 behaviour.)
- **sarch** is now 0x1003 (FP + SIMD, VLEN 16 bytes).
- **Assembler syntax:** width suffix required
  (`vadd.i8`, `vfma.f32`; `vdot.s8`, `vdot_u8s8`, `vshuffle`,
  `vqmovn` fixed-geometry), optional trailing governing mask
  (`vadd.i8 v3, v1, v2, k1`), `vcmp_lt.i8 k1, v1, v2`,
  `vbcast.i32 v3, a0` / `vbcast.f64 v3, v1` /
  `vbcast.i32 v3, v1[2]`, `vsplat.i8 v3, -3`, shift-immediate
  distinguished from shift-register by operand form,
  `vzip`/`vunzip` aliases, `vmv.v` pseudo.
- **Known gaps (honest):** no element extract/insert, no
  horizontal add/reduce, no unsigned saturating/min/max, no
  widening high-half form, no FP↔int vector conversion, no
  bf16/f16. All have reserved encoding room (V_R2 9–15, V_I
  4–7/14–15, width codes 6–7) and none is needed by the
  VDOT inference kernel; add when LenaOS code asks for them.
- **Microarchitecture (not ISA):** ROB/IQ/LSQ datapath widened
  to 128 bits (GPR/FP values ride in the low half), third RAT
  for the mask file, a fourth IQ source slot carries the
  governing mask, slot 3 carries the destination's old value
  only when masked or accumulating (unmasked overwrites keep no
  false dependence). Vector ops issue on the full lane,
  single-cycle combinational execute in simulation like scalar
  FP. VLD/VST share the LSQ/forwarding/cache paths (16-byte
  accesses never cross a 32-byte line); flags and FS/VS Dirty
  marking happen only at commit. Commit trace encodes a `v`
  write as rd = 32+vd with the full 128-bit value and a mask
  write as rd = 64+kd.

## 16. Stage 5 paging/TLB (18 Dec 2026) — semantics corners

- **Format.** Sv39-style: `ptbr` = {mode[63], ASID[59:44],
  root PPN[43:0]}, bits [62:60] read zero; 39-bit canonical VA
  (bits [63:39] replicate bit 38, else page fault), 40-bit PA.
  3-level tables, 4 KiB / 2 MiB / 1 GiB leaves; superpage low
  PPN bits must be zero. 64-bit PTE: RSW[63:54] ignored,
  PPN[53:10], reserved-zero[9:8], D A G U X W R V.
- **TLBs.** Split 16-entry I/D, fully associative, round-robin
  replacement, ASID-tagged with G entries matching any ASID.
  `SFENCE.VMA` (no operands) flushes all. `ptbr` writes do
  **not** flush — an OS reusing an ASID must SFENCE. No TLB
  install on a faulting translation, so fixing a PTE after a
  permission or A/D fault retries cleanly without SFENCE;
  changing an already-cached PTE needs SFENCE.
- **Permissions.** Fetch needs X (R under MXR), U pages never
  fetchable in S; loads R (or X under MXR), stores W; S access
  to U pages needs SUM (loads/stores only, never fetch).
  A required on any access, D on stores — A/D are fault-to-OS,
  never hardware-updated. Reserved encodings (W without R,
  pointer at L0, misaligned superpage) page-fault.
- **Interaction.** PMP is checked on the physical address
  after translation, including page-table walks (a PMP-denied
  walk page-faults the original access). Caches are physically
  tagged; `CACHE` ops take a VA and translate. Paging on
  translates both S and U; paging off is identity + PMP.
- **Verification.** Golden model + RTL: 10 directed paging
  programs and 8 randomised paging programs (4,604 commits)
  commit-trace-exact against the model, 18 Dec 2026.

## 17. Stage 6a SoC simulation slice (19 Dec 2026) — MMIO map

*Simulation only, started by the 2-hourly todo-kickoff under Jeff's
18 Dec direction. No DDR/HDMI/Ethernet/SD, no Cranelift, no LenaOS
port, no hardware. **Every address/width choice below is flagged
for Jeff** — this is the smallest reversible map that lets LenaOS
driver work start, not a frozen board ABI.*

- **Map.** Each peripheral owns a 4 KiB page (PLIC two):
  UART `0x10000000` (existing, DECISIONS #10), timer `0x10001000`,
  GPIO `0x10002000`, PLIC `0x10003000`, boot-ROM stub window
  `0x0F000000` (64 KiB reserved). Registers are 8-byte slots; an
  access must land exactly on a register base, size 1/2/4/8,
  naturally aligned. Loads return the low bytes; stores merge the
  low bytes into the register then mask to its width (UART data:
  low byte is TX, as before; GPIO set/clear: stored bits act).
  Read-only registers fault on store, write-only on load,
  undefined offsets fault (causes 5/7, `stval` = address), PMP and
  paging apply to the physical address as for RAM, and there is
  no vector MMIO (DECISIONS #15). MMIO is never cached and its
  side effect happens only when the access commits — wrong-path
  and younger-than-trap accesses are invisible, and no second
  instruction commits in the cycle an MMIO access completes, so
  the next instruction observes the new SoC state (this last rule
  was found by the `soc_timer_msip` test: a `sip` read committing
  in the same cycle as an `mtimecmp` store saw the stale pin).
  A store to UART status now faults in RTL as it always did in
  the golden model (previously the testbench silently ignored it).
- **Timer/RTC (CLINT-shaped).** `mtime` RW64 at +0x00,
  `mtime_freq` RO at +0x08, `msip[0..3]` RW bit0 at +0x10 stride
  8, `mtimecmp[0..3]` RW64 at +0x40 stride 8, reset to all-ones
  ("never", like `stimecmp`). Only hart 0 is wired: `msip[0]`
  pends SS, `mtime >= mtimecmp[0]` pends ST, ORed with the
  existing `sip`.SS/`stimecmp` CSR paths (both kept; which one
  LenaOS uses is a BSP choice). `mtime` ticks every clock in RTL
  and per retired instruction in the golden model, and
  `sstatus.CFREEZE` does not stop it, so exact `mtime` values are
  timing-dependent and are never compared across model/RTL —
  expiry and the compare registers are architectural.
  `mtime_freq` reads 10 MHz nominal in simulation; *flagged: the
  board tick rate, and whether `mtime` is also the RTC (no
  wall-clock/calendar registers in this slice).*
- **GPIO.** 32 pins: `out`/`oe`/`irq_mask` RW32, `in`/`irq_status`
  RO32 (`in` = `out` where `oe`, else the external pin level;
  `irq_status = in & irq_mask`), `out_set`/`out_clear` WO32
  atomic. LEDs are `out` bits with `oe` set, buttons are external
  inputs — *flagged: pin count and any board LED/button wiring.*
  Level-sensitive only; no edge latch/debounce in this slice.
- **PLIC-like external controller.** 32 sources, level-sensitive:
  1 = UART RX-ready, 2 = GPIO IRQ (`irq_status != 0`), 3–31
  reserved (priority storage exists, never pend — SD/Ethernet/
  PS2/blitter IDs to be assigned as they land). `priority[i]` RW
  3-bit at +8i (`priority[0]` RO 0, priority 0 never interrupts),
  `pending` RO32 at +0x100, and four contexts shaped at
  +0x1000 stride 0x40 (`enable` RW32 bit0 reads 0, `threshold`
  RW 3-bit, `claim`/`complete` at +0x10: load claims, store
  completes). Claim returns the highest-priority pending+enabled
  source above threshold (ties: lowest ID), or 0; a claimed
  source stops pending until the holding context completes it,
  even though its level stays asserted; completing a source the
  context does not hold is ignored, not a fault. Only context 0
  drives the core's external pin (SE); contexts 1–3 are register
  shape for the multicore stage, with no hart wired. *Flagged:
  source ID assignments beyond 1/2, priority width, context
  count/stride.*
- **Boot-ROM stub.** Header registers only at `0x0F000000`:
  magic `"F64BOOT1"`, header version 1, ROM base/size, RAM base,
  SoC base, harts wired (1) / shaped (4). Read-only; fetch from
  the window faults and reset is still PC 0 in RAM. *Flagged:
  ROM base/size, header format, and the real ROM contents /
  reset vector / DDR-init sequence — a board decision, deferred
  until there is a board.*
- **Assembler.** SoC addresses are predefined symbols (`uart_data`,
  `timer_base`, `mtime`, `mtimecmp0`, `gpio_base`, `gpio_out`,
  `plic_base`, `plic_claim0`, `bootrom_base`, …), usable in `li`
  and label arithmetic; redefining one is an error.
- **Verification (19 Dec 2026).** Golden model self-test 533
  checks, assembler 92; 9 directed GHDL SoC programs (GPIO/boot
  ROM, GPIO inputs, timer/msip, timer interrupt + WFI wake, PLIC
  claim/complete, PLIC + msip interrupts, MMIO faults,
  wrong-path MMIO, paging-mapped MMIO) and 8 randomised SoC
  programs commit-trace-exact against the model (deterministic
  subset: no `mtime` reads, interrupts masked, `mtimecmp[0]` only
  expired/never). Full-suite counts in `README.md`.

## 18. Inference accelerator before blitter (Jeff, 19 Dec 2026)

Jeff: *"inference probably more important than blitter so switch
them around in the list please"*. The masterplan spine is now
P1 single-core OOO proven (Stage 6 SoC → Cranelift → BSP LenaOS
boot gate unchanged) → **P2 inference accelerator (Stage 8a)** →
**P3 blitter (Stage 8b)** → P4 four cores later. The blitter is
still wanted, immediately after inference; only the order
changed. Stage 8 sections renumbered accordingly (§8.3 inference,
§8.4 blitter) in `F64-MASTERPLAN.md`.

## 19. Stage 6b SD-over-SPI simulation slice (19 Dec 2026)

*Simulation only, started by the 2-hourly todo-kickoff under Jeff's
18 Dec direction; masterplan §6.2 bring-up order (UART, boot ROM
stub, timer/PLIC, then SD SPI-mode first). No DDR/HDMI/Ethernet,
no Cranelift, no LenaOS port, no hardware (board still unbought).
**Every address/width/protocol choice below is flagged for Jeff**
— the smallest reversible controller that lets LenaOS driver work
start, not a frozen board ABI. (DECISIONS #18 is Jeff's
inference-before-blitter spine swap, same day.)*

- **Map.** One 4 KiB page after the PLIC's two: SD `0x10005000`.
  Registers are 8-byte slots as in #17, with one exception: the
  512-byte sector buffer is a window at +0x200 (aligned accesses
  of size 1/2/4/8 anywhere inside it). `control` WO32 at +0x00
  (store a command: 0 nop, 1 INIT, 2 READ, 3 WRITE, anything else
  completes with BAD_CMD), `status` at +0x08 (read + write-1-to-
  clear DONE/ERROR), `lba` RW32 +0x10, `irq_enable` RW bit0
  +0x18, `capacity` RO32 +0x20 (blocks; 0 until INIT succeeds),
  `clk_div` RW32 +0x28 (SCK period = 2·(div+1) core cycles).
  Read-only/write-only/undefined accesses fault as in #17, PMP
  and paging apply to the physical address, no vector MMIO,
  side effects only at commit. *Flagged: base address, buffer
  window vs auto-increment data port, register layout.*
- **Commands.** INIT runs the real SPI entry sequence on the
  pins: 80 clocks CS-high, CMD0, CMD8 (0x1AA echo checked),
  CMD55/ACMD41 (HCS, up to 100 attempts), CMD58 (OCR CCS must be
  1 — SDSC byte addressing is not in this slice), CMD16 = 512.
  READ is CMD17 and WRITE is CMD24, single 512-byte block at
  `lba` into/out of the buffer window, CRC7 on commands and
  CRC16-CCITT on data both ways, data token / data-response /
  busy-wait handled. No multi-block, no DMA, no SDIO.
  *Flagged: single-block-only, SDSC exclusion, no DMA (PIO copy
  through the buffer window is the LenaOS driver shape for now).*
- **Asynchronous completion.** A command store starts the SPI
  transfer and returns; `status` BUSY while it runs, DONE sticky
  on completion (success or error), ERROR + error code [15:8] +
  last R1 [23:16] (0xFF = no response/no command sent) + command
  echo [31:24], READY/CCS once INIT has succeeded. PLIC source
  **3** is the level `irq_enable & DONE` (claim/complete as #17;
  handler clears DONE then completes). Writes to control/lba/
  clk_div/buffer while BUSY are ignored. The golden model
  completes commands functionally at the control store, so BUSY
  duration is timing-dependent like `mtime` (#17) and is never
  compared across model/RTL: software polls, waits for the IRQ,
  or (in the randomised programs) settles on a timer/WFI pair so
  commit traces stay exact. *Flagged: async vs wait-stated bus,
  DONE-sticky/W1C shape, busy-write-ignore vs fault, IRQ on
  DONE-or-error vs separate error source.*
- **Errors** complete with DONE+ERROR and a code: 1 TIMEOUT
  (no R1 / ACMD41 / data-response), 2 NOT_INIT (READ/WRITE
  before INIT; no SPI traffic), 3 BAD_LBA (card R1 address/
  parameter error, R1 in status), 4 BAD_CMD, 5 DATA_TOKEN,
  6 CRC, 7 WRITE_REJECT, 8 BUSY_TIMEOUT, 9 R1_ERROR (including
  CCS=0). A failed READ before the data phase leaves the buffer
  untouched; buffer contents after a mid-data error are
  undefined. Timeouts are bounded byte counts sized for
  simulation (R1 16, token 64, busy 8192), not card-spec times.
  *Flagged: error-code assignments and timeout values — real
  cards need the spec's millisecond-scale waits.*
- **Clocking.** Software owns `clk_div`; the controller does not
  auto-switch to the ≤400 kHz init clock and back. The modelled
  card accepts any rate. *Flagged: init-clock handling is a
  board/BSP choice when there is a board.*
- **Modelled card.** Testbench behavioural card (SPI mode 0):
  ACMD41 ready on the second attempt, OCR CCS=1, CRC7/CRC16
  checked, write busy bytes, R1 address error past capacity;
  `SD_PRESENT=0` models an empty slot (INIT times out),
  `SD_BLOCKS` sets capacity (default 1024 blocks = 512 KiB,
  pattern-filled initial contents shared with the golden model).
  `capacity` reads the generic after INIT in place of a CSD
  parse. *Flagged: capacity source (CMD9/CSD parse later),
  card size/pattern are simulation fixtures.*
- **Assembler.** Predefined symbols `sd_base`, `sd_control`,
  `sd_status`, `sd_lba`, `sd_irq_enable`, `sd_capacity`,
  `sd_clk_div`, `sd_buffer`.
- **Verification (19 Dec 2026).** Golden model self-test 562
  checks, assembler 97; 10 directed GHDL SD programs (INIT/CMD17
  pattern read, CMD24 write/readback, error paths, empty slot,
  PLIC source-3 interrupt, poll/BUSY with busy writes ignored,
  wrong-path MMIO, paging-mapped MMIO, MMIO faults, buffer
  widths) and the 8 randomised SoC programs extended with SD
  registers/buffer/commands, commit-trace-exact against the
  model (3,730 commits). Full-suite counts in `README.md`.

## #20 Stage 6c PS/2 keyboard + mouse (19 Dec 2026, flagged for Jeff)

Next Stage 6 slice toward the BSP/LenaOS boot gate (masterplan
§6.2 bring-up order: PS/2 before USB HID): desktop input ahead of
HDMI scanout/Ethernet/DDR, which are larger. Simulation slice;
the PS/2 wire protocol (clock/data pins, start/parity/stop, ACK,
host inhibit) is FPGA-stage work — here bytes are injected into
the SoC on `rx_valid`/`rx_data` pins by the testbench/device
model and host TX bytes leave on `tx_valid`/`tx_data`.

- **Map.** One 4 KiB page at `0x10006000`: keyboard port at
  `+0x000`, mouse at `+0x100`, each `data`/`status`/`count`/
  `irq_enable`/`control` in 8-byte slots (exact-register-base
  rule as #17). `data` load pops one received byte (0 when
  empty), `data` store transmits one host-to-device byte
  (keyboard LED/reset, mouse enable — device command semantics
  are the device's, not the controller's). `count` is read-only
  FIFO occupancy; undefined offsets and vector accesses fault
  precisely, stores to `count` fault.
- **FIFO.** 16 bytes per port. Bytes arriving at a full FIFO are
  dropped (head kept) and set sticky `status` OVERFLOW (bit2),
  write-1-to-clear via `status` store. `status` bit0 RX-ready,
  bit1 TX-ready (always 1 in simulation; a real wire TX is
  ~1 ms/byte and will need a busy bit or TX FIFO on FPGA).
  *Flagged: depth 16, drop-newest vs drop-oldest, TX-ready
  fiction.*
- **Interrupts.** PLIC source **4** = keyboard
  `irq_enable & RX-ready`, source **5** = mouse likewise
  (level, claim/complete as #17; handler drains FIFO then
  completes). Sources 6..31 remain reserved.
- **Control.** Bit0 enable (reset 1; disabling clears the FIFO
  and drops further RX), bit1 write-1 resets FIFO + overflow.
  Reads return enable only. *Flagged: enable/reset shape vs an
  8042-style command register — deliberately not 8042-compatible;
  LenaOS driver is ours.*
- **Assembler.** Predefined symbols `ps2_base`,
  `ps2_kbd_data/status/count/irq_enable/control`,
  `ps2_mouse_data/status/count/irq_enable/control`.
- **Verification (19 Dec 2026).** Golden model self-test 575
  checks, assembler 99; 4 directed GHDL PS/2 programs
  (kbd/mouse pop+TX, overflow/W1C/reset, PLIC sources 4/5
  claim order, MMIO faults) commit-trace-exact, randomised SoC
  programs extended with PS/2 ops + injected scancode/mouse
  bytes. Full-suite counts in `README.md`.
- **Still open in Stage 6:** HDMI framebuffer scanout, Ethernet
  MAC, DDR model/controller, boot ROM contents/reset vector,
  Cranelift backend + LenaOS BSP (see masterplan §6.3/§6.4;
  Cranelift assessment: proper `f64-unknown-none` triple,
  flat-binary first, atomics before `alloc`).

## #21 Atomics LR/SC/AMO (19 Dec 2026, flagged for Jeff)

Jeff approved the sequence atomics → `alloc` → BSP → Stage 6 →
LenaOS compiling (pause before the inference accelerator), so
atomics land now, ahead of the Cranelift `alloc` gate. ISA §12
fixed the opcodes (LR `0x48`, SC `0x49`, AMO `0x4A`), R format,
`funct[9:7]` size, `funct[6]` acquire, `funct[5]` release,
`funct[4:0]` operation, cache-line reservation granule, TSO with
plain AMOs sequentially consistent. The corners below were open
and are decided as the smallest sensible reversible options —
**flagged for Jeff**, each is a small change in model+RTL+assembler
if he wants it otherwise.

- **Size/operation encodings.** Size code is log2 bytes: `2` =
  `.W` (4 bytes), `3` = `.D` (8 bytes); every other code traps
  illegal. AMO operations: ADD 0, SWAP 1, XOR 2, AND 3, OR 4,
  MIN 5, MAX 6, MINU 7, MAXU 8; 9–31 illegal. LR/SC operation
  field must be 0 and the LR `rs2` field must be 0 (reserved
  fields zero, §4.1). Any aq/rl combination is legal on any
  atomic. *Flagged: size-code and operation numbering are new
  frozen encodings the Cranelift backend will bake in.*
- **`.W` semantics.** The old word sign-extends into `rd` (as
  LW/W-ops do); the store touches only the low 4 bytes, the
  upper word of the 8-byte slot is preserved; MIN/MAX compare
  as signed 32-bit, MINU/MAXU unsigned 32-bit. SC.W likewise
  stores only the low 4 bytes of `rs2`. *Flagged: sign-extend
  vs zero-extend was open; sign-extend chosen for consistency
  with the rest of the W family.*
- **SC result.** `rd` = 0 on success, **1 on failure** (the
  only failure value; no other status codes). A failed SC
  stores nothing. Every SC attempt that passes its checks
  consumes the reservation, success or failure.
- **Reservation invalidation (deterministic, no spurious
  failure).** One reservation per hart: the physical 32-byte
  D-cache line of the LR. It is lost on: any committed store
  (scalar/FP/vector, this hart included) to the same physical
  line; an AMO to the same line; any SC attempt; CACHE
  invalidate/flush of the line (clean keeps it); trap or
  interrupt entry; ERET. It survives loads, FENCE, stores/AMOs
  to other lines, and D-cache eviction of the line. An SC whose
  reservation survived always succeeds — stronger than the
  bounded-retry guarantee in §12, and what makes single-core
  lock loops and the trace diff deterministic. A future second
  core must add coherence invalidation on other-hart stores to
  the line; the architectural rule above is written so that is
  an addition, not a change. *Flagged: same-hart store losing
  the reservation is the strict choice (RISC-V leaves it
  implementation-defined); it is also the choice that makes
  LR;store;SC fail identically in model and RTL.*
- **Checks and trap order.** Encoding (illegal) → natural
  alignment (LR misaligned-load cause 4, SC/AMO
  misaligned-store cause 6, `stval` = address; deterministic
  trap, never emulated — atomics do not get the §6
  trap-and-emulate path) → paging then PMP (LR needs read;
  SC needs write; AMO needs read then write, a read denial
  reporting the load causes 5/13 and a write or D-bit denial
  the store causes 7/15; A-bit required as for any access) →
  bus decode. A failed SC still takes all of these faults.
  Precise: no partial state on any trap, `rd` unwritten.
- **MMIO atomics trap.** Atomics are RAM-only: any SoC/MMIO,
  boot-ROM or out-of-RAM address access-faults (LR cause 5,
  SC/AMO cause 7) with no side effect — no UART TX, no PLIC
  claim, no SD command can be triggered atomically. *Flagged:
  if a future device wants atomic doorbells, that is a new
  decision, not an extension of this one.*
- **Ordering / implementation.** TSO as §12; plain AMOs
  seq-cst. The RTL serialises atomics at the commit head like
  CSR/CACHE/SYSTEM (dispatch and fetch stop behind them), which
  is a full barrier — stronger than aq/rl requires — so
  ordering is trivially honoured and reservation state is
  purely architectural. The cost is throughput (an atomic
  drains the ROB); a pipelined LSQ atomic is FPGA-stage work
  if LenaOS lock traffic ever shows it matters. The golden
  model is single-threaded in-order, trivially TSO.
- **Discovery.** `sarch` bit2 (atomics) now set: `sarch` =
  `0x1017` (FP + SIMD + atomics + paging, VLEN 16).
- **Assembler.** `lr.w/lr.d rd, (rs1)`, `sc.w/sc.d rd, rs2,
  (rs1)`, `amo<op>.w/.d rd, rs2, (rs1)`, optional `.aq`/`.rl`/
  `.aqrl` (or `.aq.rl`) after the size. Address is exactly
  `(rs1)` (`0(rs1)` accepted, nonzero offset rejected — no
  offset field).
- **Verification (19 Dec 2026).** Full `tests/run-tests.sh`
  pass: golden model 631 checks, assembler 112, instruction
  suite 301 (166/174 base mnemonics implemented, 95.4%; atomics
  move from defined-not-implemented to implemented, only crypto
  remains), 80 directed GHDL programs (6 new atomic: LR/SC/AMO
  incl. register aliasing, reservation loss, all AMO ops .W/.D,
  traps, paging, trap/interrupt between LR and SC)
  commit-trace-exact, 24 randomised programs / 7,131 commits and
  8 randomised paging programs / 4,396 commits (both extended
  with LR/SC/AMO) plus 8 SoC randomised / 4,160 commits, all
  trace-exact against the golden model.

## #22 BSP slice (19 Dec 2026, flagged for Jeff)

Jeff's sequence alloc → **BSP** → Stage 6 remainder → LenaOS
compiling (pause before the inference accelerator). BSP crate
`bsp/` in this repo (hardware contract with the ISA/SoC docs;
toolchain gate `hello-bsp/` and later LenaOS consume by path),
gate-verified on the golden model: exact UART, instret 319863,
5 traps (1 external dispatch claiming 4,5,3,1 by priority,
3 timer ticks, 1 ECALL recorded+skipped). Regressions gates
1/2/3/atomic/alloc re-pass.

- **Boot/trap/CSR shim in assembly** (`bsp/boot.s`, assembled by
  `golden/f64_asm.py`, placed at 0x1000 by the flat linker with
  layout constants substituted as fixed lui+addi pairs): cg_clif
  `asm!()` cannot emit f64 yet, and CSR numbers are instruction
  immediates. Sets sp/gp/tp, `sstatus.FS/VS=1`, `stvec`,
  `sscratch` trap stack, zeroes BSS (proven against pre-dirtied
  RAM; image truncated before BSS — cranelift-object emits zero
  statics as PROGBITS, so the linker reclassifies all-zero
  writeable sections without inbound relocs as BSS), calls Rust
  `_start`, clears `stvec` so the harness `ebreak` halts.
  `.data` relocation copy not needed in simulation (load == run
  address); ROM/XIP board image adds it. *Flagged: shim shape
  until f64 inline asm lands.*
- **Simulation memory map** (`bsp::memmap`): image < 0x200000,
  heap 0x200000 + 256 KiB, tp 0x3d0000, trap stack top
  0x3e0000, stack top 0x3f0000, RAM 16 MiB in the gate.
  *Flagged: all of it — board/DDR decision in Stage 6 remainder.
  RTL testbench RAM is 256 KiB, so no GHDL run of the 742 KB
  gate image this slice.*
- **Drivers**: UART fmt::Write/RX, timer, GPIO, PLIC
  claim/complete, SD INIT/READ/WRITE polling + async start,
  PS/2 byte FIFOs — thin volatile MMIO over #17/#19/#20.
- **Trap policy**: dispatcher routes PLIC sources into fixed
  SPSC rings, timer tick+rearm, software IRQ clear, ECALL
  recorded+skipped, other exceptions recorded then halt.
  **No alloc, no FP/vector in handlers** (allocator lock not
  interrupt-reentrant; shim saves integer registers only).
  Nested traps unsupported. *Flagged: fatal-exception policy is
  LenaOS's to replace.*
- **Heap**: alloc-slice free-list allocator moved into the BSP
  over the fixed memmap arena; app declares the
  `#[global_allocator]` static.

## #23 Rust emulator after LenaOS compiling (Jeff, 19 Dec 2026)

Jeff: *"yes port golden model to rust. But after porting lenaOS
I think. I suppose it just ends up being another release on
LenaOS but with it's own emulator. in fact i don't mind which
project it is in."*

- **What.** Port the Python golden model to Rust as a fast
  functional emulator: QEMU-like machine definition, devices per
  the DECISIONS memory maps (#17/#19/#20 and Stage 6 remainder),
  framebuffer display once HDMI lands, disk images, monitor/debug
  interface as needed. Not a JIT and not an upstream QEMU target
  unless performance later demands it; functional speed first.
- **Sequence.** BSP → Stage 6 remainder (HDMI/Ethernet/DDR/audio/
  boot ROM) → LenaOS compiling → **Rust emulator** → pause before
  the inference accelerator, unchanged. The emulator is the
  LenaOS-on-f64 development platform before FPGA hardware.
- **Packaging.** A LenaOS release variant with its own emulator:
  boot LenaOS-on-f64 in a window. Project home undecided — Jeff
  does not mind; suggested split is emulator core in this repo,
  release packaging in LenaOS.
- **Correctness.** The Python golden model remains the reference
  until the Rust port is trace-diffed against it; no semantic
  divergence by construction.

## #24 DDR model / RAM sizing, Stage 6d (19 Dec 2026, flagged for Jeff)

Stage 6 remainder slice 1 (DDR → HDMI → Ethernet/audio/boot ROM).

- **RAM: 256 MiB at base 0** (`[0, 0x10000000)`, top just under
  the UART page). Justification: LenaOS is a desktop + browser +
  local inference engine — its images are ~3.8 MB xz but the
  writer alone was OOM-killed at a 1 GiB QEMU heap before the
  19 Dec fix, and a resident model + framebuffer (720p = 3.7 MB)
  + browser working set does not fit a 32 MiB ULX3S-class board
  (masterplan already calls 32 MB "the squeeze") or comfortably
  in 64 MiB; 256 MiB matches the Arty A7 256 MB DDR3 candidate
  and the ISA doc's 32–256 MB board range, at no simulation cost
  (sparse storage, below). *Flagged: if the chosen board ends up
  ULX3S-class, that is a smaller configured size discovered via
  the stub, not a different map; LenaOS would need a low-RAM
  profile. Base 0 and the low heap/stack layout are unchanged,
  so the BSP gate image/layout is untouched; LenaOS carves the
  rest of RAM itself.*
- **DDR controller stub** at `0x10007000` (next free SoC page):
  `+0x00 STATUS` RO (bit0 init_done=1, bit1 DDR-class,
  bits[15:8] version=1, value `0x103`), `+0x08 SIZE` RO64
  (configured RAM bytes), `+0x10 RAM_BASE` RO64 (=0). Stores and
  undefined offsets fault precisely; no vector MMIO; atomics
  RAM-only as #21. Init is done at reset in simulation — real
  DDR training/calibration is boot-ROM + board work, and no
  timing/latency model is claimed (zero-latency RAM as before).
  Boot-ROM header gains `+0x40` = RAM size, same value, so the
  future boot ROM and LenaOS discover size two ways.
- **Golden model**: `mem_size` configurable, default
  `RAM_SIZE_DEFAULT` = 256 MiB; storage is sparse 4 KiB pages
  (`SparseMem`, unwritten = 0) so a default instance no longer
  zeroes a 256 MiB bytearray (~0.29 s / 265 MB RSS measured).
  DDR `SIZE`/boot-ROM `+0x40` report the configured size, so
  small configs stay honest.
- **RTL**: `RAM_SIZE_BYTES` generic on core, SoC and testbench,
  defaulting to the legacy 256 KiB simulation config (directed
  fault tests keep their outside-RAM addresses); harness/BSP
  elaborations pass 268435456. Testbench RAM is sparse 4 KiB
  pages (access-type page table), so the 256 MiB config costs
  only touched pages. Address slices widened 18→28 bits; the
  imem top-word condition fixed (`a+4 <= RAM_SIZE`).
- **BSP**: `memmap::RAM_SIZE` 16 MiB → 256 MiB, `DDR_BASE`, and a
  `ddr` discovery module (status/init_done/size/ram_base).
  Heap 0x200000+256 KiB, tp/trap-stack/stack tops unchanged.
- **Boot-ROM window moves** `0x0F000000` → `0x20000000`
  (supersedes #17's address): the old window lies inside the
  256 MiB RAM, which made header reads shadow RAM in the model
  and take the D-cache path in RTL (caught by soc-randomised
  seed 3: boot-ROM `+0x40` returned a stale GPIO value). Above
  the SoC pages there is no overlap; still a header stub, fetch
  faults, real ROM/reset vector remains the boot-ROM slice.
  BSP `BOOTROM_BASE` updated; the pre-#24 hello-bsp gate image
  embeds the old constant and needs a rebuild before reuse.
- **Verification (19 Dec 2026).** Full `tests/run-tests.sh`
  pass (2m18s): golden model 641 checks (was 631; DDR discovery,
  default-256 MiB heap/stack/top write-read, past-RAM fault),
  assembler 112, instruction suite 301, 4 program cases, 82
  directed GHDL programs (2 new: `soc_ddr_ram` — status/size/
  base + boot-ROM `+0x40`, write/read at 0x200000, 0x3F0000-8
  and top-8, unwritten=0, LR/SC above 256 KiB, trace-exact at
  the 256 MiB config; `soc_ddr_faults` — RO store, undefined
  offset, past-RAM load, trace-exact dispatch), 24 randomised /
  7,131 commits, 8 paging-randomised / 4,396, 8 SoC-randomised /
  4,092 (alternating legacy 256 KiB and 256 MiB configs, DDR/
  boot-ROM discovery and high-RAM scratch in the mix), 4 GHDL
  program cases. BSP crate `cargo check` clean (host). The
  742,520-byte hello-bsp gate image now loads and boots under
  GHDL at 256 MiB (UART through `gpio in=0x5a5a1234` by 300k
  cycles / 95 s) but a full run did not finish in 573 s: GHDL
  runs ~3.2k cycles/s on this core and the BSP's SD polling at
  clk_div=4 costs ~42k cycles per block transfer, so the gate
  is a ~10-minute-plus run, not a per-slice check; directed
  programs above cover the RAM/DDR contract instead. Harness
  gained `--ram-size/--gpio-in/--ps2-*-hex/--timeout` for
  BSP-sized images when that run is wanted.

## #25 HDMI framebuffer display, Stage 6e (19 Dec 2026, flagged for Jeff)

Stage 6 remainder slice 2 (DDR #24 → HDMI → Ethernet/audio/boot ROM).

- **Controller** at `0x10008000` (next free SoC page), 8-byte slots:
  `+0x00 CTRL` RW (bit0 enable, bit1 irq_enable), `+0x08 STATUS`
  (bit0 active, bit1 vsync sticky W1C, bit2 mode_valid, bit3 error
  sticky W1C), `+0x10 FB_BASE` RW64 physical RAM, `+0x18 WIDTH`,
  `+0x20 HEIGHT`, `+0x28 STRIDE` (bytes/line), `+0x30 FORMAT`
  (0=XRGB8888, 1=RGB565), `+0x38 PERIOD` RW32 ticks/frame
  (0=auto), `+0x40 FRAME_COUNT` RO64, `+0x48 FRAME_HASH` RO32,
  `+0x50 CAPS` RO64 (version 1, max 1920x1200, both formats).
  Stores to RO / undefined offsets fault precisely; no vector MMIO.
  **PLIC source 6** = irq_enable & vsync (level, claim/complete as
  usual; handler clears vsync W1C).
- **Default mode 1280x720 XRGB8888**, stride 5120, FB at 16 MiB
  (clear of BSP image/heap/stack; LenaOS carves its own), disabled
  at reset. Justification: 720p is the LenaOS desktop target that
  fits the #24 RAM sizing (3.7 MB/frame, double-buffer 7.4 MB) and
  every HDMI sink; 1080p (8.3 MB, 148.5 MHz pixel clock) is within
  CAPS but not the default. Smaller test mode 64x48 (BSP
  `Mode::test_64x48`, directed GHDL). *Flagged: default mode/FB
  placement are Jeff's to move; nothing else depends on them.*
- **Scanout semantics (simulation).** Config is shadow-latched at
  enable and at each frame boundary (mid-frame writes never tear
  timing). One visible byte is read from physical RAM per tick
  (model: retired instruction, RTL: clock), stride padding
  skipped, FNV-1a/32 over visible bytes latched into FRAME_HASH
  at vsync with FRAME_COUNT++ and vsync sticky. PERIOD auto =
  visible bytes (scanout just completes); a shorter period
  underruns: ERROR sticky, hash stale, count/vsync still advance.
  Invalid mode (format/size/stride bounds, FB unaligned or past
  configured RAM) never activates: enable sticks ERROR. Exact
  frame timing is timing-dependent like mtime (ticks differ
  model/RTL); count/hash/status after a WFI wait are exact.
- **Coherency.** Scanout reads physical RAM and is **not**
  D-cache coherent: software cache-cleans the framebuffer before
  enable and after drawing (BSP `enable`/`present` do; directed
  program cleans every line). The TB RAM is behavioural multiport
  (dedicated combinational fb read port); on FPGA this is an
  arbitrated DDR read channel — arbitration/bandwidth is board
  work, no contention is modelled. Mid-frame FB writes tear as
  scanned, in both model and RTL (ordering differs with tick rate).
- **No TMDS yet.** Wire encoding, pixel clock and sync timings are
  FPGA-stage: 720p60 reference is 1650x750 total @ 74.25 MHz
  (1280x720 active, hsync 40/220/110, vsync 5/20/5 porches/sync);
  PERIOD is the simulation stand-in for that raster. Audio over
  HDMI, EDID/DDC and hotplug are likewise later slices.
- **Model WFI.** The golden model now fast-forwards WFI to the
  next enabled timer compare or display vsync (capped), as the
  RTL idles cycles until sie & sip; with no event in reach it
  stays a NOP. This is what makes vsync waits trace-exact (WFI is
  one commit in both). Side effect: mtime/time/cycle advance over
  a WFI settle in the model too — still never compared exactly.
  Also fixed en route: `SparseMem` slice get/set dropped bytes
  past a 4 KiB page boundary when the slice was shorter than a
  page (found by the display hash test; #24 storage bug).
- **BSP.** `display` module (Mode/configure/enable/disable/
  present/wait_vsync_poll/frame_count/frame_hash, fill_rect +
  checkerboard test pattern, cache-clean range via a new boot.s
  `cache clean` shim), PLIC `SRC_DISPLAY`, trap dispatcher counts
  vsync IRQs and clears vsync. `cargo check` clean (host).
- **Verification (19 Dec 2026).** Full `tests/run-tests.sh` pass
  (2m42s): golden model 657 checks (was 641; default mode/CAPS,
  valid/invalid, 64x48 hash, shadow latch, W1C/PLIC source 6,
  underrun, RGB565 config), assembler 112, instruction suite 301,
  4 program cases, **84 directed GHDL programs** (2 new:
  `soc_disp_frame` — pattern fill + cache-clean + enable + WFI
  vsync, claim=6, count=1, hash `0xa1667e87`, status
  0b111→0b101→0b100, trace-exact, 9,996 commits/21,918 cycles;
  `soc_disp_faults` — RO/undefined precise faults, invalid-mode
  ERROR, 500-tick underrun status 0b1111/count 1/hash 0,
  trace-exact dispatch), 24 randomised / 7,131 commits, 8
  paging-randomised / 4,396, 8 SoC-randomised / 4,371 (display
  config/status/count/hash/CAPS + PLIC source 6 in the mix,
  never enabled — vsync timing is not trace-exact), 4 GHDL
  program cases. BSP `cargo check` clean (host); no BSP gate
  re-run this slice (directed programs cover the contract, as
  #24). Limits: 1 byte/tick scanout, no TMDS/EDID/audio, no DDR
  arbitration model, hash is the only frame readback (no pixel
  sample register — dump is via the model `_disp_frame_bytes`).
- **Next slice (boot ROM) readiness.** Display needs nothing from
  the boot ROM: reset-disabled, default mode discoverable from
  registers/CAPS, BSP configures explicitly. The boot-ROM slice
  can assume DDR size discovery (#24), display CAPS/default mode
  and PLIC source 6 as fixed points; what it still owes is the
  ROM image/reset vector, DDR training on real boards, and
  loading LenaOS/BSP images (SD #19 is the obvious source).

## #26 Boot ROM completion, Stage 6f (19 Dec 2026, flagged for Jeff)

Stage 6 remainder slice 3 (DDR #24 → HDMI #25 → boot ROM →
Ethernet/audio). Supersedes the #17 header stub and the Stage 1
reset-PC-0 contract (#10).

- **ROM image.** `boot/boot.s` assembled by the golden assembler
  at origin `0x20000080`; `tools/make_bootrom.py` prepends the
  header and emits identical bytes to `golden/bootrom_image.py`
  (model) and `rtl/f64_bootrom_pkg.vhd` (SoC ROM);
  `tests/run-tests.sh` runs `--check` so the generated files
  cannot drift from the source. Image is 928 bytes in the 64 KiB
  window at `0x20000000`. Loads anywhere in the window read the
  image (zero past its end; no vector loads, as other MMIO),
  stores and atomics fault, fetch is allowed (I-cache fills via
  the SoC `rom_fetch` port muxed in the testbench; on FPGA this
  is a ROM/BRAM read port).
- **Reset vector + header v2.** Reset PC = `0x20000000` (model
  default; RTL core `RESET_PC` generic defaults there, the
  testbench passes 0 for RAM-loaded directed tests). `+0x00` is
  a `jal` over the header, so header fields shift by 8 from the
  v1 stub: `+0x08` magic `F64BOOT1`, `+0x10` version 2, `+0x18`
  ROM base, `+0x20` ROM size, `+0x28` RAM base, `+0x30` SoC
  base, `+0x38` harts wired, `+0x40` harts shaped, `+0x48` RAM
  size (configured size spliced in by model/SoC, as #24's
  `+0x40` was), `+0x50` entry (= ROM base), `+0x58` SD image
  LBA, `+0x60` recommended load address, `+0x68` stack reserve,
  `+0x70` header size, `+0x78` image size; code at `+0x80`.
  *Flagged: the v1→v2 offset shift breaks nothing external (the
  stub had no consumers outside this repo, all updated), but it
  is a header ABI change for Jeff to approve.*
- **SD kernel image format.** Header sector at fixed **LBA 64**
  (leaves LBA 0–63 for an MBR/partition table; payload from LBA
  65), 8-byte fields: magic `F64IMG1\0`, version 1, load
  address, entry, payload length, FNV-1a/32 checksum over the
  payload, rest zero. Validation: load 8-aligned and ≥ `0x1000`
  (BSP shim placement), entry 4-aligned inside the image,
  length non-zero, image ends ≥ 64 KiB below RAM top (that
  reserve is the boot/kernel stack; recommended load `0x1000`).
  `make_sd_image()` in the golden model builds cards; the
  harness/TB `SD_FILE` injects initial card contents.
  *Flagged: LBA 64, load-address floor/reserve and FNV-1a (not
  CRC32C — crypto extension is still stubbed, and the ROM must
  not depend on it) are Jeff's to move.*
- **Boot sequence.** Banner `f64 boot`, RAM size discovered from
  the DDR stub, `sp` = RAM top, SD INIT, header read + validate,
  payload sectors copied to RAM (partial final sector handled),
  checksum verified in RAM, loaded lines cache-cleaned,
  `fence.i`, jump to entry with **a0 = hartid, a1 = boot-ROM
  base, a2 = RAM size, a3 = load address**, S mode, paging/PMP
  off, interrupts masked. SD completion is awaited by WFI on
  the PLIC source-3 DONE level (`sie`=SE, `sstatus.SIE`=0), so
  BUSY duration is never observed and model/RTL commit traces
  agree exactly — the same determinism trick as the #19 WFI
  settle, without the fixed 12k-cycle wait. Real DDR training
  remains board work (init-done at reset in simulation, #24).
- **Fallback.** Any failure prints `no valid image (n)` —
  1 SD error/no card, 2 bad magic, 3 bad header, 4 bad
  checksum — leaves `n` in a0 and parks in WFI (`sie`=ST,
  `mtimecmp`=~0). No retry loop, no UART loader, no netboot:
  *flagged — a recovery loader is a board decision, and the
  parked WFI is the honest simulation behaviour.*
- **BSP/docs.** BSP `boot` module (header readers, image
  constants, FNV-1a), `memmap::BOOTROM_SIZE`, boot.s/README
  entry contract; assembler symbols `bootrom_entry`,
  `boot_image_lba`, `ddr_base/size`, `disp_base`; ISA doc reset
  contract updated.
- **Verification (19 Dec 2026).** Full `tests/run-tests.sh`
  pass (3m00s): boot-ROM `--check`, golden model **665 checks**
  (was 657; header v2, reset PC, valid boot to payload with
  boot args, bad-magic/checksum/header/no-card fallback),
  assembler 112, instruction suite 301, 4 program cases,
  **87 directed GHDL programs** (3 new, all trace-exact:
  `soc_boot_sd_image` — 700-byte pattern payload over 2 sectors
  to RAM at `0x10000`, UART `f64 boot` + `kernel OK`, boot args
  in s1–s3, 8,850 commits/35,390 cycles; `soc_boot_bad_magic`
  — pattern card, fallback (2), trace-exact prefix to the
  parked WFI; `soc_boot_bad_checksum` — fallback (4), likewise),
  24 randomised / 7,131 commits, 8 paging-randomised / 4,396,
  8 SoC-randomised / 4,371 (boot-ROM header/code offsets added
  to the read mix), 4 GHDL program cases. BSP `cargo check`
  clean (host). No BSP gate re-run (directed programs cover the
  contract, as #24/#25; booting the BSP image itself from SD is
  the LenaOS-compiling milestone's job).
- **Next slice (Ethernet) readiness.** Nothing in the boot path
  blocks it: next free SoC page is `0x10009000`, PLIC source 7
  is free, the DMA coherency contract already exists (software
  `CACHE clean/invalidate` around device buffers, ISA §10 —
  SD PIO needed none, Ethernet DMA will), and the ROM loads the
  kernel from SD only, so Ethernet is a kernel/BSP driver
  concern, not a boot concern (no netboot unless Jeff asks).
  Audio likewise untouched. What Ethernet still owes: MAC/PHY
  model choice (RMII/MII pins are FPGA-stage), descriptor ring
  vs PIO buffer window (SD's 512-byte window is the precedent),
  and a TB packet peer.

## #27 Ethernet MAC, Stage 6g (19 Dec 2026, flagged for Jeff)

Stage 6 remainder slice 4 (DDR #24 → HDMI #25 → boot ROM #26 →
Ethernet → audio). MMIO `0x10009000`, PLIC source 7.

- **PIO packet windows, not descriptor-ring DMA.** *Flagged: this
  is the slice's main design choice.* The SD buffer window (#19)
  is the precedent and it is much simpler in every dimension that
  matters here: no DMA engine or RAM arbitration in the SoC, no
  descriptor format ABI to freeze before LenaOS has a network
  stack, no cache clean/invalidate contract around packet buffers
  (the copy through the window *is* the transfer), and a fully
  deterministic simulation contract. Cost: one frame in flight
  each way and a CPU copy of up to 1514 bytes per frame — at the
  simulated/FPGA RMII-class 100 Mb/s that is ~12k frames/s worst
  case, a copy the OOO core absorbs easily; it would not suit
  gigabit. CAPS advertises the PIO shape (bit48) so a v2
  descriptor ring can be added behind a version bump if
  throughput ever demands it. Span is `0x1800`: registers, TX
  window `+0x800` (RW), RX window `+0x1000` (RO, stores fault),
  2048 bytes each; next free SoC page `0x1000B000`.
- **Register map** (8-byte slots): `+0x00` CTRL RW (bit0 enable,
  reset 1 — link is up at reset in simulation, as PS/2 is enabled
  at reset, so peer frames injected at construction land
  deterministically; bit1 promiscuous; disabling drops a waiting
  RX frame), `+0x08` STATUS (link/tx_busy/rx_ready live RO,
  tx_done + error sticky W1C), `+0x10` IRQ_ENABLE RW (rx/tx/error
  bits; PLIC source 7 level is the OR of the enabled conditions),
  `+0x18`/`+0x20` MAC_LO/HI RW (byte 0 = LSB; default locally
  administered `02:66:34:00:00:01`), `+0x28` TX_LEN RW, `+0x30`
  TX_GO WO (store 1 transmits, 0 nop; SD_CONTROL precedent),
  `+0x38` RX_LEN RO, `+0x40` RX_ACK WO (store 1 releases the RX
  frame), `+0x48` LINK RO (up | full-duplex<<1 | Mb/s<<16;
  100FD in simulation, 0 when link down), `+0x50` CAPS RO64
  (version 1 | max_frame 1514<<16 | buf 2048<<32 | PIO<<48),
  `+0x58..+0x80` RO32 counters tx_frames, rx_frames, tx_errors,
  rx_errors (bad FCS/runt/oversize), rx_filtered, rx_overflow.
  RO/WO/undefined accesses fault precisely, as elsewhere.
- **Frame contract.** Buffers hold the frame without FCS
  (dst..payload). TX_LEN 14..1514: hardware zero-pads to 60 and
  appends FCS (CRC-32/ISO-HDLC, low byte first). Any TX failure
  (disabled, link down, bad length) completes with tx_done +
  error sticky + tx_errors and no wire frame, so the driver
  always wakes. RX wire frames are 64..1518 bytes incl. FCS;
  FCS is verified and stripped, RX_LEN = wire−4. Deterministic
  drop order: disabled/link-down/RX-occupied → rx_overflow +
  error sticky, buffer untouched; runt/oversize/bad-FCS →
  rx_errors + error sticky (buffer holds received bytes up to
  the window, as RTL streaming leaves them); other-unicast while
  not promiscuous → rx_filtered, no error; broadcast/multicast
  always accepted. TX window/TX_LEN writes while TX_BUSY are
  ignored in RTL (model is never busy).
- **Timing contract.** The golden model completes TX functionally
  at the TX_GO store and captures the wire frame in `eth_out`;
  peer frames are injected via the constructor/`eth_inject`
  (wire bytes incl. FCS). RTL streams 1 byte/clock on
  `eth_rx_*`/`eth_tx_*` valid+last ports (RMII/MII pins and PHY
  management are FPGA-stage; no MDIO/autonegotiation model, link
  is a TB generic / model flag). TX_BUSY duration is
  timing-dependent like SD BUSY (#19) and never compared until
  software waits (WFI on PLIC source 7) for tx_done.
- **BSP.** `eth` module (mac/set_mac, link, caps, counters,
  enable/promiscuous, irq enable, `send_start`/`send_poll`,
  `recv`/`rx_ack`), `memmap::ETH_BASE`, PLIC `SRC_ETH`; trap
  dispatcher counts source 7, clears the stickies and masks
  IRQ_RX while a frame waits for the driver (level source;
  `rx_ack` re-enables). `cargo check` clean (host); no BSP gate
  re-run this slice (directed programs cover the contract, as
  #24–#26).
- **Verification (19 Dec 2026).** Full `tests/run-tests.sh` pass
  (3m05s): golden model **687 checks** (was 665; reset/MAC/link/
  caps, deliver/FCS-strip, occupied overflow, filter/promiscuous/
  broadcast, bad-FCS/runt/oversize, PLIC source 7 claim/W1C, TX
  pad+FCS exact wire bytes, bad-length/disabled/link-down
  error-completion, MAC reprogram, RO/WO/undefined faults),
  assembler 112, instruction suite 301, 4 program cases, **90
  directed GHDL programs** (3 new, all trace-exact:
  `soc_eth_frame` — injected RX claimed as PLIC 7, RX_LEN/bytes/
  status exact, TX wire frame captured byte-exact incl. padding
  and FCS, claim=7 on tx_done, 79 commits/225 cycles;
  `soc_eth_errors` — bad FCS + runt + oversize + filtered then
  valid broadcast delivered, counters 3/1/1, bad TX lengths
  error-complete with no wire frame, 36 commits/1,811 cycles;
  `soc_eth_faults` — RO/WO/RX-window/undefined/past-window
  precise faults, trace-exact dispatch), 24 randomised / 7,131
  commits, 8 paging-randomised / 4,396, 8 SoC-randomised /
  **4,640** commits (Ethernet config/status/counters/windows +
  PLIC source 7 in the mix, no TX_GO or peer traffic — TX
  streaming timing is not trace-exact), 4 GHDL program cases.
  Limits: one frame each way, no MDIO/PHY/autonegotiation, no
  VLAN/jumbo, no DMA, 100 Mb/s link model only.
- **Next slice (audio) + LenaOS compiling readiness.** Audio is
  the last Stage 6 remainder item: next free page `0x1000B000`,
  PLIC source 8 free; nothing in Ethernet blocks it (the PIO
  window + WFI-on-done pattern transfers directly to a sample
  FIFO/buffer, and HDMI audio would ride the #25 display slice's
  FPGA-stage TMDS work — a standalone PCM/I2S-shaped controller
  is the simulation-honest choice, Jeff's call). For LenaOS
  compiling: the SoC surface LenaOS needs is now complete in
  simulation (UART/timer/GPIO/PLIC/SD/PS2/DDR/display/boot ROM/
  Ethernet, BSP drivers for each, boot ROM loads a kernel image
  from SD with boot args), so compiling LenaOS for f64 is gated
  by the toolchain (cg_clif `f64-unknown-none`, core+alloc+BSP
  gate already proven) and LenaOS's own porting work, not by
  missing devices; audio is not on that path unless LenaOS
  requires it to boot.

## #28 Audio I2S/PCM, Stage 6h (19 Dec 2026, flagged for Jeff)

Stage 6 remainder slice 5, last (DDR #24 → HDMI #25 → boot ROM
#26 → Ethernet #27 → audio). MMIO `0x1000B000`, PLIC source 8.
**Stage 6 remainder is complete in simulation.**

- **Standalone I2S/PCM-shaped controller, not HDMI audio.**
  *Flagged: this slice's main design choice, Jeff's call.* HDMI
  audio rides the #25 display slice's FPGA-stage TMDS work
  (audio sample packets in blanking, clock regeneration) and
  cannot be exercised until that exists; a standalone PCM
  controller is simulation-honest now, gives LenaOS an audio
  device to drive, and on a board maps to I2S pins + codec
  (Arty-class PMOD) or, later, the same sample stream feeding
  HDMI audio packets. Nothing in the register contract assumes
  which wire it drives.
- **Circular PIO buffer, not descriptor-ring DMA** (SD #19 /
  Ethernet #27 precedent, same reasoning: no DMA coherency
  contract, no descriptor ABI before LenaOS has an audio stack,
  deterministic simulation; CAPS bit48 advertises PIO for a v2).
  One 4 KiB page: registers + 2048-byte circular TX window at
  `+0x800`. Software writes PCM frames at TAIL, COMMITs a frame
  count, sets TOTAL and starts; refill ahead of TAIL on the
  low-watermark IRQ for streams longer than the buffer
  (512 S16-stereo frames ≈ 10.7 ms at 48 kHz — refill IRQ rate
  ~47/s at half-buffer watermark, trivial for the OOO core;
  a DMA ring is a v2 if CPU copy ever matters).
- **Register map** (8-byte slots): `+0x00` CTRL RW (bit0
  enable/run — reads back running, auto-clears on done/invalid
  start; bit1 flush write-1, reads 0; flush store without bit0
  also stops), `+0x08` STATUS (running/low/valid live RO;
  done/underrun/error sticky W1C), `+0x10` IRQ_ENABLE RW
  (low/done/underrun/error; PLIC source 8 level is the OR of
  enabled conditions, low = running & LEVEL ≤ WATERMARK),
  `+0x18` RATE RW32 Hz (reset 48000; valid 8000/11025/16000/
  22050/32000/44100/48000/88200/96000), `+0x20` FORMAT RW32
  (0=S16 stereo reset default, 1=S16 mono, 2=U8 stereo,
  3=U8 mono; change while stopped flushes the FIFO), `+0x28`
  TOTAL RW32 frames to play (0 = continuous until stop),
  `+0x30` COMMIT WO32 (append n frames at TAIL; overcommit
  rejected whole + error sticky + errors counter, FIFO
  untouched), `+0x38` LEVEL RO32, `+0x40` WATERMARK RW32
  (reset 64), `+0x48` CAPS RO64 (version 1 | buf 2048<<16 |
  formats 0b1111<<32 | PIO<<48), `+0x50..+0x70` RO32 played /
  underruns / errors / head / tail. RO/WO/undefined accesses
  fault precisely, as elsewhere.
- **Stream contract.** Config (rate/format/total/watermark)
  latches at start; config writes while running are ignored +
  error sticky + errors++. One frame streams per tick (model:
  retired instruction, RTL: clock, `aud_data/valid/len` frame
  port to the TB peer; I2S bit clock/LRCK/codec config are
  FPGA-stage — RATE is the nominal rate for that divider, as
  Ethernet's 100 Mb/s link streams 1 byte/clock in simulation).
  Empty FIFO while running emits a silence frame (zero bytes,
  frame-sized) and counts an underrun, so a bounded TOTAL play
  is exact — captured PCM + silence in model `audio_out` / TB
  `AUDIO_TX` — while LEVEL/HEAD/TAIL/counters mid-stream are
  timing-dependent and exact once done/stopped (SD BUSY
  contract, #19). Same-cycle CTRL/STATUS/COMMIT writes apply
  before that tick in both model and RTL (write-then-tick);
  writing the window at/behind HEAD while running races the
  streamer. Invalid config at start (bad rate/format,
  watermark > capacity) error-completes with done+error so a
  waiter always wakes. WFI fast-forward in the model advances
  to the next low/underrun/done IRQ event.
- **BSP.** `audio` module (caps/status/level/head/tail,
  rate/format/total/watermark, irq enable, W1C clears,
  counters, `commit`/`write_pcm` wrap-aware, start/stop/flush,
  `play_poll` one-buffer), `memmap::AUDIO_BASE`, PLIC
  `SRC_AUDIO`; trap dispatcher counts source 8, clears
  stickies and masks IRQ_LOW while low until the driver
  refills + re-enables. `cargo check` clean (host); no BSP
  gate re-run this slice (directed programs cover the
  contract, as #24–#27).
- **Verification (19 Dec 2026).** Full `tests/run-tests.sh` pass
  (3m28s): golden model **706 checks** (was 687; reset 48k S16
  stereo/caps/valid, buffer readback, overcommit rejected,
  config-while-running error, low-watermark PLIC source 8
  claim, bounded play exact samples+silence, W1C, invalid-rate
  start error-complete, U8 mono, continuous/stop/flush,
  RO/WO/undefined/past-window faults), assembler 112,
  instruction suite 301, 4 program cases, **93 directed GHDL
  programs** (3 new, all trace-exact: `soc_audio_play` —
  16-frame sine exact capture, 256-frame low-watermark claim=8
  then done claim, U8 mono at 22050, 280 frames captured
  byte-exact vs golden, 557 cycles; `soc_audio_underrun` —
  overcommit error, 4 pattern frames + 6 silence exact,
  underruns=6, invalid-rate start error-completes, 186 cycles;
  `soc_audio_faults` — RO/WO/undefined/past-window/CAPS precise
  faults, trace-exact dispatch), 24 randomised / 7,139
  commits, 8 paging-randomised / 4,344, 8 SoC-randomised /
  **4,581** commits (audio config/commit/flush/W1C/window +
  PLIC source 8 in the mix, never started — streaming timing
  is not trace-exact), 4 GHDL program cases. BSP `cargo check`
  clean (host). Limits: TX only (no capture/input), no volume/
  mute, no S24/S32 formats, I2S pins/codec + HDMI audio are
  FPGA-stage.
- **Stage 6 remainder complete + LenaOS compiling readiness.**
  The SoC surface is complete in simulation: UART, timer/RTC,
  GPIO, PLIC (sources 1–8), SD-over-SPI, PS/2 kbd/mouse, DDR
  discovery (256 MiB), HDMI framebuffer, boot ROM (SD kernel
  load with boot args), Ethernet MAC, audio PCM — golden
  model, RTL and BSP driver for each, all trace-exact against
  the model. Compiling LenaOS for f64 is therefore gated by
  the toolchain (cg_clif `f64-unknown-none`; core+alloc+BSP
  gate already proven) and LenaOS's own porting work (kernel
  entry on the boot contract, drivers over the BSP/MMIO map,
  paging/PMP setup), not by missing devices. Remaining
  hardware-stage items are FPGA work, not simulation slices:
  DDR training/controller, TMDS (+HDMI audio if Jeff chooses
  it), RMII/MII+PHY, I2S/codec, PS/2 wire protocol, real
  UART/SD clocking. Per Jeff's sequence: LenaOS compiling
  next, pause before the inference accelerator (step 6).

## #29 LenaOS compiling on f64 — first boot (19 Dec 2026, flagged for Jeff)

Jeff's sequence: Stage 6 remainder (#24–#28) → LenaOS compiling →
Rust emulator (#23) → pause before inference accelerator. Audit and
port plan: LenaOS `docs/PORT-F64.md` (214,900-line kernel+shared,
67 asm sites all x86_64/aarch64, first cg_clif check 71 errors, all
"third arch arm missing" class).

- **Arch seam, not fork.** Third arch arm beside x86_64/aarch64:
  rustc `target_arch = "riscv64"` interim shape + `CG_CLIF_F64=1`
  (proper arch still #7), `kernel/src/arch/f64.rs` providing
  cpu/interrupts/paging/gdt-shim/context/entry to the existing
  common surface; f64 BSP vendored at `kernel/vendor/f64-bsp`
  (re-sync from this repo, do not fork-edit). Common-code changes
  are cfg arms: real where the SoC has the device (UART, timer,
  PLIC, HDMI fb), absent stubs where it does not (PCI, USB, ATA,
  ACPI, RTC, HW RNG; SD/PS/2/Ethernet/audio drivers not yet wired
  into LenaOS subsystems).
- **No inline asm on f64.** cg_clif cannot emit f64 asm; entry/trap
  assembly is the BSP `boot.s` shim. Context switch is a struct
  only — real switch needs an external .s shim; scheduler switch
  call is cfg'd out. FP/vector context-save policy flagged.
- **Boot contract bridge.** Entry shim synthesises LenaOS BootInfo
  (identity map, 256 MiB, 1280x720 fb at 0xD000000, heap window
  96..208 MiB, stack top 0x5F00000) and calls `kernel_entry`
  unchanged. Flat payload at 0x100000, F64IMG1/LBA-64 compatible.
- **Gate result (19 Dec 2026):** kernel check + full codegen clean
  through cg_clif; flat image 63,862,312 bytes at opt-z/no-LTO
  (77 MiB at opt-3 — unaligned-access dispatch expansion is the
  dominant cost, aligned-marking is the known fix); golden model
  direct-load boot: exact LenaOS banner ("Version 1.0-beta - f64")
  complete by instret 2,670,000, init proceeds through mm/fs/
  process/drivers/storage/net to browser instance creation, where
  the 3 MiB framebuffer zeroing dominates Python-model time.
  x86_64 kernel `cargo check` still clean. SD boot-ROM path not
  yet exercised at this image size (FNV checksum over 61 MiB in
  the Python model); direct load only. *Flagged: image-size
  budget, heap window, fb carve-out, FP/vector save policy and
  the riscv64-name-for-f64 interim are Jeff's to move.*

## #30 Rust emulator — golden model ported, trace-diffed (19 Dec 2026, flagged for Jeff)

Jeff's sequence: Stage 6 remainder (#24–#28) → LenaOS compiling
(#29) → Rust emulator (#23) → **pause before the inference
accelerator** (not started).

- **Where/why.** `emulator/` crate in this repo (not LenaOS): the
  emulator is a second implementation of the f64 specification, so
  it lives beside the golden model and RTL it is diffed against;
  LenaOS consumes the binary as a release variant (#23). No external
  crates (PNG dump, CRC-32 and exact FP rounding are in-tree), stable
  Rust, library + `f64-emu` CLI.
- **Reference rule.** The Python golden model remains the
  specification. The port mirrors it deliberately, quirks included
  (SPP polarity, merge-on-store MMIO, WFI fast-forward,
  timing-dependent BUSY/streaming counters). Disagreement = Rust bug.
- **Surface.** Full ISA (integer/R3, FP exact rounding all modes +
  FTZ + canonical NaN, 128-bit SIMD/masks, LR/SC/AMO, PMP, paging/
  TLB, CSR) and full Stage 6 SoC (UART, timer/RTC, GPIO, PLIC 1–8,
  SD-SPI, PS/2, DDR 256 MiB discovery, HDMI fb scanout/hash, boot
  ROM embedded from `golden/bootrom_image.py`, Ethernet, audio).
  CLI: flat image load / SD card boot-ROM path, serial stdio,
  commit-trace and final-state dumps, framebuffer PNG.
- **Gate (19 Dec 2026).** `emulator/trace_diff.py`: all 93 directed
  `rtl/tests` programs + 200 randomised programs (integer/FP/SIMD/
  atomics/CSR/deterministic SoC MMIO, fixed seeds) + boot-ROM SD
  boot — commit trace, UART and final state identical to Python,
  294 cases / 285,619 commits. Two real bugs found and fixed by the
  diff (FCLASS normal sign bit; FMA/add truncation-to-zero sign and
  subnormal div/sqrt precision). LenaOS f64 image: UART at instret
  2,670,000 byte-identical to the golden model; speed 0.036 MIPS
  (Python, 74.8 s) → 24.3 MIPS (Rust, 0.11 s) on that workload,
  ~680×; ~25–27 MIPS sustained over 200M instructions into browser
  initialisation, well past the Python model's practical reach.
  Longer run: LenaOS reaches desktop/login/shell prompt by instret
  ~419M (7,880 UART bytes, 22 MIPS), and the SD boot-ROM path boots
  the full 61 MiB image to the same point (~570M instructions of
  ROM copy+FNV first). Two guest-side findings, not emulator bugs
  (trace-diff covers the semantics): the framebuffer is still all
  black at the login prompt — LenaOS f64 never enables the display
  controller (CTRL=0, frame count 0) and boot drawing is skipped —
  and after ~464M retired instructions an interrupt storm sets in
  (374M trap dispatches by 839M steps, handler not clearing the
  source), so the desktop idles in the trap handler. CLI
  `--max-steps` therefore budgets steps including dispatches, as
  golden `run(max_steps)` does, so a storm still terminates.
- **Limits, flagged.** Interpreter only, no JIT (~25 MIPS; block
  translation if desktop interaction needs it); single hart; crypto
  traps illegal as specified; Ethernet/audio/PS2 peer injection via
  library API, not CLI; serial input polled per 1M-instruction
  chunk. *Flagged for Jeff: crate location, reference rule, and
  whether ~25 MIPS is enough for the LenaOS release variant or a
  JIT slice comes before/after the inference accelerator.*

## #31 Release targets by folder, one branch (Jeff, 19 Dec 2026)

Jeff, 19 Dec 2026: target a 64-bit OOO CPU/system release bundle;
a separate release bundle including LLM acceleration; another
target, the 4-CPU blob. Asked branch vs other separation, Jeff
chose: *"or can we just separate by folder in one branch, like we
did for lenaOS.. maybe that's best"* — then *"ok go with that."*

- **One branch, folder separation** (LenaOS arch-arm pattern).
  Shared golden model, assembler, BSP, emulator and ISA docs stay
  common; targets diverge only where they must. Fixes land once,
  no cherry-pick drift. Branch only if a target ever needs
  incompatible ISA changes.
- **Target 1 — single-core OOO system** (current `rtl/`): CPU,
  Stage 6 SoC, BSP, Rust emulator, LenaOS port. The shippable
  baseline release bundle, always releasable from main.
- **Target 2 — inference** (`rtl/inference/` when built): LLM
  accelerator added to the single-core system, its own release
  bundle, does not destabilise the baseline. Blitter after
  inference per #18.
- **Target 3 — quad** (`rtl/quad/` when built): four cores,
  coherence/SMP, with **ONE shared inference accelerator**, not
  4x. Inference is bandwidth-bound on weights; four accelerators
  would starve on the same memory bus. One accelerator with a
  work queue any core can submit to, like a GPU beside CPUs.
  Quad-without-inference remains possible as the same folder with
  the accelerator omitted, if a bundle wants it.
- **No implementation yet.** Inference and quad folders are
  created when Jeff says go; the pause before the inference
  accelerator stands. Folder layout above is the plan, adapted
  to the existing structure (`rtl/f64_core.vhd`, `rtl/f64_soc.vhd`
  stay the single-core target; shared blocks factored out only
  when a second target actually needs them).

*Flagged for Jeff: target naming for release bundles, and whether
the baseline tags a release once the display/interrupt fixes land.*

## #32 Black framebuffer + "interrupt storm" root-caused and fixed (19 Dec 2026)

Correction to #30's two guest-side findings — both proved with
emulator diagnostics (trap counts by cause, PLIC claims by
source, display CTRL write counts, first-exception record,
`--watch` write watchpoint; all now in `f64-emu` stderr diag):

- **Not the mouse.** Jeff's guess checked specifically: PLIC
  claims by source 1..=8 were all zero, external-interrupt traps
  zero, vsync IRQ never enabled (CTRL bit1 off, source 6 never
  claimed), PS/2 mouse source 5 never unmasked (LenaOS input
  init returns early on the riscv64-shaped target, BSP init
  clears PS/2 irq_enable, FIFO empty). Timer traps were sane
  throughout (~1 per 10,000 instructions, 1 ms tick).
- **Storm was illegal instructions, not interrupts.** First
  exception at instret 366,814,627: cause 2 at the core `pause`
  inline-asm wrapper — `core::hint::spin_loop` on the
  riscv64-shaped target is RISC-V machine code
  (`.option +zihintpause; pause`), illegal on f64. First
  execution was LenaOS's 10M spin_loop login delay. The BSP
  fatal-exception handler then spun on the same illegal hint,
  nesting traps ~433 instructions apart, descending both stacks
  until trap-entry register saves overwrote the shim itself
  (stvec zeroed at instret 464,353,755), after which every step
  re-trapped at stvec: 479M cause-2 traps, instret frozen.
  Fixes, each in its own layer: cg_clif (CG_CLIF_F64) treats
  hint-only asm (`pause`/`nop`, incl. the .option form) as a
  no-op instead of emitting RISC-V bytes; BSP fatal exceptions
  park in WFI, never spin_loop; LenaOS f64 login delay sleeps
  on the mtime timer instead of 10M spins (~600M instructions
  under cg_clif expansion).
- **Black framebuffer:** configure landed (fb 0xD000000,
  1280x720, stride 5120, XRGB8888) and _start enabled scanout,
  but `f64_bsp::init()` quiesces every device including
  `display::disable()`, and LenaOS `interrupts::init` called it
  afterwards — CTRL=0, frame count 0. Arch init now
  re-configures and re-enables scanout after BSP init. The PNG
  was also black because login had never drawn (stuck in the
  delay/illegal trap above). Login background on f64 is flat
  colour for now: procedural wallpaper f32 maths costs >1B
  instructions under cg_clif expansion before the card appears
  (flagged for Jeff; revisit with aligned codegen/blitter).
- **Gate:** LenaOS login drawn and stable to instret
  1,258,165,932 (well past 464M): 0 exceptions, timer traps
  125,268, PLIC claims all zero, CTRL=1, 339 frames scanned,
  framebuffer all-nonzero, PNG
  `f64-emulator/lenaos-login-fixed.png` shows the login card.
  Emulator trace-diff vs golden: 294 cases / 285,619 commits
  identical. LenaOS x86_64 cargo check clean. Display tick
  hashing no longer div/mods per byte (halved MIPS with scanout
  on). Pause before inference accelerator stands; no JIT.

## #33 Synthesisable-core refactor slices 1–3, trace-diff gated (19 Dec 2026)

Jeff: "do f64 synthesisable-core refactor trace-diff gated"
(single-core baseline folder, release procedure step 1). Slices,
each gated by the GHDL harness directed + randomised commit-trace
diff vs the golden model (93 directed + 8 randomised + 8
paging-randomised + 8 SoC-randomised at `--random 8`):

1. **Trace ports.** The commit-trace textio file write — the last
   simulation construct in `f64_core.vhd` — is replaced by
   registered trace ports (2 commit slots/cycle: pc, signed rd
   -1/0..31/32+vd/64+kd, 128-bit value, wide flag; plus
   mispredict/rob_full pulses). `tb_f64.vhd` renders
   `f64_commit_trace.txt` byte-identical in format and
   intra-cycle order (commits, mispredict, rob_full), sampled on
   the falling edge so the halt cycle is captured.
2. **Bounded loops, shift-form dynamic reads.** Five `while`
   loops → bounded `for`+`exit` (PMP NAPOT scan, FP sqrt,
   commit/dispatch/fetch 2-wide loops). GHDL 4.1 `--synth`
   crashes (CONSTRAINT_ERROR, reproduced in isolation) on
   dynamic slice *reads* `v((off+i)*8+7 downto (off+i)*8)`;
   seven read sites (cache-line extracts in walker/load/atomic/
   fetch/writeback, FP sig mask, largest-finite bits) rewritten
   as shift+resize/mask, semantics identical. Same fix in
   `bootrom_byte` via `tools/make_bootrom.py` (image unchanged,
   `--check` clean).
3. **Sticky-narrowed FP alignment.** `fp_addsub`/`fp_fma` exact
   4096-bit alignment → 320-bit, aligning to the larger
   exponent with 160 bits below it and a sign-aware sticky for
   the truncated smaller operand (exact for rounding;
   truncation only at exponent diff >160). Zero-operand
   shortcuts preserve subnormal exactness.

**Measured synthesis** (`tools/synth_check.py`, GHDL 4.1 LLVM
`--synth --out=verilog`, Yosys 0.33; full detail
`rtl/SYNTHESIS.md`): `f64_soc` **synthesises** — 9.96 MB
Verilog netlist, boot ROM inferred ROM 928×8 replicated per
read port, SD/eth/audio buffers RAM. Yosys `synth_ecp5` on it
did not finish in 900 s on the shared 1.5-CPU box, so no SoC
LUT count is claimed. `f64_core` **OOMs GHDL synth** at the
6 GiB limit (~2 min, no netlist), including with `vec_exec`
stubbed in a scratch copy — scalar FP/div/sqrt combinational
datapaths plus variable-array ROB/IQ/LSQ/caches (registers +
muxes, not BRAM) exceed it. No core LUT/FF/BRAM or Fmax is
claimed; the 40–60 MHz proposal estimate remains unmeasured.

**Next slices:** multi-cycle shared FP/div/sqrt + lane-serial
vector execute (IQ-entry stall, architectural trace unchanged,
cycle counts move), then synchronous-read RAM decomposition
of caches/ROB/IQ (hit-latency/pipeline-timing change, same
trace gate), then Yosys+nextpnr PnR/Fmax on a named part.

*Flagged for Jeff: board decision still open and not made —
ULX3S (ECP5-85, open toolchain, 32 MB SDRAM squeezes
LenaOS+browser) vs Arty A7-100T class (Vivado, headroom) vs
cheaper finished 85K-LUT-class board with SDRAM/HDMI/SD routed
(his stated want). No hardware purchased. SoC simulation
assumes 256 MiB DDR (#24); a hardware config will be smaller
and discovered via BootInfo.*

## 34. Pause lifted: inference, blitter, quad arbiter (Jeff, 19 Dec 2026)

Jeff lifted the pause before the inference accelerator. Folder
split per #31, sequencing inference (8a) → blitter (8b) → quad
(P4, one shared accelerator):

- `rtl/inference/f64_inference.vhd` — int8 matmul
  C[MxN]=requantise(A[MxK]·B[KxN]), arithmetic shift + optional
  ReLU, register bus + DMA word port, MMIO page `0x1000C000`,
  PLIC source 9 on SoC integration. Golden model
  `golden/f64_accel.py`; TB vector diffed against it
  (C=[[29,0],[0,77]]), GHDL sim + `--synth` pass.
- `rtl/blitter/f64_blitter.vhd` — XRGB8888 fill/copy/alpha,
  MMIO `0x1000D000`, PLIC source 10. Golden blend/fill diffed
  in TB (0xFF472F27), GHDL sim + `--synth` pass.
- `rtl/quad/f64_quad_arbiter.vhd` — round-robin arbiter, four
  cores → ONE shared inference accelerator (#31), grant held
  to job release. TB fairness + `--synth` pass.

Next: SoC integration (MMIO decode, PLIC 9/10, DMA arbitration
through L2), descriptor/command-ring, 32-MAC/cycle lane widening,
BSP drivers, LenaOS dispatch with VDOT/software fallback, then
quad core replication + coherence. No board decision changed.

## 35. Inference + blitter SoC integration (19 Dec 2026)

Jeff lifted the pause (#34) and approved SoC integration the same
evening.  The standalone engines are now wired into the SoC
unchanged as compute cores (`busy_o`/`done_o` added); a sequencer
in `f64_soc.vhd` owns the architectural contract, mirrored
function-for-function in the golden model (the specification) and
the Rust emulator.

**MMIO.**  Inference `0x1000C000` (PLIC source 9), blitter
`0x1000D000` (PLIC source 10), one 4 KiB page each, 8-byte
register slots, exact-base decode, merge-on-store, no vector
MMIO.  Device registers: inference A/B/C/M/K/N/CFG at
+0x10..+0x40 (CFG shift[7:0], relu[8]); blitter SRC/DST/
SRC_STRIDE/DST_STRIDE/WIDTH/HEIGHT/CFG/COLOUR at +0x10..+0x48
(strides in pixels; CFG mode[1:0] 0=fill/1=copy/2=alpha,
alpha[15:8]).  Common tail: CTRL +0x00 (irq_enable, start
write-1, ring_enable), STATUS +0x08 (done/busy/error/
ring_nonempty, error code [15:8]; done+error sticky W1C, PLIC
level = irq_enable & (done|error)), CAPS +0x80 =
`0x0100004000010001` (version 1, lanes 1, descriptor 64 B, ring
max 256), RING_BASE +0x88, RING_SIZE +0x90, RING_HEAD +0x98 RO,
RING_TAIL +0xA0 (doorbell), COMPLETED +0xA8, ERRORS +0xB0.
Reserved offsets fault.  Address/colour/CFG stores mask to 32
bits, dimension/stride to 16.

**Jobs.**  Direct start (CTRL.start) or 64-byte command-ring
descriptors (opcode 1, seq[63:32], device fields packed, word 6
completion writeback status/err/seq-echo).  Ring size power of
two 2..256, base 64-aligned in RAM, head==tail empty so size-1
outstanding; tail write is the doorbell, ring-enable also kicks;
disabling while idle resets head/tail.  Jobs validate whole
before any DMA write (no partial writes on error): dims/mode/
shift (code 1), address range/alignment incl. nonzero descriptor
address high half (2), bad opcode (3), ring config/tail (4),
stride<width (5; fill ignores source).  Invalid descriptors
error-complete, advance head and the ring continues; bad ring
config / rejected tail set done+error and count ERRORS but not
COMPLETED; every consumed descriptor and every direct start
counts COMPLETED.  Starting does not clear done/error stickies.

**DMA + coherency.**  Both engines and both ring fetch/completion
writers share one 32-bit physical-RAM DMA word port through a
round-robin arbiter (TB RAM in simulation; arbitrated DDR/L2 on
FPGA).  DMA bypasses the D-cache like display scanout: software
CACHE-cleans inputs/descriptors before start/doorbell and
invalidates outputs/completion words after done (BSP drivers do
this).  Overlapping buffers are defined by exact raster order
(inference i,j,k; blitter y,x); golden/emulator execute in that
order, not snapshot order.  Golden/emulator complete jobs
functionally at the start/doorbell store (BUSY never observed);
RTL BUSY/head timing is timing-dependent, completion state,
counters, writeback, PLIC-after-settle and RAM exact — directed
tests settle via timer/WFI like SD.  Config writes while a
device is busy are ignored in RTL; software waits for done/head
before reconfiguring (same contract as SD BUSY).

**Verification.**  Golden self-test 720 checks (was 706);
standalone inference/blitter/quad TBs still pass; 4 new directed
trace-compared programs (direct+PLIC, ring wrap+bad descriptors,
concurrent rings over the arbiter, faults) — 97 directed total —
plus randomised SoC programs poking accel registers (never
starting a job) and emulator trace-diff including accel final
state.  The concurrent-ring test also exposed a pre-existing
core bug: a D-cache fill starting in the same cycle as an
inflight MMIO access sampled the MMIO read data as fill beat 0
(MMIO has dmem-port priority); fill/writeback beats now advance
only when the port actually carried them (`port_owner_v`).
Gates: GHDL harness 97 directed + 8 randomised + 8 paging +
8 SoC randomised trace-compared programs pass; emulator
trace-diff 122 cases (97 directed + 24 randomised + boot-ROM)
identical; BSP `cargo check` pass; GHDL `--synth` of `f64_soc`
(with both engines) pass.  Core `--synth` still OOMs (#33); no
LUT/Fmax claimed.

**Not in this slice** (next, in #34's order): 32-MAC/cycle lane
widening (CAPS lanes stays 1), LenaOS dispatch with VDOT/software
fallback, quad core replication + coherence, FPGA DMA/L2 and
board work.  BSP gained `accel`/`inference`/`blitter` drivers
(direct poll + ring producer, cache clean/flush) and PLIC 9/10
trap handling.

## 36. Core synthesis slices 4a-4f: slow unit, lane B, broadcast (19-20 Dec 2026)

Jeff's pipeline order after LenaOS Beta 1.01: f64 next (possibly
overnight), Rattle last, Godot/Unity/Unreal FPS only after both.
Board choice remains Jeff's; nothing bought; no LUT/Fmax claimed
until place-and-route evidence exists.

**What changed** (rtl/f64_core.vhd only; architectural trace
unchanged, cycle counts move):

- **Lane B simple-only execute** (4a): `execute_simple_b` is a
  separate procedure so synthesis no longer replicates lane A's
  full datapath; mul/div functs and ALU_R3 leave the simple set.
- **Shared multi-cycle slow unit** (4b): integer div/rem iterate
  restoring division (32/64 cycles); FP div/sqrt iterate with
  normalised mantissas (117/59 cycles, exact guard+sticky
  rounding through the existing `fp_round`); scalar FP
  add/sub/mul/min/max/FMA run as a synthetic one-lane vector op
  sharing the vector lane datapath (f32 NaN-boxing pre-checked);
  vector ops step one lane per cycle (16 cycles) through
  `vec_step`, replacing 16 replicated lanes.  Issue select holds
  slow ops while the unit is busy; flushes cancel a younger
  in-flight op by seq.  Combinational `fp_div`/`fp_sqrt` and the
  alu_r dividers are deleted.
- **Narrowing** (4c): cache tags 52->18 bits (cached addresses
  are RAM <=256 MiB or boot ROM), BTB tags to pc[29:8], ROB/IQ/
  LSQ seq to 12-bit serial numbers.
- **Dispatch capture** (4d): one read port per source slot.
- **Store-to-load forwarding** (4e): shift/mask merge per older
  store instead of a 96x16x16 byte-compare array.
- **Queued result broadcast** (4f): wakeup() queues tag/value;
  one wakeup array applies them after execute, before dispatch.
- IQ mask operand val4 narrowed 128->16 bits.

**Verification.** Each slice gated by the GHDL harness trace-diff
vs the golden model: 97 directed + randomised/paging/SoC
programs pass at every slice (8+4+4 randomised at 4b/4e/4f).
Two bugs were caught by the gate and fixed in-slice: synthetic
vector-op field positions, FP-div dividend alignment, and scalar
f32 NaN-boxing through the vector lane.

**Synthesis.** GHDL 4.1 `--synth` on f64_core previously OOMed at
the 6 GiB cell limit (~2 min, #33).  After 4a-4f it runs at
~450 MiB peak RSS in the first 100 s (stub-profiled: forwarding
and wakeup replication were the two largest contributors) and no
longer OOMs; netlist completion time on this shared box and the
full result are recorded in rtl/SYNTHESIS.md.  Caches/ROB/IQ/LSQ
are still variable arrays (registers + muxes), not inferred
synchronous BRAM: that decomposition (pipelined fetch/load cache
read ports) is the next slice, then Yosys+nextpnr and a real
Fmax on a named part.  No board chosen, nothing bought.

## 37. D-cache synchronous-RAM decomposition (20 Dec 2026)

Jeff ordered a Tang Mega 138K (GW5AST-LV138PG484A) for f64;
Gowin place-and-route and board steps are conditional on Jeff,
so this stream stops after the synchronous-RAM slice and the
pipeline moves to Rattle.  No LUT/Fmax claimed without PnR.

`dc_data_v` (128 sets x 2 ways x 32 B variable array, five
combinational read clients) is now `dc_ram`, a signal array
with one synchronous read port and one write port.  Clients
(walker, serial head, load execute, store commit, dirty-victim
writeback) register (client, key, set, way) and stall/retry;
the line is captured at the top of the next cycle and consumed
after re-checking tag/valid/dirty.  A last-write bypass forwards
a line written earlier in the consuming cycle; one RAM write
per cycle is enforced (fill/store-commit/serial AMO-SC
serialise, second store commit defers).  A granted load issues
first on lane A to avoid grant deadlock; flushes cancel pending
requests whose requester is gone.  The write is registered and
applied at a single assignment site in phase H: multiple
call-site RAM assignments defeated GHDL RAM inference
(measured 64-Kibit flattened register), the single site infers
RAM 256 bits x 256.

Gate: GHDL harness SELF-TEST PASS, 97 directed + 4 randomised
(1,197 commits) + 8 paging-randomised (4,344 commits) + 8
SoC-randomised (4,638 commits), trace-diff vs golden model.
GHDL `--synth` memory figures in rtl/SYNTHESIS.md.  One directed counter expectation
moved (cache_eviction_lru 3h/4m -> 4h/3m) from the added read
latency shifting access order; values/trace unchanged.

## 38. Performance counters (22 Dec 2026)

Jeff called the counters slice forward (sequence: counters ->
single-core improvements -> 2-core coherence -> replicate,
shoot for 8 cores).  Eight read-only U-readable CSRs beside
cycle/time/instret, chosen over an MMIO page so they work in U
mode, need no SoC decode and read through the existing serial
CSR path: 0xC03 perf_rob_full, 0xC04 perf_iq_full, 0xC05
perf_lsq_full (dispatch-stall cycles, first blocking structure
in ROB/IQ/LSQ order, counted once per cycle dispatch makes no
progress), 0xC06 perf_icache_miss, 0xC07 perf_dcache_miss
(the existing debug miss counters, now architectural),
0xC08 perf_mispredict (events), 0xC09 perf_fetch_bubble
(cycles fetch produced nothing with queue room and fetch not
stopped), 0xC0A perf_slow_busy (cycles the shared multi-cycle
unit was occupied).  64-bit, wrap silently, reset zero, not
frozen by CFREEZE (only cycle/time freeze, #9).

Microarchitectural, not architectural state: golden model and
Rust emulator expose the CSRs read-only/U-readable reading
zero; trace-diff programs must not observe them.  Directed
harness program 98 (perf_counters) forces each stall/event --
dependent ADDs behind a DIV fill the IQ, hitting loads behind
a DIV fill the LSQ, PREFETCHes behind a DIV fill the ROB --
and reduces each counter to a moved/not-moved flag, so no
exact timing value is baked into the gate.

## 39. Store-forward size fix + radix-4 divider (22 Dec 2026)

Jeff kicked off F64 work in parallel with LenaOS 1.1.  First the
latent random seed-6 FLW divergence (pc 0x3a0, RTL
`ffffffffebffffff` vs golden NaN-box `ffffffff00000000`),
reproduced before fixing: the LSQ byte mask was initialised
all-ones and only VST set it, so scalar stores forwarded all
16 bytes; a younger FLW adjacent above an uncommitted FSW
received the store register's upper bytes.  Fix: scalar stores
set mask to exactly `size` active bytes at execute.  Directed
regression `ooo_store_forward_size` (program 99) covers
SB/SH/SW/FSW with poison upper bytes and loads above/below
behind a DIV commit head; it failed on every size before the
fix and passes after.  Randomised seeds 1-24 all pass,
seed 6 included.

Single-core improvement chosen from the #38 counters, measured
on kernels: ALU loop 3,048 cycles (no structural stalls),
load stream 1,639 (32 D-cache misses), branchy 8,068
(7 mispredicts), DIV/REM loop 25,653 cycles with
`perf_slow_busy` 25,600 and `perf_iq_full` 23,461 -- the
shared restoring divider was the bottleneck.  It now takes
two restoring steps per cycle (radix-4 equivalent, same
recurrence unrolled, bit-identical quotient/remainder;
odd FP-div count 117 takes a final single step).  DIV/REM
kernel: 12,853 cycles, `perf_slow_busy` 12,800.  No LUT/Fmax
claim: Gowin place-and-route on the Tang Mega 138K still
needs Jeff, and the extra subtractor chain is exactly what
PnR must judge.

## 40. D-cache load-read lookahead (22 Dec 2026)

Next single-core slice from the #38 counters.  The #37
synchronous D-cache RAM has one arbitrated read port: a hitting
load requested it in cycle N, the line captured at the top of
N+1, the load consumed in N+1 and the next load could only
request in N+2 -- 0.5 loads/cycle sustained, however ready the
IQ was.  Measured on the load-stream kernel
(`tools/perf_loadstream.py`: 256 iterations x 8 LD stride 16
from 0x8000, four lines, 2,048 loads + ADDI/BLT, counters read
into r20-r27): 4,407 cycles, `perf_iq_full` 1,784,
`perf_dcache_miss` 4.

Fix is a lookahead registration, not a second port or a deeper
queue: in phase E, after both lanes execute and broadcasts
apply, if the read port is free (typically because lane A just
consumed a grant), register the next load's read in that same
cycle so it captures and consumes next cycle.  Candidate is
the oldest ready load (sources woken, every older store's
address known) and only when execute would take the plain hit
path -- paging off, FS/VS gates open, VLD mask nonzero,
aligned, fully in RAM, PMP endpoints clear, cache hit.
Paging-on, MMIO, miss, misaligned and illegal loads are
skipped and keep the normal request path; duplicating TLB/walk
rules for a timing optimisation was not worth the divergence
risk.  Arbitration guards keep the lookahead from starving
the clients phase order prefers: no registration while the
fill/writeback FSM is busy, a page walk is active, or the ROB
head is a store/serialising instruction, and an older ready
branch/store/slow op keeps lane A next cycle (a ready loop
branch is never delayed by a speculative load chain).  A
higher-priority client that appears after registration waits
at most the one consume cycle, because the guard then blocks
the next registration.

Optimisation only; correctness does not depend on it.
Execute re-checks translation, traps, PMP, bus decode and
tag/way before consuming, store forwarding still merges over
the captured line, and a store commit cannot write the line
in the consume cycle (it needs the same read port first, in
phase D).  Every non-consume load outcome (FS/VS illegal,
VLD mask=0, misalign, walk stall, page/PMP/bus fault, MMIO,
miss) now cancels a grant registered for that load, as do
mispredict/trap/interrupt flushes (existing client-2 handling);
a grant whose set/way no longer matches the execute lookup
(line evicted and refilled in the other way) is dropped and
re-registered instead of holding the port.  Selection is one
pass over IQ and LSQ, not a second IQxLSQ product.

After: load-stream kernel 2,365 cycles (9 cycles/iteration:
8 load consumes + 1 branch; setup/counter reads/EBREAK make
up the rest), `perf_iq_full` 0, `perf_dcache_miss` still 4,
dcache hits 2,044 both sides.  Directed regression
`dcache_load_prefetch` (program 100) covers back-to-back hits
same-line and different sets behind uncommitted stores
(forwarding over the prefetched line), a store between loads,
a miss between hits (CACHE flush), a mispredicted loop exit,
and a trapping load with younger hitting loads behind it,
golden commit trace compared.  Gate: GHDL harness SELF-TEST PASS, 100 directed + 24 randomised (7,139 commits) + 8 paging-randomised (4,344 commits) + 8 SoC-randomised (4,638 commits), trace-diff vs golden model.  No LUT/Fmax
claim: the extra IQ/LSQ scan and PMP endpoint checks are
combinational area/timing PnR must judge on the Tang Mega
138K, as with #39.

## 41. Multiply on lane B (22 Dec 2026)

Next single-core slice from the #38 counters.  Integer
multiply was single-cycle combinational in alu_r but
is_simple_alu excluded functs 10-17/33-37, so MUL/MULH/
MULHSU/MULHU/MULW issued on lane A only: independent
multiplies capped at 1/cycle however ready the IQ was.
Measured on tools/perf_mul.py (256 iterations x 8
independent MUL + ADDI + BLT, counters in r20-r27):
2,349 cycles, no structural stalls -- pure issue width.

Fix: lane B gets its own multiplier.  is_simple_alu now
admits multiply functs 10-13/33; execute_simple_b calls
alu_r instead of alu_simple for ALU_R.  Div/rem functs
14-17/34-37 stay excluded and keep lane A's slow unit
(alu_r returns zero for them, so a lane-B DIV would be a
correctness bug -- directed program 101 interleaves DIV/REM
between MUL pairs to pin this).  The D-cache load lookahead
(#40) reads is_simple_alu for older lane-A work, so an older
ready MUL no longer blocks prefetch registration: it can
issue on lane B while the load takes lane A.

After: perf_mul 1,329 cycles (5 cycles/iteration, the
2-wide fetch/dispatch/commit floor for 10 instructions),
load-stream unchanged 2,365.  Directed regression
mul_lane_b (program 101): boundary operands INT64_MIN x -1
and INT64_MAX x 2 across MUL/MULH/MULHSU/MULHU, MULW sign
extension, dependent chain, WAW pair, DIV/REM interleaved,
golden commit trace compared.  No LUT/Fmax claim: a second
64x64 multiplier (128-bit products for the H forms) is
exactly the area/timing cost Gowin place-and-route on the
Tang Mega 138K must judge, as with #39/#40.  If PnR says
the second multiplier does not fit the clock, the fallback
is MUL-only (low 64 bits) on lane B with H forms lane A.

## 42. Quad-core simulation top (23 Dec 2026)

Jeff: "do as much as possible on the fcpu quad core to get
it ready", without waiting for the Tang Mega board.
`rtl/quad/f64_quad_top.vhd` replicates f64_core x4
(HART_ID 0..3, hartid CSR) around one f64_soc, so the
inference accelerator and blitter (MMIO/PLIC/DMA/command
rings, c5868ab) are shared, per-hart msip/mtimecmp/PLIC
irq vectors drive all four harts, secondaries are held in
reset until boot_release, store-commit/DMA-write snoop
invalidates broadcast to peers (dirty lines exported as
flushes for the fabric), and MMIO is round-robin arbitrated
with a conflict counter (losers dropped; software
serialises MMIO in this slice).

Verified: TB_QUAD_TOP PASS checks=20 cycles=648
(tools/run_quad_tb.py): distinct hartids, private stacks,
mailbox + msip IPI release, turn-sequenced AMO counter = 4,
shared inference + blitter exact, MMIO conflicts = 0.
Single-core gate unchanged (harness self-test), coherence
C1 TB 1712 checks.  Golden model gains hart_id.

Honest limits: not finished MESI coherence (C1 directory
not wired into L1s; writer must CACHE clean before
signalling, see docs/QUAD-READINESS.md), cross-hart
atomics coherent only under the turn/mailbox protocol,
external RAM multiport combinational in simulation only,
no LenaOS SMP dispatch yet, no LUT/Fmax/fit claim -- 4x OOO
on Tang Mega 138K is unproven and probably too big;
1 OOO + 3 little is the fallback shape.  C2 (stalling
memory port + MESI L1s) is the next RTL slice.


## 43. C2 MESI coherence wired into L1s (23 Dec 2026)

Jeff: "can you fix coherence", then "continue with f64
after c2".  Core gains COHERENT generic (default false,
single-core gate unchanged), MESI D-tag state, blocking
BusRd/BusRdX/BusUpgr acquisition before fill/store-
upgrade/atomic, snoop share/invalidate with dirty flush
export (flush outputs were previously unassigned -- U in
simulation, now driven), reservation loss on invalidate,
MMIO stall request.  Quad top gains a direct-mapped
directory fabric (8192 entries, one transaction
serialised, ack+flush-land before grant, install-ack
ownership hold, speculative cancel on flush, halted-hart
snoop service), DMA as pseudo-hart, MMIO grant lock
(stall, never drop).  BSP shootdown generation-tagged,
c2-coherent default, TSO litmus checker
(tools/tso_litmus.py: MP forbids (1,0), SB allows (0,0),
SB+FENCE forbids it, LB forbids (1,1)).  SoC mtime
prescaled to reported 10 MHz from CLK_FREQ_HZ.

Verified: quad TB PASS checks=20 cycles=1192 with no
CACHE clean/invalidate/fence in handover (final clean is
TB readback inspection only), coherence C1 TB 1712,
golden 724, assembler 112, BSP cargo 16/16 both feature
modes, smp_boot_check 38, litmus 10.  Single-core harness
gate re-run recorded in the slice report.

Honest limits: serialising directory, no MSHRs, stale-
conservative sharer bits after clean eviction, external
RAM combinational simulation only, no LenaOS SMP dispatch
yet, no LUT/Fmax/fit claim.  Quad shape analysis in
docs/QUAD-SHAPE.md, decision Jeff's / Gowin's.
