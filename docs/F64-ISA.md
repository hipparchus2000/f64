# f00/64 ("f64") — Instruction Set Architecture, draft v0.1

*18 December 2026, updated 19 December. Implemented subset:
integer core, three-source ALU, S/U modes with trap/interrupt
dispatch, PMP, UART/SoC MMIO, the CSR file below, (Stage 4a)
scalar IEEE 754 binary32/binary64 FP (§7), (Stage 4b) 128-bit
SIMD with int8 dot product (§8), (Stage 5) paging/TLB (§10),
and LR/SC/AMO atomics (§12, DECISIONS #21), in the golden model
(`golden/f64_model.py`), assembler (`golden/f64_asm.py`) and the
out-of-order RTL (`rtl/`), all diffed against each other. Only
crypto remains specified-but-not-implemented and traps illegal.
Open questions are resolved or deferred in `docs/DECISIONS.md`
(smallest sensible reversible options, flagged for Jeff; scalar-FP
corners are #14, SIMD corners #15, atomics corners #21). Where this document and
the model disagree, that is a bug in one of them — the model is
the executable spec for the implemented subset.*

Jeff's direction (17–18 Dec 2026): bespoke ISA, 64-bit, out-of-order
speculative, FP + SIMD, supervisor/user, FPGA first, Rust via Cranelift
first then LLVM, end goal LenaOS ported to f00/64. This document is the
ISA that direction implies, shaped around LenaOS rather than around a
general-purpose market.

## 1. Design principles

1. **One machine, one OS, no legacy.** LenaOS is a single-address-space
   appliance OS: no classic processes, no syscall ABI inherited from
   Unix, curated sandboxed apps. The ISA therefore spends its complexity
   budget on what LenaOS actually does — browser/JS, TLS, office,
   quantised int8 inference, media — and refuses to spend it on
   compatibility with anything.
2. **Decode-simple beats code-dense.** Fixed 32-bit instructions
   (§4). RAM on the target boards is 32–256 MB; instruction-cache
   footprint is not the constraint, OOO decode/rename bandwidth and
   verification effort are.
3. **No condition flags.** f00 had C/Z in its USR. f64 drops them:
   compare-and-branch plus `SLT/SLTU` instead. Flags are a serialising
   rename bottleneck in an OOO core and a nuisance for a compiler
   backend; every modern clean-slate ISA (RISC-V, AArch64's better
   half, Alpha) reached the same conclusion. Carry for bignum/crypto
   is explicit: `SLTU` to materialise it, `ADDC` (§6.4) to consume it.
4. **Precise traps, deterministic semantics.** Every instruction either
   completes architecturally or traps with `sepc` pointing at it and no
   partial state change. Divide-by-zero, overflow, shift masking,
   misaligned access: all defined, none implementation-defined. The
   only non-deterministic architected state is the cycle/time counters
   (and they can be frozen with `sstatus.CFREEZE` for a deterministic
   mode — §11, DECISIONS #9).
5. **Privilege for sandboxing, not for processes.** Two modes, S and U
   (§9). S runs LenaOS itself; U runs sandboxed apps confined by PMP
   regions first and page tables later. No machine mode, no hypervisor
   mode, no delegation machinery: traps always go to S.
6. **Extensions are opcode space, not afterthoughts.** FP, SIMD,
   atomics and an optional crypto group have assigned major opcodes
   now, so the integer core built first never needs re-encoding.

### 1.1 Heritage from f00

| f00 (16-bit, 1999) | f64 | Why the change |
|---|---|---|
| 32 GPRs, R0 ordinary | 32 GPRs, **r0 = zero** | Compiler wants a zero register (compares, moves, discard); costs one register of 32 |
| Harvard, separate I/D spaces | Unified von Neumann, split I/D caches internally | LenaOS loads code, JIT-free but data-driven; one address space is what an OS expects. Harvard survives as microarchitecture |
| 16-bit instructions + immediate word | Fixed 32-bit | §4 |
| C/Z flags, jump-on-flag | Compare-and-branch, `SLT` | Principle 3 |
| 2-operand destructive ALU (`ADD Ra,Rb` → Rb) | 3-operand | OOO rename and compiler register allocation both want non-destructive forms |
| Supervisor/user, SR0–SR4, `SUPERSWAP` | S/U, CSR file, `sscratch` swap idiom | Same idea, grown up: named CSRs instead of five supervisor registers |
| MMU: 512-entry, 256-byte pages, supervisor bypass | PMP regions + optional 4 KiB page tables (§10) | Sandboxing granularity LenaOS wants; supervisor bypass retained as "paging off in S until enabled" |
| `SYSCALL` | `ECALL` | Same trap-to-supervisor idea, cause-coded |
| Single-bit shifts only | Barrel shifts, rotates | 64-bit code (hashing, TLS, JS) shifts by more than one |
| No FP, no SIMD, no atomics | FP64 + 128-bit SIMD + LR/SC/AMO | Inference, browser, media; atomics for locks even single-core (interrupt-safe) and future SMP |

What is deliberately kept: 32 registers, supervisor/user as the whole
privilege story, little-endian, load/store architecture, and the
attitude that the programmer's reference should fit in one document.

## 2. Architectural state

- **32 general-purpose registers** `r0`–`r31`, 64-bit. `r0` reads as
  zero; writes to it are discarded.
- **PC**, 64-bit, always 4-byte aligned (misaligned fetch traps).
- **32 vector/FP registers** `v0`–`v31`, 128-bit. Scalar FP lives in
  the low bits of a vector register (f64 in bits [63:0], f32 in
  [31:0] NaN-boxed, §7). One register file, one rename table for the
  FP/SIMD unit — the proposal's "decide at stage 3" decision, taken
  now: unified.
- **8 mask registers** `k0`–`k7`, 16 bits (one bit per byte lane).
  `k0` is hardwired all-ones, so "unmasked" is just mask field = 0.
- **Privilege mode**: S (supervisor) or U (user). Reset enters S.
- **CSR file** (§11): trap state, interrupt enables, page-table base,
  PMP, FP control/status, counters, feature discovery.
- **Memory**: byte-addressed, little-endian. 64-bit virtual addresses
  with 39-bit canonical form when paging is on (§10); 40-bit physical
  address space (1 TiB) — far beyond any board we will build, wide
  enough never to revisit.

No condition flags, no segment registers, no stack-pointer hardware
behaviour: `sp` is a convention (§3), interrupts do not push anything
(§9.3).

## 3. Register ABI (convention, for the Cranelift/LLVM backend)

| Reg | Name | Role | Saved by |
|---|---|---|---|
| r0 | `zero` | hardwired 0 | — |
| r1 | `ra` | return address | caller |
| r2 | `sp` | stack pointer, 16-byte aligned at call boundaries | callee |
| r3 | `gp` | global pointer (LenaOS static data) | — (never changed after boot) |
| r4 | `tp` | thread/app context pointer | — |
| r5–r7 | `t0`–`t2` | temporaries | caller |
| r8 | `fp`/`s0` | frame pointer | callee |
| r9 | `s1` | saved | callee |
| r10–r17 | `a0`–`a7` | arguments / return values (a0, a1) | caller |
| r18–r27 | `s2`–`s11` | saved | callee |
| r28–r31 | `t3`–`t6` | temporaries | caller |

The assembler implements exactly this table. Temporaries are split
(r5–r7 and r28–r31) in the RISC-V-flavoured arrangement, on the
grounds that whoever writes the Cranelift backend will find familiar
landmarks cheaper than contiguous numbering.

Vector ABI (provisional, kept — DECISIONS #1; confirm at Cranelift
backend time): `v0`–`v7` caller-saved temporaries,
`v8`–`v15` argument/return, `v16`–`v23` callee-saved, `v24`–`v31`
caller-saved. Scalar FP arguments pass in `v8`–`v15` low halves.
Mask registers are all caller-saved. This is a backend decision, not
an ISA one; recorded here so it is made once.

## 4. Instruction encoding

**Fixed 32-bit parcels.** Every instruction is one 32-bit word,
4-byte aligned, fetched little-endian. No 16-bit compressed subset.

Justification, honestly weighed:

- *For fixed 32-bit:* fetch is trivially "N words per cycle" for a
  2-wide OOO front end; branch targets are word-aligned; decode is a
  flat opcode tree; the golden model, assembler, Cranelift backend and
  VHDL decoder all stay simple; no instruction ever straddles a cache
  line in a way that needs parcel reassembly.
- *Against:* code size. A compressed subset (RISC-V RVC style) saves
  roughly 25–30% of text size. On a 256 MB Arty board running LenaOS,
  text size is not a constraint; on a hypothetical small-SRAM ASIC it
  might be. If that day comes, opcode space is reserved: major
  opcodes with the top bit pattern reserved in §5 can become a
  16-bit parcel escape without breaking existing encodings — but
  that is a deliberate future decision, not a day-one feature.
  *(DECISIONS #2: reserve the escape, build none.)*
- f00's variable length (16-bit + optional immediate word) was right
  for 64 KB Harvard spaces. It would be wrong here: the immediate
  word is exactly what fixed 32-bit encoding absorbs.

### 4.1 Formats

Register specifiers sit in the **same bit positions in every format
that has them** — `rd` [24:20], `rs1` [19:15], `rs2` [14:10] — so an
OOO rename stage can read sources before full decode, and the VHDL
decoder is a shallow tree. Immediates overlap the fields they displace,
as in RISC-V; that overlap is the standard price and worth paying.

```
R:  op[31:25] rd[24:20]  rs1[19:15] rs2[14:10] funct[9:0]
I:  op[31:25] rd[24:20]  rs1[19:15] imm15[14:0]            (signed)
S:  op[31:25] rs2[24:20] rs1[19:15] imm15[14:0]            (store data in rd slot)
B:  op[31:25] imm[14:10] rs1[19:15] rs2[14:10] imm[9:0]    offset = sext(imm15)<<2
U:  op[31:25] rd[24:20]  imm20[19:0]
J:  op[31:25] rd[24:20]  imm20[19:0]                       offset = sext(imm20)<<2
R3: op[31:25] rd[24:20]  rs1[19:15] rs2[14:10] rs3[9:5] funct[4:0]
V:  op[31:25] vd[24:20]  vs1[19:15] vs2[14:10] funct[9:3] mask[2:0]
```

- **imm15** (I/S): signed, −16384…16383. Load/store offsets and ALU
  immediates share it — one sign-extension path in hardware. Wider
  than RISC-V's imm12 because we have the bits: struct offsets and
  stack frames in LenaOS rarely need a second instruction to reach.
- **Branch offset**: imm15 << 2 → ±64 KiB. Enough for any function;
  longer conditional branches invert the condition over a `JAL`.
- **JAL offset**: imm20 << 2 → ±2 MiB. Far calls go through
  `AUIPC`+`JALR` (assembler `call` pseudo-instruction).
- **LUI**: `rd = sext32(imm20 << 12)`. **AUIPC**:
  `rd = pc + sext32(imm20 << 12)`. **LI20**: `rd = sext(imm20)` — a
  f64 extra with no RISC-V equivalent, because 20-bit signed constants
  (masks, sizes, small addresses on FPGA boards) are common and
  otherwise cost two instructions.
- Reserved fields must be zero; non-zero reserved bits trap as
  illegal. This keeps future extensions honest: old code never
  accidentally depends on ignored bits. (The golden model enforces
  this for unary ALU ops and shift-immediates.)
- The **all-zero word is illegal**, not a NOP. Fetching uninitialised
  memory traps immediately instead of sliding through zeros. `NOP` is
  `ADDI r0, r0, 0` = `0x02000000`.

## 5. Major opcode map

7-bit major opcode [31:25]. Grouped so the top bits decode the class.

| Opcode | Mnemonic group | Format | Status |
|---|---|---|---|
| 0x00 | ALU_R (funct-selected, §6.1) | R | **implemented** |
| 0x01–0x10 | ALU immediate, LUI/AUIPC/LI20, W-shifts | I/U | **implemented** |
| 0x11 | ALU_R3 (ADDC/SUBB/MADD) | R3 | **implemented** |
| 0x12–0x17 | reserved (ALU extension) | — | illegal |
| 0x18–0x1E | loads LB…LWU | I | **implemented** |
| 0x1F | PREFETCH (hint) | I | implemented as NOP |
| 0x20–0x23 | stores SB…SD | S | **implemented** |
| 0x24–0x27 | reserved (paired/vector-adjacent LS) | — | illegal |
| 0x28–0x2D | branches BEQ…BGEU | B | **implemented** |
| 0x2E / 0x2F | JAL / JALR | J / I | **implemented** |
| 0x30–0x33 | FLW/FLD/FSW/FSD | I/S | **implemented** (Stage 4a) |
| 0x34 / 0x35 / 0x36 | FP_R / FP_R3 (FMA) / FP_MV (convert/move) | R/R3/R | **implemented** (Stage 4a) |
| 0x37 | reserved | — | illegal |
| 0x38 / 0x39 | VLD / VST (128-bit, masked) | V | **implemented** (Stage 4b) |
| 0x3A / 0x3B | V_R / V_R2 (SIMD arithmetic) | V | **implemented** (Stage 4b) |
| 0x3C / 0x3D | V_BCAST / V_I (broadcast, immediate, mask logic) | V | **implemented** (Stage 4b) |
| 0x3E–0x3F | reserved | — | illegal |
| 0x40 | SYSTEM (ECALL/EBREAK/WFI/ERET/fences) | I | **implemented*** |
| 0x41–0x46 | CSRRW/CSRRS/CSRRC + immediate forms | I | **implemented** |
| 0x47 | CACHE (clean/invalidate by address) | I | implemented as NOP |
| 0x48 / 0x49 / 0x4A | LR / SC / AMO | R | **implemented** (DECISIONS #21) |
| 0x50 | XCRYPTO (optional extension) | R | specified, Stage 4+ (traps illegal) |
| all else | reserved | — | illegal |

\* ECALL/EBREAK trap precisely and, in the model with
`dispatch_traps=True`, vector to `stvec`; ERET returns per §9.2 (illegal
in U); WFI (S only)/FENCE/FENCE.I/SFENCE.VMA are model NOPs.

## 6. Integer instruction set

### 6.1 Register ALU (opcode 0x00, funct[9:0])

`ADD SUB AND OR XOR SLL SRL SRA SLT SLTU` — the obvious core.
Shift amount is `rs2[5:0]` (masked, never traps).
`MUL MULH MULHSU MULHU DIV DIVU REM REMU` — full multiply/divide.
Division truncates toward zero; **divide-by-zero yields quotient
all-ones, remainder = dividend; INT_MIN/−1 yields INT_MIN, remainder
0**. No traps, ever — deterministic and compiler-friendly, exactly as
RISC-V settled it.
`ROL ROR` — rotates (TLS, hashing; f00 had 1-bit rotates, these are
the grown-up version). `CLZ CTZ POPCNT` — bit tricks (allocators, JS,
crypto). `MIN MAX MINU MAXU` — branchless clamping (media, inference
requantisation). `REV8` — byte reverse (network order, TLS records).
Unary ops (`CLZ CTZ POPCNT REV8 SEXT_B SEXT_H SEXT_W`) require
rs2 field = 0.

**32-bit "W" ops** — `ADDW SUBW SLLW SRLW SRAW MULW DIVW DIVUW REMW
REMUW`, plus immediate `ADDIW SLLIW SRLIW SRAIW`: operate on the low
32 bits, sign-extend the result. These exist for LenaOS's JavaScript
engine (int32 semantics everywhere) and for C/Rust `i32` code that
would otherwise pay a sign-extension after every operation. This is a
LenaOS-shaped choice a general-purpose ISA might skip; we keep it.

Funct assignments are in `f64_model.py:FUNCT_ALU` (0–40 used,
41–1023 reserved) and are frozen once RTL starts.

### 6.2 Immediate ALU (opcodes 0x01–0x10)

`ADDI ANDI ORI XORI SLTI SLTIU` with sign-extended imm15 (note:
`ANDI/ORI/XORI` sign-extend too — one immediate path; `LI20`+shifts
build wide masks). `SLLI SRLI SRAI` with 6-bit shift amount in
imm15[5:0], upper bits zero. `LUI AUIPC LI20` as §4.1. There is no
`SUBI` (use `ADDI` with negated immediate) and no move instruction
(`ADDI rd, rs, 0`; assembler `mv`).

Constant building, for the backend author: ≤15-bit signed → `ADDI`;
≤20-bit signed → `LI20`; 32-bit → `LUI`+`ADDIW` (assembler `li`
handles the unsigned-bit-31 case with a shift pair); 64-bit →
chunked `LI20/SLLI/ORI` or a literal pool via `AUIPC`+`LD`. The
assembler's `li` pseudo-instruction implements all of these and is
round-trip tested.

### 6.3 Loads and stores

`LB LH LW LD` sign-extending, `LBU LHU LWU` zero-extending;
`SB SH SW SD`. Address = `rs1 + sext(imm15)`. **Natural alignment is
required**: misaligned accesses trap precisely (cause 4/6, `stval` =
faulting address) and the S-mode handler may emulate or kill the app.
Rationale: unaligned handling in an OOO LSQ is real complexity
(split accesses, replay), LenaOS's Rust code is naturally aligned
anyway, and the trap path keeps correctness for the odd packed
network buffer. *(DECISIONS #3: trap-and-emulate; revisit if profiling
LenaOS on the model shows emulation hot spots.)*

`PREFETCH offset(rs1)` — hint, type in rd field (0 = read, 1 = write,
2 = instruction). Never traps, even for bad addresses; may be ignored
by any implementation. For the browser/inference working sets.

### 6.4 Three-source ALU (opcode 0x11, implemented)

R3 format, funct[4:0]: `ADDC rd, rs1, rs2, rs3` (rd = rs1 + rs2 +
rs3[0]), `SUBB` (rd = rs1 − rs2 − rs3[0]), `MADD` (rd = rs1×rs2 +
rs3, low 64). Carry chains for TLS bignum (RSA/ECDSA field
arithmetic) without resurrecting a flags register; `MADD` helps
scalar inference and hashing. Carry-out is materialised with `SLTU`
as usual. Cheap in hardware (the FMA datapath already has three
inputs). Implemented in the Stage 1 golden model and assembler
(`addc`/`subb`/`madd rd, rs1, rs2, rs3`).

### 6.5 Control flow

`BEQ BNE BLT BGE BLTU BGEU rs1, rs2, offset` — compare-and-branch,
no flags. `JAL rd, offset` (±2 MiB), `JALR rd, offset(rs1)` (any
64-bit target; **no low-bit clearing** — a misaligned target traps on
fetch, catching bugs instead of silently fixing them). Return is
`JALR r0, 0(ra)` (assembler `ret`). No branch delay slots, ever:
speculation + delay slots is a marriage nobody should arrange.

For the OOO core these are the prediction points: BTB + gshare +
return-address stack per the proposal. The ISA's contribution is
that branch targets are word-aligned and the branch offset is
decodable from fixed bit positions.

## 7. Scalar floating point (implemented, Stage 4a)

IEEE 754 binary32 and binary64, in the low half of `v` registers.
f32 values are NaN-boxed (upper 32 bits all-ones) so a stray f64
read of an f32 register produces a NaN, not garbage — the RISC-V
trick, adopted because it works.

- Loads/stores: `FLW FLD FSW FSD`, same addressing as integer.
- `FP_R` (0x34): funct[9:7] = format (0 = f32, 1 = f64, else
  illegal), funct[6:4] = rounding mode (0 RNE, 1 RTZ, 2 RDN,
  3 RUP, 4 RMM, 7 = dynamic from `fcsr`; 5/6 illegal),
  funct[3:0] = operation in this order: FADD FSUB FMUL FDIV FSQRT
  FMIN FMAX FEQ FLT FLE FSGNJ FSGNJN FSGNJX (13–15 illegal).
  Comparisons write a GPR (0/1); FSQRT's rs2 field must be 0.
- `FP_R3` (0x35): fused multiply-add family FMADD/FMSUB/FNMADD/
  FNMSUB, funct[4] = format, funct[3:2] = variant in that order,
  funct[1:0] must be 0, always dynamic rounding (the encoding has
  no room for a rounding field, and FMA with static rounding is
  vanishingly rare in LenaOS code).
- `FP_MV` (0x36): conversions and moves — FCVT between f32/f64,
  FCVT to/from i32/u32/i64/u64 (**saturating** on overflow/NaN, the
  JS `ToInt32`-adjacent behaviour LenaOS wants; exact JS semantics
  are a library matter, saturation is the right primitive; NaN
  converts to the destination maximum, W/WU results sign-extend
  from bit 31), FMV.X.D / FMV.D.X / FMV.X.W / FMV.W.X bit moves
  (FMV.X.W sign-extends), FCLASS (RISC-V mask bit order).
  Encoding: funct[9:7] = rounding mode, funct[6:0] = operation
  (table in DECISIONS #14), rs2 field must be 0.
- `fcsr`: exception flags NV/DZ/OF/UF/NX at bits [4]/[3]/[2]/[1]/[0],
  rounding mode [7:5] (RNE default; RTZ/RDN/RUP/RMM available),
  FTZ bit [8]. NaN results are the canonical positive quiet NaN;
  underflow is tininess-after-rounding. Semantics corners are
  DECISIONS #14.
- **Subnormals**: full IEEE support is the ISA requirement.
  Flush-to-zero is available only as the explicit `fcsr.FTZ` opt-in,
  default off, so results are reproducible across implementations.
  An FPGA implementation that finds subnormal FMA too expensive may
  trap-and-emulate in S mode provided the architectural result is
  identical — determinism is the requirement, not the mechanism.
  *(DECISIONS #4: IEEE semantics, trap-and-emulate allowed, FTZ opt-in.)*
- FP instructions trap as illegal if `sstatus.FS` = 0 (the reset
  state), letting LenaOS lazy-save FP state per app (or detect FP
  use in sandboxed apps that should not have it); `fcsr` CSR access
  traps likewise. Any nonzero FS enables FP, and a committed FP
  instruction sets FS = 3 (Dirty). Same for vector with
  `sstatus.VS` (§8, DECISIONS #15).

## 8. SIMD — 128-bit vectors (implemented, Stage 4b)

32 × 128-bit registers (§2), 8 mask registers, `k0` = all-ones.
128-bit is the FPGA-sweet width: one DSP-friendly datapath, 16 int8
lanes, and the encoding reserves room to widen to 256-bit later by
reinterpreting register pairs — **but** that widening is not free
(rename file, load/store width, mask width all change), so treat
128-bit as the commitment and 256-bit as a new-ISA-revision question.
*(DECISIONS #5.)*

Element types: i8/i16/i32/i64, f32/f64. (bf16/f16 for inference are
conceivable later via reserved width codes; not specified now.)

### 8.1 Encoding

V format: `op vd vs1 vs2 funct[9:3] mask[2:0]`, where
funct[9:7] = element width code (0=i8, 1=i16, 2=i32, 3=i64, 4=f32,
5=f64, 6–7 reserved) and funct[6:3] = operation. The mask field
names the governing `k` register; inactive lanes are
**undisturbed** (keep old `vd` value) — deterministic, and what a
compiler expects. (Zeroing variants were considered and dropped:
one behaviour, no mode bit.)

`V_R` (0x3A) operations, funct[6:3] in this order: VADD VSUB VMUL
VMIN VMAX VAND VOR VXOR VSLL VSRL VSRA VCMP_EQ VCMP_LT VSHUFFLE
VDOT VFMA. Integer lanes wrap; VMIN/VMAX are signed; shifts are
integer-only with the amount masked to the lane width; FP widths
(VADD/VSUB/VMUL/VMIN/VMAX/VCMP/VFMA at f32/f64) are scalar-FP
semantics per lane, dynamic rounding, flags OR-accumulated over
active lanes (masked-off lanes raise none). VFMA accumulates into
`vd` (vd = vs1×vs2 + vd), as VDOT does.
`V_R2` (0x3B), funct[6:3]: VADD_SAT=0, VSUB_SAT=1 (signed
saturating), VMUL_WIDE=2 (low half widens: i8×8→i16×8,
i16×4→i32×4), VQMOVN=3 (i32×4→i8 in bytes 0–3, per-lane
rounding shift from vs2, clamp — the requantisation primitive),
VDOT_U8S8=4 (below), VABS=5, VNOT=6, VINTERLEAVE=7 (low halves),
VDEINTERLEAVE=8 (even→low half, odd→high); 9–15 reserved.
Unary ops require vs2 = 0.
`VLD/VST` (0x38/0x39): 128-bit load/store, imm12[14:3] mask[2:0],
byte offset = sext(imm12) << 4, 16-byte alignment required
(misaligned traps when any lane is active). Masked-off byte
lanes are undisturbed (load) / unwritten (store) and do not
fault; a mask=0 access never faults. No vector MMIO: active
lanes outside RAM access-fault. Strided/gather loads are **not**
specified: they are LSQ-expensive and LenaOS's inference/media
kernels are dense. *(DECISIONS #6: none.)*
`V_BCAST` (0x3C): broadcast GPR low bits / FP scalar low bits /
vector element (index in vs2[3:0], masked to the lane count) to
all lanes, funct[6:3] = 0/1/2. `V_I` (0x3D): imm5 in the vs2
field; VSPLAT (sign-extended imm5, integer widths) and
shift-by-immediate, funct[6:3] = 0–3.

Comparisons write a mask register: `VCMP_EQ kd, vs1, vs2` encodes
`kd` in vd[2:0] (vd[4:3] must be zero), one bit per element lane in
the low bits of `k`, inactive lanes and bits above the lane count
written 0 (the one exception to undisturbed — DECISIONS #15).
Mask logic (KAND/KOR/KXOR/KNOT) and mask↔GPR moves
(KMOV.K.X/KMOV.X.K) live in `V_I` funct space (8–13). Every
vector instruction traps illegal while `sstatus.VS = 0` and marks
VS Dirty at commit; FP-width vector arithmetic also requires
`FS ≠ 0` and marks FS Dirty (it touches `fcsr`).

### 8.2 The inference instruction: VDOT

The single most LenaOS-shaped instruction in the ISA:

```
VDOT.S8   vd, vs1, vs2    ; vd.i32[i] += sum over j in 0..3 of
                          ;   sext8(vs1.byte[4i+j]) * sext8(vs2.byte[4i+j])
VDOT.U8S8 vd, vs1, vs2    ; activations unsigned, weights signed
```

16 int8 multiply-accumulates per instruction into 4 int32 lanes.
At a modest 50 MHz FPGA clock issuing one per cycle that is
~800 MMAC/s — a small quantised model demonstrating on Jeff's own
silicon-in-FPGA, per the proposal's arithmetic. Accumulation is
exact (int32 cannot overflow from one VDOT; software bounds the
accumulation length, as every quantised kernel already does).
Companion primitives: `VQMOVN` for requantise-and-clamp back to
int8, `VADD_SAT` for activation clamping, `VSHUFFLE` (byte permute
by index vector) for layout transforms and media.

### 8.3 Media and general SIMD

Saturating adds, shuffles, widening multiplies and compares cover
the WebM/Opus/image paths. FP SIMD (VFMA f32×4, f64×2) shares the
scalar FP pipeline per the proposal. No transcendental instructions:
libm in software, as everywhere sane.

## 9. Privilege, traps and interrupts

### 9.1 Modes

Two modes: **S** (supervisor — LenaOS kernel, boot firmware) and
**U** (user — sandboxed apps). Reset enters S with interrupts off,
paging off, PMP off, all GPRs zero, **PC = `0x20000000` (boot-ROM
reset vector, Stage 6f DECISIONS #26; RAM-loaded simulation tests
may override the reset PC), RAM at 0, UART data at `0x10000000`** (store = TX
byte, load = RX byte consumed, 0 if none) and **UART status at
`0x10000008`** (bit0 RX-ready, bit1 TX-ready = 1; read-only) — the
Stage 1 boot map (DECISIONS #10). Stage 6a (DECISIONS #17, flagged
for Jeff, simulation slice) adds the SoC map: timer/RTC
(`mtime`/`mtime_freq`/`msip[0..3]`/`mtimecmp[0..3]`) at
`0x10001000`, GPIO (out/oe/in/irq mask+status/set/clear) at
`0x10002000`, a PLIC-like external interrupt controller
(priorities, pending, four contexts shaped with claim/complete,
hart/context 0 wired; source 1 = UART RX, 2 = GPIO, 3 = SD
ready) at `0x10003000`, and the boot ROM at `0x20000000`
(moved from `0x0F000000` in #24; real image Stage 6f #26: reset
vector at its base, header v2 at +0x08 — magic/version/RAM
size/entry/SD image-load info — loads read the image, stores
fault, fetch allowed; it loads a kernel from the SD image at
fixed LBA 64, see DECISIONS #26). Stage 6b
(DECISIONS #19, flagged for Jeff) adds an SD-over-SPI controller
at `0x10005000`: write-only control (INIT/READ/WRITE commands),
status (BUSY/DONE/ERROR, write-1-to-clear), LBA, IRQ enable,
capacity, clock divider, and a 512-byte sector buffer window at
+0x200; commands complete asynchronously (poll, IRQ via PLIC
source 3, or WFI). Registers are
8-byte slots accessed exactly at their base (size 1/2/4/8),
except the SD buffer window (aligned accesses anywhere inside);
loads return low bytes, stores merge low bytes; read-only
registers fault on store, write-only on load, undefined offsets
access-fault. Aligned accesses only. Stage 6d (DECISIONS #24,
flagged for Jeff) sizes RAM at **256 MiB DDR-class at 0**
(`[0, 0x10000000)`) and adds a read-only DDR discovery stub at
`0x10007000` (status init-done/version, size, RAM base; boot-ROM
header `+0x48` repeats the size) — smaller boards/sims report
their configured size there. Real DDR training is boot-ROM/board
work; no latency model yet. There is no machine
mode: firmware is S-mode code, and the boot ROM is just the first
S-mode code. This is the f00 supervisor/user split kept deliberately
simple — LenaOS has exactly two trust levels, so the hardware has
exactly two.

In U mode: CSR access to `s*` CSRs traps illegal; `ECALL` traps to S;
PMP/page-table permissions apply; WFI traps. In S mode everything is
accessible. `sstatus.FS/VS` gate FP/vector in both modes (§7).

### 9.2 Traps

All traps are precise and go to S mode:

1. `sepc` ← faulting/next instruction PC, `scause` ← cause,
   `stval` ← faulting address or instruction bits,
   `sstatus.SPP` ← 1 iff the previous mode was U (0 for S — note the
   opposite polarity to RISC-V, fixed by the Stage 1 contract),
   `sstatus.SPIE` ← `sstatus.SIE`, `sstatus.SIE` ← 0, mode ← S.
2. PC ← `stvec` base (direct mode) or base + 4×cause (vectored
   mode, `stvec[1:0] = 1`; for interrupts the index is the interrupt
   number).
3. `ERET` (S only; illegal in U) returns: PC ← `sepc`, mode ← U iff
   `SPP` = 1 else S, `SIE` ← `SPIE`, `SPIE` ← 1.

In the golden model dispatch is opt-in (`F64(dispatch_traps=True)`);
by default traps raise to the caller, preserving the original
self-tests. With dispatch on and `stvec = 0`, EBREAK still
halts/raises.

| Cause | Meaning | Cause | Meaning |
|---|---|---|---|
| 0 | misaligned fetch | 8 | ECALL from U |
| 1 | fetch access fault | 9 | ECALL from S |
| 2 | illegal instruction | 12 | fetch page fault |
| 3 | breakpoint (EBREAK) | 13 | load page fault |
| 4 | misaligned load | 15 | store page fault |
| 5 | load access fault | | |
| 6 | misaligned store | interrupt 1 | supervisor software |
| 7 | store access fault | interrupt 5 | supervisor timer |
| | | interrupt 9 | supervisor external |

(Interrupt causes set `scause[63]`.) Cause numbering echoes RISC-V
supervisor causes on purpose — familiar landmarks for whoever writes
the trap handler and backend, without claiming compatibility.

**No hardware stacking.** Unlike f00 (PC pushed to SR1's stack), f64
saves nothing to memory on trap entry. The handler's first act is
the `sscratch` swap: `CSRRW sp, sscratch, sp` exchanges the app stack
pointer for the kernel stack pointer, then software saves what it
needs. This is the clean, re-entrant, OOO-friendly model; hardware
pushes are a precise-exception and speculation hazard.

### 9.3 Interrupts

Three sources, all delivered to S, precise at instruction boundary
when `sstatus.SIE` and `sie & sip` (model: dispatch must be enabled):
**timer** (`time` counter ≥ `stimecmp` CSR, or SoC `mtime` ≥
`mtimecmp[0]`; both compares reset to 2⁶⁴−1 so neither can fire
before software arms it — the LenaOS scheduler tick and the
appliance's wake-up), **external** (PLIC-like SoC controller,
claim/complete via MMIO, DECISIONS #17; UART RX, GPIO and SD
ready sources in the Stage 6a/6b slices, Ethernet later), **software** (SoC
`msip[0]`, the future SMP IPI; single-core it is a self-interrupt
mechanism). Enables in `sie`, pending in `sip`, global gate
`sstatus.SIE`. Priority when several are pending: external > timer >
software. In `sip` only the SS bit is software-writable; hardware
pending is ORed in on read. `WFI` (S only) idles the core until an enabled interrupt
is pending — the appliance spends most of its life here, so WFI
must genuinely clock-gate on FPGA, not spin.

MMIO loads are never speculative and never cached (SoC address-map
attribute); the OOO core must treat the MMIO region as
non-speculative. This is an ISA-visible guarantee LenaOS drivers
rely on.

## 10. Memory protection and translation

Two mechanisms, staged as the proposal recommends — PMP first so
first boot is not blocked on an MMU, page tables when sandboxing
granularity demands it:

**PMP (stage 1, implemented in the model).** 8 regions.
`pmpaddr0–7` hold `addr >> 2`; `pmpcfg0` bytes hold R/W/X,
mode[4:3] (0 OFF, 1 TOR, 3 NAPOT; 2 reserved, no match), and a lock
bit. First matching region decides: U-mode accesses are always
checked, in S mode only a locked region can deny; no match faults in
U and is allowed in S. Fetch needs X, load R, store W; fault causes
1/5/7; checks apply to RAM and MMIO; locked cfg/addr writes are
ignored. Eight regions is enough
to fence a sandboxed app into its folder's memory, the framebuffer,
and nothing else — the LenaOS app model in hardware.

**Paging (stage 2).** Enabled by `ptbr` mode bit. 39-bit virtual
addresses (canonical: bits [63:39] must equal bit 38, else page
fault), 40-bit physical. Three-level page tables, 4 KiB pages,
2 MiB and 1 GiB superpages. 64-bit PTE:

```
[63:54] RSW (software)   [53:10] PPN   [9:8] reserved-zero
[7] D  [6] A  [5] G  [4] U  [3] X  [2] W  [1] R  [0] V
```

`ptbr` = {mode[63], ASID[59:44], root PPN[43:0]}. Split I/D TLBs
(microarchitecture; 16–32 entries each per proposal), hardware
page-table walker *or* software refill via page-fault trap — the
ISA permits either provided results match; the walker is the
expected implementation, refill is the bring-up shortcut.
`SFENCE.VMA` (no operands: flush all TLB entries — simple, and
LenaOS flushes rarely) orders translation changes. `sstatus.SUM`
lets S access U pages (copying app buffers); `sstatus.MXR` makes
readable pages executable-readable for the loader. A/D bits are
**not** hardware-updated: an access through a PTE with A (or D, for a
store) clear faults to the OS, which sets the bit and retries
*(DECISIONS #7: fault-to-OS, flipped from the earlier draft)*.

Execute permission is enforced on fetch; W^X is a LenaOS policy the
hardware can express but does not mandate. Instruction/data cache
coherence is **not** automatic: after loading code, software issues
`CACHE clean` over the range then `FENCE.I`. DMA coherence likewise:
`CACHE clean/invalidate` by address around SD/Ethernet/framebuffer
transfers. Software-managed, documented in the BSP — the proposal's
"keep it simple" choice, made architectural so nobody assumes
otherwise.

## 11. CSRs and system instructions

`CSRRW/CSRRS/CSRRC rd, csr, rs1` and immediate forms
`CSRRWI/CSRRSI/CSRRCI rd, csr, imm5`. `CSRRS/CSRRC` with rs1 = r0
(or imm5 = 0) do not write — the read-only idiom. Writing a
read-only or unknown CSR traps illegal. CSR number in imm15;
numbering echoes RISC-V supervisor space deliberately.

| CSR | No. | Purpose |
|---|---|---|
| `fcsr` | 0x003 | FP flags/rounding/FTZ (§7); U-accessible |
| `sstatus` | 0x100 | SIE[0], SPIE[1], SPP[2] (1 = previous U), SUM[3], MXR[4], FS[6:5], VS[8:7], CFREEZE[9] |
| `sie` / `sip` | 0x104 / 0x144 | interrupt enable / pending (SS/ST/SE bits) |
| `stvec` | 0x105 | trap vector base + direct/vectored mode |
| `sscratch` | 0x140 | handler stack swap (§9.2) |
| `sepc` / `scause` / `stval` | 0x141–0x143 | trap state |
| `stimecmp` | 0x14D | timer compare |
| `ptbr` | 0x180 | page-table base/ASID/mode (§10) |
| `pmpcfg0` | 0x3A0 | PMP config bytes |
| `pmpaddr0–7` | 0x3B0–0x3B7 | PMP region addresses |
| `cycle` / `time` / `instret` | 0xC00–0xC02 | counters, read-only, U-readable |
| `perf_rob_full` / `perf_iq_full` / `perf_lsq_full` | 0xC03–0xC05 | dispatch-stall cycles by first blocking structure, read-only, U-readable |
| `perf_icache_miss` / `perf_dcache_miss` | 0xC06–0xC07 | cache miss events, read-only, U-readable |
| `perf_mispredict` / `perf_fetch_bubble` / `perf_slow_busy` | 0xC08–0xC0A | mispredict events / fetch-bubble cycles / slow-unit busy cycles, read-only, U-readable |
| `hartid` | 0xF14 | core id (0 until SMP) |
| `sarch` | 0xF15 | feature discovery, read-only: bit0 FP, bit1 SIMD, bit2 atomics, bit3 crypto, bit4 paging, bits[15:8] VLEN bytes (value 0x1017) |

System instructions (opcode 0x40, funct in imm15): `ECALL` (0),
`EBREAK` (1), `WFI` (2), `ERET` (3), `FENCE` (4), `FENCE.I` (5),
`SFENCE.VMA` (6). `CACHE` (0x47): imm15 selects clean (0) /
invalidate (1) / clean+invalidate (2) by address in rs1. `CACHE`
is PMP-checked like a store (DECISIONS #12): U mode may only
maintain lines inside its PMP regions; violation traps store
access fault (cause 7), `stval` = address. Other selectors are
NOPs.

The golden model implements this CSR file (including
`stimecmp`, `pmpcfg0`/`pmpaddr0–7` and read-only `sarch` = 0x1017),
read-only/unknown-CSR traps, U-mode CSR rules (`s*`/privileged CSRs
trap illegal in U; `fcsr`/`cycle`/`time`/`instret`/`perf_*`/`hartid`/`sarch`
are U-readable), mode switching, ERET, interrupt delivery, PMP
and paging/TLB. `sstatus.CFREEZE`
(bit 9) freezes `cycle`/`time` for deterministic runs (DECISIONS #9);
`instret` still counts. The `perf_*` counters (DECISIONS #38)
are 64-bit, wrap silently, reset to zero and are not frozen by
CFREEZE; dispatch-stall counters count cycles where dispatch
made no progress and the named structure was the first blocker
(ROB, then IQ, then LSQ), a fetch bubble is a cycle fetch
produced nothing while the fetch queue had room and fetch was
not stopped (I-cache miss / page walk), and slow-busy counts
cycles the shared multi-cycle unit was occupied. They are
microarchitectural: the golden model and emulator read them as
zero, and values must not be compared across implementations.

## 12. Atomics and memory model

**Atomics (implemented 19 Dec 2026, DECISIONS #21).**
`LR.W/LR.D rd, (rs1)`, `SC.W/SC.D rd, rs2, (rs1)` (rd = 0 on
success, 1 on failure), and
`AMO{ADD,SWAP,XOR,AND,OR,MIN,MAX,MINU,MAXU}.{W,D} rd, rs2, (rs1)`.
R format, funct[9:7] = size (2 = .W, 3 = .D, log2 bytes; other
codes illegal), funct[6] = acquire, funct[5] = release,
funct[4:0] = operation (AMO ADD 0, SWAP 1, XOR 2, AND 3, OR 4,
MIN 5, MAX 6, MINU 7, MAXU 8; LR/SC operation and the LR rs2
field must be zero). No offset field — the compiler materialises
the address, which it was going to do anyway for a lock. `.W`
sign-extends the old word into rd and stores only the low 4
bytes. Reservation granule is the 32-byte cache line (physical);
it is lost on any committed store or AMO to that line, any SC
attempt, CACHE invalidate/flush of the line, trap/interrupt
entry, and ERET — deterministically, with no spurious SC
failure, so a bounded retry loop always makes progress
(forward-progress guarantee, stated because lock code depends
on it). Misaligned atomics trap deterministically (LR cause 4,
SC/AMO cause 6); paging/PMP checks are read for LR, write for
SC, read-then-write for AMO; atomics are RAM-only, MMIO
access-faults with no side effect. Needed even single-core:
interrupt-safe locks and LenaOS's lock-free queues; essential
the day a second core appears.

**Memory model: TSO.** Stores are not reordered with stores, loads
not with loads, loads may pass earlier stores to different addresses
(store-buffer forwarding), everything else is program order.
`FENCE` is a full barrier. AMO/LR/SC with acquire/release bits
order as marked; plain AMOs are sequentially consistent. Why TSO
rather than a weak model: LenaOS was written against x86_64 (TSO)
and ARM64; TSO is the model its lock-free code already assumes, it
is far easier to reason about and to verify in an OOO LSQ, and the
performance cost versus weak ordering at FPGA scale is noise.
Deterministic single-core behaviour falls out naturally.

## 13. Optional crypto extension (XCRYPTO, opcode 0x50)

Specified as *optional*: an implementation may omit it, `sarch`
advertises it, and LenaOS must run without it. Funct-selected R
format: `CRC32C` (storage/network checksums), `CLMUL/CLMULH`
(carry-less multiply — AES-GCM GHASH), `AESENC/AESDEC/AESKEY`
(single-round AES, T-table-free and constant-time), `SHA256MSG/
SHA256SUM` helpers. Justification: TLS is LenaOS's hot path after
the browser, and table-based crypto on a speculative OOO core is a
side-channel invitation; these instructions are specified
**constant-time** (data-independent latency) as an architectural
requirement, not an implementation hope. Whether the FPGA build
includes them is a LUT-budget call *(DECISIONS #8: CRC32C + CLMUL
first when LUTs allow, AES/SHA after; none in Stage 1 — crypto traps
illegal and the assembler rejects the mnemonics)*.

Similarly JS-shaped, already in the core: W-ops (§6.1), saturating
FP→int conversion (§7), `CLZ` for `Math.clz32`, FMA for `Math.fma`-
adjacent code. No tagged-pointer or GC instructions: LenaOS's JS
engine does not need hardware help badly enough to freeze an
encoding around its current internals.

## 14. What is implemented where (honest status)

| Piece | This doc | Golden model | Assembler |
|---|---|---|---|
| Integer ALU/imm/load/store/branch/jump | specified | **implemented** | **implemented** |
| ALU_R3 (ADDC/SUBB/MADD) | specified | **implemented** | **implemented** |
| ECALL/EBREAK/ERET, S/U modes, trap + interrupt dispatch | specified | **implemented** (dispatch opt-in) | implemented |
| CSR file (incl. stimecmp, PMP CSRs, sarch=0x1017) | specified | **implemented** | implemented |
| PMP (8 regions, TOR/NAPOT, lock) | specified | **implemented** | n/a (CSR writes) |
| UART MMIO (0x10000000/0x10000008) | specified (Stage 1 map) | **implemented** | predefined symbols |
| SoC timer/GPIO/PLIC/boot-ROM header (Stage 6a) | specified (DECISIONS #17) | **implemented** | predefined symbols |
| SD-over-SPI controller (Stage 6b) | specified (DECISIONS #19) | **implemented** | predefined symbols |
| Scalar FP (§7) | specified | **implemented** (Stage 4a) | **implemented** |
| SIMD (§8) | specified | **implemented** (Stage 4b) | **implemented** |
| Atomics (§12) | specified | **implemented** (#21) | implemented |
| Crypto | specified | trap illegal (later stage) | reject mnemonic |
| Paging, TLB | specified | **implemented** (Stage 5) | n/a |
| Memory model | TSO specified | single-threaded, trivially TSO | n/a |

Check counts are printed by the test suite (`tests/run-tests.sh`):
model and assembler self-tests, the per-instruction suite
(`tests/instruction_suite.py`, with implemented/defined coverage) and
the UART programs (`programs/run_programs.py`). RTL status is tracked
with the RTL workstream, not claimed here.

## 15. Decisions (formerly open questions)

All 11 former open questions are resolved or explicitly deferred in
`docs/DECISIONS.md`, each with the smallest sensible reversible option
and flagged for Jeff. Summary:

1. **Vector ABI** — provisional split kept; confirm at Cranelift time.
2. **Compressed instructions** — reserve the escape, build none.
3. **Misaligned accesses** — trap-and-emulate (implemented).
4. **FP semantics** — IEEE incl. subnormals; trap-and-emulate allowed;
   FTZ opt-in only.
5. **Vector width** — 128-bit committed; 256-bit = new ISA revision.
6. **Vector gather/strided** — none.
7. **A/D bits** — fault-to-OS (this doc flipped, §10).
8. **Crypto** — CRC32C + CLMUL first when LUTs allow; none in Stage 1.
9. **Deterministic freeze** — `sstatus.CFREEZE` implemented in the
   model (and the shared RTL contract).
10. **Boot map** — reset PC = boot ROM `0x20000000` (#26,
    supersedes Stage 1 PC 0), RAM at 0, UART at
    `0x10000000`/`0x10000008`.
11. **Name** — repo `f64`, prose f00/64, keep.

Implementation-stage corners are recorded the same way:
#12 caches, #13 OOO rename/serialisation, #14 scalar FP,
#15 SIMD, #16 paging/TLB, #17 Stage 6a SoC MMIO map, #18
inference-before-blitter spine order (Jeff), #19 Stage 6b
SD-over-SPI, #20 Stage 6c PS/2, #21 atomics, #24 DDR/RAM
sizing, #25 HDMI display, #26 boot ROM, #27 Ethernet
MAC, #28 audio I2S/PCM — all in
`docs/DECISIONS.md`, flagged for Jeff except #18, which is
Jeff's own call.
