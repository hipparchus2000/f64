//! SMP readiness helpers for the quad target (DECISIONS #31/#34,
//! masterplan §7, docs/SMP-BSP.md).
//!
//! Honest status, stated once here and in the doc: the SoC map
//! *shapes* four harts — `msip[0..4]`, `mtimecmp[0..4]` and four
//! PLIC contexts exist in the golden model, the emulator and the
//! assembler symbols — but only hart/context 0 is wired to a core
//! in all three today. Nothing in this module has run on more
//! than one hart. It is the software half of the contract, ready
//! for the coherence/quad RTL slice, with the hardware gates
//! listed in docs/SMP-BSP.md. Do not read "helper exists" as
//! "SMP works".
//!
//! Correctness gates the helpers assume, in order:
//! 1. Coherent atomics: LR/SC reservation lost on snoop
//!    invalidate, AMOs serialised at the coherence point
//!    (COHERENCE-SLICE.md). Pre-coherence, the locks/barrier/IPI
//!    inbox below are only as coherent as the RAM they sit in;
//!    the mailbox protocol therefore does explicit cache
//!    clean/flush so it also works on a non-coherent bring-up.
//!    Under the C2 coherence contract (`C2_COHERENT`, Cargo
//!    feature `c2-coherent`, default on since C2 proof) none of
//!    mailbox/lock/barrier/inbox needs any CACHE clean/flush:
//!    a dirty writer is visible to peers, DMA is coherent and
//!    MMIO stalls instead of dropping. The `fence` before an
//!    `msip` store stays in both modes — it is store ordering
//!    (publish RAM state before ringing), not cache maintenance,
//!    and "MMIO stalls" alone does not order it.
//! 2. `hartid` CSR returns the real core id (0 until SMP, ISA §9).
//! 3. Secondary harts reach `bsp/boot.s` `_boot_entry` (held in
//!    reset and released there, or parked by the boot ROM) with
//!    interrupts masked. There is no mailbox MMIO yet; the RAM
//!    mailbox + `msip` wake below is the software protocol, and
//!    docs/SMP-BSP.md states what an MMIO mailbox must provide
//!    if RTL prefers that shape.

use core::cell::UnsafeCell;
use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, AtomicUsize,
                         Ordering};

use super::memmap;
use super::{cache_clean_range, cache_flush_range, csr, plic, timer};

/// Harts shaped in the SoC map (msip/mtimecmp slots, PLIC
/// contexts). The quad target; shoot-8 would widen the map, not
/// just this constant.
pub const MAX_HARTS: usize = 4;
/// Harts actually wired to a core in golden/emulator/RTL today.
pub const WIRED_HARTS: usize = 1;

pub fn valid_hart(hart: usize) -> bool {
    hart < MAX_HARTS
}

// ------------------------------------------------- Coherence contract
/// True only when built with the `c2-coherent` Cargo feature,
/// i.e. the consumer asserts the C2 RTL guarantees in
/// docs/SMP-BSP.md ("Coherence contract"): (a) a dirty line in
/// one hart's D-cache is visible to peer loads/atomics and to
/// peer page-table walks without CACHE clean, (b) DMA masters
/// (inference/blitter/SD/display scanout) read/write through the
/// coherence point, (c) simultaneous MMIO stalls/serialises
/// instead of dropping the loser, (d) LR/SC reservation is lost
/// on snoop invalidate and AMOs serialise at the coherence
/// point, (e) CACHE clean/flush/invalidate stay legal (harmless
/// over-maintenance) so the boot shim fallback can remain.
///
/// Default false: the pre-coherence fallback protocol is active
/// (mailbox writer cleans, reader flushes; locks/barrier/inbox
/// are not cross-hart safe). Do not enable until the RTL litmus
/// and quad tests prove (a)-(e); enabling it on non-coherent RTL
/// reintroduces exactly the stale-mailbox deadlock the quad TB
/// showed without cleans.
pub const C2_COHERENT: bool = cfg!(feature = "c2-coherent");

/// Whether shared-RAM handover (mailbox slots today; lock/
/// barrier/inbox never had maintenance to remove) still needs
/// explicit CACHE clean/flush. Pure so both modes are host-
/// testable in one build.
pub const fn cache_maintenance_required(c2_coherent: bool) -> bool {
    !c2_coherent
}

/// Mailbox clean, skipped under the C2 contract. The fence that
/// follows at call sites is ordering, kept in both modes.
fn mailbox_clean(addr: usize) {
    if cache_maintenance_required(C2_COHERENT) {
        cache_clean_range(addr, MAILBOX_BYTES);
    }
}
/// Mailbox flush (clean+invalidate), skipped under C2.
fn mailbox_flush(addr: usize) {
    if cache_maintenance_required(C2_COHERENT) {
        cache_flush_range(addr, MAILBOX_BYTES);
    }
}

/// This hart's id from the `hartid` CSR. 0 on every current
/// model/RTL build; the real core id once quad RTL wires it.
pub fn hartid() -> usize {
    csr::hartid() as usize
}

pub fn is_boot_hart() -> bool {
    hartid() == 0
}

// ------------------------------------------------------- Hart layout
/// Per-hart tp page / trap stack / stack in the BSP low-RAM
/// layout. Hart 0 keeps the legacy gate addresses exactly
/// (memmap TP_BASE/TRAP_STACK_TOP/STACK_TOP) so the single-hart
/// image layout is unchanged; harts 1..3 live in the SMP arena
/// below it (memmap SMP_ARENA_BASE, previously unallocated
/// low RAM between the heap and hart 0's tp page). This is a
/// BSP gate layout, not a frozen board ABI: LenaOS will carve
/// its own per-hart stacks and only owes the boot shim the
/// addresses it actually jumps to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct HartLayout {
    pub tp: usize,
    pub trap_stack_top: usize,
    pub stack_top: usize,
}

pub const fn hart_layout(hart: usize) -> Option<HartLayout> {
    if hart >= MAX_HARTS {
        return None;
    }
    if hart == 0 {
        return Some(HartLayout {
            tp: memmap::TP_BASE,
            trap_stack_top: memmap::TRAP_STACK_TOP,
            stack_top: memmap::STACK_TOP,
        });
    }
    let base = memmap::SMP_ARENA_BASE + (hart - 1) * memmap::HART_STRIDE;
    Some(HartLayout {
        tp: base,
        trap_stack_top: base + 0x1_0000,
        stack_top: base + memmap::HART_STRIDE,
    })
}

// ------------------------------------------------------------- Spinlock
/// Test-and-set spinlock on `core` atomics (LR/SC or AMOSWAP on
/// f64, DECISIONS #21; plain AMOs are sequentially consistent,
/// acquire/release ordering is used here regardless so the same
/// code is correct on weaker hosts). Not reentrant, not fair,
/// and the holder must never WFI, allocate through a lock it
/// already holds, or wait for an IPI from a hart spinning on
/// this lock. Interrupt handlers may take a lock only if every
/// non-handler holder disables interrupts while holding it
/// (`lock_irqsave`), otherwise the handler deadlocks against
/// the interrupted holder on the same hart. No CACHE
/// maintenance in either mode: cross-hart correctness rests
/// entirely on coherent atomics (C2 contract); pre-C2 this is
/// single-hart/host logic only, there is no clean/flush
/// fallback that makes a spinlock safe on incoherent RAM.
pub struct SpinLockRaw {
    locked: AtomicBool,
}

impl SpinLockRaw {
    pub const fn new() -> Self {
        SpinLockRaw { locked: AtomicBool::new(false) }
    }
    pub fn try_lock(&self) -> bool {
        self.locked
            .compare_exchange(false, true, Ordering::Acquire,
                              Ordering::Relaxed)
            .is_ok()
    }
    pub fn lock(&self) {
        while !self.try_lock() {
            // Read-mostly wait: spin on a plain load so contenders
            // do not hammer the line with RMWs (and, pre-coherence,
            // do not thrash the reservation granule).
            while self.locked.load(Ordering::Relaxed) {
                core::hint::spin_loop();
            }
        }
    }
    /// # Safety
    /// Caller must hold the lock (paired `lock`/`try_lock`
    /// success on this hart).
    pub unsafe fn unlock(&self) {
        self.locked.store(false, Ordering::Release);
    }
    pub fn is_locked(&self) -> bool {
        self.locked.load(Ordering::Relaxed)
    }
}

impl Default for SpinLockRaw {
    fn default() -> Self {
        Self::new()
    }
}

/// `SpinLockRaw` guarding a value. The guard unlocks on drop.
pub struct SpinLock<T> {
    raw: SpinLockRaw,
    data: UnsafeCell<T>,
}

unsafe impl<T: Send> Sync for SpinLock<T> {}
unsafe impl<T: Send> Send for SpinLock<T> {}

pub struct SpinGuard<'a, T> {
    lock: &'a SpinLock<T>,
}

impl<T> SpinLock<T> {
    pub const fn new(data: T) -> Self {
        SpinLock { raw: SpinLockRaw::new(), data: UnsafeCell::new(data) }
    }
    pub fn lock(&self) -> SpinGuard<'_, T> {
        self.raw.lock();
        SpinGuard { lock: self }
    }
    pub fn try_lock(&self) -> Option<SpinGuard<'_, T>> {
        if self.raw.try_lock() {
            Some(SpinGuard { lock: self })
        } else {
            None
        }
    }
    /// Lock with supervisor interrupts masked on this hart,
    /// restoring the previous `sstatus.SIE` on drop. Use when an
    /// interrupt handler can take the same lock. (Target-only:
    /// touches CSRs through the boot.s shim.)
    pub fn lock_irqsave(&self) -> IrqSpinGuard<'_, T> {
        let sie_was = csr::sstatus() & csr::SSTATUS_SIE != 0;
        csr::interrupts_disable();
        self.raw.lock();
        IrqSpinGuard { lock: self, sie_was }
    }
}

impl<T> core::ops::Deref for SpinGuard<'_, T> {
    type Target = T;
    fn deref(&self) -> &T {
        unsafe { &*self.lock.data.get() }
    }
}
impl<T> core::ops::DerefMut for SpinGuard<'_, T> {
    fn deref_mut(&mut self) -> &mut T {
        unsafe { &mut *self.lock.data.get() }
    }
}
impl<T> Drop for SpinGuard<'_, T> {
    fn drop(&mut self) {
        unsafe { self.lock.raw.unlock() }
    }
}

pub struct IrqSpinGuard<'a, T> {
    lock: &'a SpinLock<T>,
    sie_was: bool,
}
impl<T> core::ops::Deref for IrqSpinGuard<'_, T> {
    type Target = T;
    fn deref(&self) -> &T {
        unsafe { &*self.lock.data.get() }
    }
}
impl<T> core::ops::DerefMut for IrqSpinGuard<'_, T> {
    fn deref_mut(&mut self) -> &mut T {
        unsafe { &mut *self.lock.data.get() }
    }
}
impl<T> Drop for IrqSpinGuard<'_, T> {
    fn drop(&mut self) {
        unsafe { self.lock.raw.unlock() }
        if self.sie_was {
            csr::interrupts_enable();
        }
    }
}

// -------------------------------------------------------------- Barrier
/// Sense-reversing generation barrier for `parties` harts/threads.
/// `wait` returns true on exactly one party per generation (the
/// leader). Parties must all arrive the same number of times;
/// a hart that never arrives blocks the rest forever (by design
/// — a timeout here would hide a dead hart, and callers that
/// need one should poll `generation` with their own bound).
/// Like the spinlock: no CACHE maintenance, coherent atomics
/// or nothing cross-hart.
pub struct Barrier {
    parties: usize,
    arrived: AtomicUsize,
    generation: AtomicUsize,
}

impl Barrier {
    pub const fn new(parties: usize) -> Self {
        Barrier {
            parties,
            arrived: AtomicUsize::new(0),
            generation: AtomicUsize::new(0),
        }
    }
    pub fn generation(&self) -> usize {
        self.generation.load(Ordering::Acquire)
    }
    pub fn wait(&self) -> bool {
        if self.parties <= 1 {
            return true;
        }
        let gen = self.generation.load(Ordering::Acquire);
        // Release: everything before the barrier is visible to
        // parties released after it. The last arriver resets the
        // count before flipping the generation (Release store),
        // so the next generation cannot count into a stale total.
        if self.arrived.fetch_add(1, Ordering::AcqRel) + 1 == self.parties {
            self.arrived.store(0, Ordering::Relaxed);
            self.generation.store(gen.wrapping_add(1), Ordering::Release);
            true
        } else {
            while self.generation.load(Ordering::Acquire) == gen {
                core::hint::spin_loop();
            }
            false
        }
    }
}

// ------------------------------------------------------------------ IPI
/// IPI message kinds carried in the per-hart inbox bitmask. The
/// `msip` line itself is one bit (level), so messages are bits
/// in RAM published before the `msip` store; several sends
/// coalesce into one interrupt, which every handler below
/// tolerates (shootdown acks are generation-tagged, reschedule and
/// accel-complete are level-like "look again" hints).
pub mod ipi_kind {
    pub const RESCHEDULE: u64 = 1 << 0;
    pub const TLB_SHOOTDOWN: u64 = 1 << 1;
    pub const ACCEL_COMPLETE: u64 = 1 << 2;
    /// Call-function placeholder: counted by the handler, no
    /// function table yet. Do not build on it until LenaOS
    /// defines the call protocol.
    pub const CALL: u64 = 1 << 3;
    /// LenaOS dispatch wake: a job descriptor/range was
    /// published in the target's per-CPU block before this
    /// ring (LenaOS smp::IPI_JOB_WAKE, same bit). Level-like:
    /// handler re-checks its job generation, so coalescing
    /// with RESCHEDULE is harmless.
    pub const JOB_WAKE: u64 = 1 << 4;
    pub const ALL: u64 = RESCHEDULE | TLB_SHOOTDOWN
        | ACCEL_COMPLETE | CALL | JOB_WAKE;
}

/// Pure inbox state (host-testable); the static instance plus
/// `msip` MMIO wrappers are below.
pub struct IpiInbox {
    pending: [AtomicU64; MAX_HARTS],
    taken: [AtomicU64; MAX_HARTS],
}

impl IpiInbox {
    pub const fn new() -> Self {
        IpiInbox {
            pending: [const { AtomicU64::new(0) }; MAX_HARTS],
            taken: [const { AtomicU64::new(0) }; MAX_HARTS],
        }
    }
    /// Publish `kinds` to `hart`'s inbox. False on a bad hart.
    /// The caller must ring `msip` after this returns (the
    /// Release RMW orders the publish before that store).
    pub fn post(&self, hart: usize, kinds: u64) -> bool {
        if !valid_hart(hart) {
            return false;
        }
        self.pending[hart].fetch_or(kinds, Ordering::Release);
        true
    }
    /// Drain `hart`'s inbox, returning the coalesced kinds.
    pub fn take(&self, hart: usize) -> u64 {
        if !valid_hart(hart) {
            return 0;
        }
        let kinds = self.pending[hart].swap(0, Ordering::AcqRel);
        if kinds != 0 {
            self.taken[hart].fetch_add(1, Ordering::Relaxed);
        }
        kinds
    }
    pub fn peek(&self, hart: usize) -> u64 {
        if valid_hart(hart) {
            self.pending[hart].load(Ordering::Acquire)
        } else {
            0
        }
    }
    /// Non-empty drains so far (bring-up/diagnostic counter).
    pub fn drains(&self, hart: usize) -> u64 {
        if valid_hart(hart) {
            self.taken[hart].load(Ordering::Relaxed)
        } else {
            0
        }
    }
}

impl Default for IpiInbox {
    fn default() -> Self {
        Self::new()
    }
}

static INBOX: IpiInbox = IpiInbox::new();

/// Send a bare IPI (no message bits) to `hart`: full fence, then
/// `msip[hart] = 1`. False on a bad hart (no MMIO touched).
/// The target takes a supervisor software interrupt (cause 1)
/// when `sie.SS` and `sstatus.SIE` allow; with `SIE` clear it
/// still wakes from WFI if `sie.SS` is set.
pub fn send_ipi(hart: usize) -> bool {
    if !valid_hart(hart) {
        return false;
    }
    super::fence();
    timer::set_msip(hart, true);
    true
}

/// Post message `kinds` to `hart` and ring its `msip`.
pub fn send_ipi_kinds(hart: usize, kinds: u64) -> bool {
    INBOX.post(hart, kinds) && send_ipi(hart)
}

/// Send `kinds` to every hart in `mask` except the caller.
/// Returns the mask actually rung (bad/self bits dropped).
pub fn broadcast_ipi(mask: u32, kinds: u64) -> u32 {
    let me = hartid();
    let mut rung = 0u32;
    for hart in 0..MAX_HARTS {
        if mask & (1 << hart) != 0 && hart != me
            && send_ipi_kinds(hart, kinds)
        {
            rung |= 1 << hart;
        }
    }
    rung
}

pub fn ipi_pending(hart: usize) -> bool {
    valid_hart(hart) && timer::msip(hart)
}

/// Clear this hart's IPI line: `msip[self] = 0` and the
/// software-writable `sip.SS` bit. Order matters for the WFI
/// park loop in boot.s: clear, then re-check the mailbox, then
/// WFI — a release racing the clear is seen by the re-check.
pub fn clear_ipi_for(hart: usize) {
    timer::set_msip(hart, false);
    csr::set_sip(csr::sip() & !csr::IRQ_SS);
}
pub fn clear_ipi_current() {
    clear_ipi_for(hartid());
}

pub fn inbox_peek(hart: usize) -> u64 {
    INBOX.peek(hart)
}
pub fn inbox_drains(hart: usize) -> u64 {
    INBOX.drains(hart)
}

// ------------------------------------------------------- TLB shootdown
/// Software TLB-shootdown protocol. `SFENCE.VMA` on f64 is
/// flush-all with no VA/ASID operand (ISA §10) and the BSP sets
/// up no paging yet, so the consumer is LenaOS (single address
/// space, rare shootdowns); what is complete here is the
/// protocol itself — generation publish, IPI, handler
/// `SFENCE.VMA`, per-hart generation-tagged ack, bounded wait —
/// wired through `trap::f64_trap_dispatch`. What is not proven
/// is any of it across real harts: that needs the C2 RTL
/// (coherent inbox/ack slots, per-hart `msip` pins) and is
/// labelled as such in docs/SMP-BSP.md.
///
/// Ack design (why not a counter): acks are per-hart slots
/// holding the generation that hart last flushed for. A bare
/// count is wrong under timeout+retry — a late ack for
/// generation N landing after generation N+1 began would count
/// towards N+1 although that hart may not have flushed for
/// N+1's PTE changes. With slots, completion is "every target
/// hart's slot == current generation", so late, duplicate,
/// coalesced and non-target acks are all harmless:
/// - late ack (read gen N, flushed, acked after N+1 began):
///   slot = N, does not satisfy N+1; the N+1 IPI re-rings it.
/// - delayed drain (handler first runs after N+1 began): it
///   reads generation N+1, flushes after N+1's PTE publish,
///   acks N+1 — valid, one flush covers both.
/// - duplicate/spurious TLB bit: re-flush + same slot rewrite,
///   idempotent. Generation 0 means "no shootdown yet" and is
///   never a valid ack target (`begin` skips 0 on wrap).
pub struct ShootdownState {
    generation: AtomicU64,
    targets: AtomicU32,
    ack_generation: [AtomicU64; MAX_HARTS],
    /// Serialises initiators: one shootdown in flight at a time.
    /// The IPI handler never takes it, so a target spinning on
    /// it (as a would-be initiator) still acks via interrupt —
    /// provided interrupts are not masked; see `shootdown`.
    initiator: SpinLockRaw,
}

/// Suggested poll bound for `shootdown` callers with no better
/// number. A spin is one `spin_loop` hint + ack-slot scan; this
/// is a liveness bound (turn a dead/masked hart into `Err`),
/// not a timing guarantee on any particular clock.
pub const DEFAULT_SHOOTDOWN_SPINS: u32 = 1_000_000;

impl ShootdownState {
    pub const fn new() -> Self {
        ShootdownState {
            generation: AtomicU64::new(0),
            targets: AtomicU32::new(0),
            ack_generation: [const { AtomicU64::new(0) }; MAX_HARTS],
            initiator: SpinLockRaw::new(),
        }
    }
    pub fn generation(&self) -> u64 {
        self.generation.load(Ordering::Acquire)
    }
    /// Sanitise a caller mask to shaped harts. Pure/bounds:
    /// bits at or above `MAX_HARTS` never become targets (they
    /// could never ack and would force a spurious timeout).
    pub const fn sanitise_mask(mask: u32) -> u32 {
        mask & ((1 << MAX_HARTS) - 1)
    }
    /// Begin a shootdown to `target_mask`. Caller must hold the
    /// initiator lock (see `shootdown`); split out so the
    /// accounting is host-testable without MMIO/IPI. Returns the
    /// new generation (never 0). Ack slots are deliberately not
    /// cleared: they hold older generations, which cannot match
    /// the new one, and clearing them would race a late ack.
    pub fn begin(&self, target_mask: u32) -> u64 {
        self.targets
            .store(Self::sanitise_mask(target_mask), Ordering::Relaxed);
        // Release: the PTE stores before this are visible to a
        // handler that Acquire-loads the generation (and, under
        // C2, to its page-table walk without CACHE clean).
        // Targets are rung only after `begin` returns.
        let mut generation = self
            .generation
            .fetch_add(1, Ordering::AcqRel)
            .wrapping_add(1);
        if generation == 0 {
            // Wrapped past u64::MAX: 0 is the no-shootdown
            // sentinel a spurious ack could already hold.
            generation = self
                .generation
                .fetch_add(1, Ordering::AcqRel)
                .wrapping_add(1);
        }
        generation
    }
    /// Record `hart`'s ack for `generation` (handler side, after
    /// its `SFENCE.VMA`). Returns the acked mask for the current
    /// generation. Invalid harts ack nothing.
    pub fn ack(&self, hart: usize, generation: u64) -> u32 {
        if valid_hart(hart) {
            // Release: the flush happened before this store; an
            // initiator Acquire-loading the slot may rely on it.
            self.ack_generation[hart].store(generation, Ordering::Release);
        }
        self.acked_mask()
    }
    pub fn target_mask(&self) -> u32 {
        self.targets.load(Ordering::Acquire)
    }
    /// Targets whose ack slot equals the current generation.
    pub fn acked_mask(&self) -> u32 {
        let generation = self.generation();
        let targets = self.target_mask();
        let mut acked = 0u32;
        if generation == 0 {
            return 0;
        }
        for hart in 0..MAX_HARTS {
            if targets & (1 << hart) != 0
                && self.ack_generation[hart].load(Ordering::Acquire)
                    == generation
            {
                acked |= 1 << hart;
            }
        }
        acked
    }
    /// Targets still owing an ack for the current generation.
    pub fn missing_mask(&self) -> u32 {
        self.target_mask() & !self.acked_mask()
    }
    pub fn acked(&self) -> u32 {
        self.acked_mask().count_ones()
    }
    pub fn expected(&self) -> u32 {
        self.target_mask().count_ones()
    }
    pub fn complete(&self) -> bool {
        self.missing_mask() == 0
    }
    fn timeout(&self, spins: u32) -> ShootdownTimeout {
        ShootdownTimeout {
            generation: self.generation(),
            acked: self.acked(),
            expected: self.expected(),
            acked_mask: self.acked_mask(),
            missing_mask: self.missing_mask(),
            spins,
        }
    }
    /// Bounded wait for completion: one immediate check, then
    /// at most `spins` poll iterations (`spins = 0` checks once
    /// and never spins). Never waits unboundedly; on expiry the
    /// error names exactly which harts are missing.
    pub fn wait_complete(&self, spins: u32) -> Result<(), ShootdownTimeout> {
        if self.complete() {
            return Ok(());
        }
        for _ in 0..spins {
            core::hint::spin_loop();
            if self.complete() {
                return Ok(());
            }
        }
        Err(self.timeout(spins))
    }
}

impl Default for ShootdownState {
    fn default() -> Self {
        Self::new()
    }
}

static SHOOTDOWN: ShootdownState = ShootdownState::new();
static CALL_IPIS: AtomicU64 = AtomicU64::new(0);
static RESCHEDULE_IPIS: AtomicU64 = AtomicU64::new(0);
static ACCEL_IPIS: AtomicU64 = AtomicU64::new(0);
static JOB_WAKE_IPIS: AtomicU64 = AtomicU64::new(0);

pub fn shootdown_generation() -> u64 {
    SHOOTDOWN.generation()
}
pub fn call_ipis() -> u64 {
    CALL_IPIS.load(Ordering::Relaxed)
}
pub fn reschedule_ipis() -> u64 {
    RESCHEDULE_IPIS.load(Ordering::Relaxed)
}
pub fn accel_ipis() -> u64 {
    ACCEL_IPIS.load(Ordering::Relaxed)
}
pub fn job_wake_ipis() -> u64 {
    JOB_WAKE_IPIS.load(Ordering::Relaxed)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ShootdownTimeout {
    pub generation: u64,
    pub acked: u32,
    pub expected: u32,
    /// Harts that acked this generation / still owe an ack.
    pub acked_mask: u32,
    pub missing_mask: u32,
    /// Poll bound that expired (see `wait_complete` semantics).
    pub spins: u32,
}

/// Flush this hart's TLB, then ask every other hart in `mask`
/// to flush theirs and ack, waiting at most `spins` polls
/// (`DEFAULT_SHOOTDOWN_SPINS` if unsure; out-of-map and self
/// bits are dropped, an empty target set succeeds at once).
/// Returns the shootdown generation.
///
/// Ordering chain: caller PTE stores -> local `SFENCE.VMA` ->
/// generation Release-publish -> inbox Release-post -> fence ->
/// `msip` MMIO -> handler inbox drain (AcqRel) -> generation
/// Acquire-load -> `SFENCE.VMA` -> ack-slot Release-store ->
/// initiator Acquire-load. Under the C2 contract no CACHE clean
/// of the PTE lines is needed (dirty writer visible to peer
/// walks); pre-C2 the caller must still cache-clean changed
/// PTE lines before calling — `SFENCE.VMA` does not clean
/// another hart's D-cache — and cross-hart ack visibility is
/// itself only as coherent as RAM, so pre-C2 this is a protocol
/// shape, not a working shootdown.
///
/// Deadlock contract: targets must be able to take the software
/// interrupt (not parked with `sie.SS` clear, not spinning with
/// interrupts masked on a lock the initiator holds — including
/// this function's initiator lock, which a would-be second
/// initiator must therefore never spin on with interrupts off).
/// The bounded wait turns a violation into `Err`, not a hang,
/// but stale translations are then still live on
/// `missing_mask` harts: the caller must not reuse those pages
/// until a retry succeeds. Retry is safe: late acks for the
/// timed-out generation cannot satisfy the retry (see
/// `ShootdownState`).
pub fn shootdown(mask: u32, spins: u32) -> Result<u64, ShootdownTimeout> {
    SHOOTDOWN.initiator.lock();
    super::sfence_vma();
    let me = hartid();
    let self_bit = if valid_hart(me) { 1u32 << me } else { 0 };
    let targets = ShootdownState::sanitise_mask(mask) & !self_bit;
    let generation = SHOOTDOWN.begin(targets);
    let result = if targets == 0 {
        Ok(generation)
    } else {
        broadcast_ipi(targets, ipi_kind::TLB_SHOOTDOWN);
        SHOOTDOWN.wait_complete(spins).map(|()| generation)
    };
    unsafe { SHOOTDOWN.initiator.unlock() }
    result
}

/// IPI handler body, called from the trap dispatcher on the
/// receiving hart (interrupts masked, integer-only, no alloc).
/// Drains the inbox and acts on each kind. Returns the kinds
/// handled. The dispatcher clears `msip` before draining; a
/// send racing the drain re-rings `msip`, so no message is
/// lost even though sends coalesce. For TLB_SHOOTDOWN the
/// generation is read *before* `SFENCE.VMA` and acked after it,
/// so the ack never claims a flush that predates the PTE
/// publish it acknowledges.
pub fn handle_ipi(hart: usize) -> u64 {
    let kinds = INBOX.take(hart);
    if kinds & ipi_kind::TLB_SHOOTDOWN != 0 {
        let generation = SHOOTDOWN.generation();
        super::sfence_vma();
        SHOOTDOWN.ack(hart, generation);
    }
    if kinds & ipi_kind::RESCHEDULE != 0 {
        RESCHEDULE_IPIS.fetch_add(1, Ordering::Relaxed);
    }
    if kinds & ipi_kind::ACCEL_COMPLETE != 0 {
        ACCEL_IPIS.fetch_add(1, Ordering::Relaxed);
    }
    if kinds & ipi_kind::CALL != 0 {
        CALL_IPIS.fetch_add(1, Ordering::Relaxed);
    }
    if kinds & ipi_kind::JOB_WAKE != 0 {
        JOB_WAKE_IPIS.fetch_add(1, Ordering::Relaxed);
    }
    kinds
}


// ------------------------------------------------- Dispatch interface
/// LenaOS dispatch contract helpers (docs/LENAOS-SMP.md).
/// Pure planners only: they decide, they touch no MMIO.
/// Applying a plan is gated on WIRED_HARTS / the LenaOS
/// layout carve (the BSP gate arena at memmap::SMP_ARENA_BASE
/// sits inside LenaOS's ~77 MiB image, so LenaOS must NOT
/// use hart_layout/mailbox fixed addresses; it owns its
/// mailbox slots and secondary stacks in its own statics /
/// heap carve and only owes this protocol the field order).

/// Affinity mask over shaped harts (bit h = hart h).
/// 0 = "any" at the LenaOS API boundary; planners treat an
/// empty sanitised mask as no eligible hart, never as all.
pub const fn affinity_sanitise(mask: u32, online_mask: u32) -> u32 {
    let shaped = if MAX_HARTS >= 32 { u32::MAX } else { (1u32 << MAX_HARTS) - 1 };
    mask & online_mask & shaped
}

/// Least-loaded eligible hart (ties: lowest id), or None.
/// `loads[h]` is the caller's run-queue/job counter.
pub fn affinity_pick(mask: u32, online_mask: u32,
                     loads: &[u64; MAX_HARTS]) -> Option<usize> {
    let eligible = affinity_sanitise(mask, online_mask);
    (0..MAX_HARTS).filter(|h| eligible & (1 << h) != 0)
        .min_by_key(|&h| (loads[h], h))
}

/// PLIC source affinity plan: enable mask per context.
/// Rule (docs/SMP-BSP.md): each source in exactly one
/// context. Device sources pin to `device_hart` (0 first);
/// accel completion sources go to the submitting hart;
/// timer/IPI are per-hart lines, never PLIC sources, so
/// they do not appear here. Sources >= 32 or a bad hart
/// are dropped and counted, never truncated into a mask.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PlicAffinityPlan {
    pub enable: [u32; MAX_HARTS],
    pub dropped: u32,
}
pub fn plic_affinity_plan(device_sources: u32, device_hart: usize,
                          accel_sources: u32, submitter_hart: usize)
    -> PlicAffinityPlan
{
    let mut plan = PlicAffinityPlan { enable: [0; MAX_HARTS], dropped: 0 };
    // Source 0 is the PLIC "none" id; enabling it is a bug.
    let mut place = |sources: u32, hart: usize, plan: &mut PlicAffinityPlan| {
        if sources & 1 != 0 { plan.dropped += 1; }
        let sources = sources & !1;
        if !valid_hart(hart) {
            plan.dropped += sources.count_ones();
        } else {
            // A source already placed stays where it is:
            // exactly-one-context beats last-writer-wins.
            let placed: u32 = plan.enable.iter().fold(0, |a, m| a | m);
            plan.dropped += (sources & placed).count_ones();
            plan.enable[hart] |= sources & !placed;
        }
    };
    place(device_sources, device_hart, &mut plan);
    place(accel_sources, submitter_hart, &mut plan);
    plan
}

/// Contexts whose enable mask may actually be written:
/// only wired contexts. Shaped-but-unwired contexts are
/// reported gated, their MMIO is not touched.
pub const fn plic_apply_mask(plan: &PlicAffinityPlan, wired_harts: usize) -> u32 {
    let mut m = 0u32; let mut h = 0;
    while h < MAX_HARTS {
        if h < wired_harts && plan.enable[h] != 0 { m |= 1 << h; }
        h += 1;
    }
    m
}

/// WFI gate: a hart may WFI only when nothing is already
/// pending for it and it holds no lock another hart may
/// spin on. WFI with sie.SS/ST/SE set wakes on IPI/timer/
/// PLIC even with SIE clear; clock gating is FPGA work,
/// this gate claims no power saving, only no lost wakeup
/// (caller re-checks after WFI: clear-then-recheck order
/// in boot.s park loop).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct WfiGate {
    pub inbox_kinds: u64,
    pub job_pending: bool,
    pub holds_lock: bool,
    pub sie_wake_lines: u64,
}
pub const fn wfi_allowed(g: WfiGate) -> bool {
    g.inbox_kinds == 0 && !g.job_pending && !g.holds_lock
        && g.sie_wake_lines != 0
}

/// Release gate for secondaries: shaped is not wired.
/// LenaOS bring-up must refuse (not ring msip into shaped
/// MMIO and claim a start) until wired_harts covers it.
pub const fn release_allowed(hart: usize, wired_harts: usize) -> bool {
    hart != 0 && hart < MAX_HARTS && hart < wired_harts
}

// ------------------------------------------------- Secondary boot mailbox
/// Mailbox magic: "F64SMP1\0" little-endian. RAM contents at
/// reset are not architecturally zero on real DDR, so a
/// secondary hart trusts a slot only when the magic matches
/// *and* the state is `RELEASED`; anything else parks in WFI.
pub const MAILBOX_MAGIC: u64 = 0x0031_504d_5334_3646;
pub const MAILBOX_BYTES: usize = 64;

pub mod mailbox_state {
    pub const EMPTY: u64 = 0;
    /// Hart 0 has initialised the slot; secondary may park on it.
    pub const PARKED: u64 = 1;
    /// Entry/arg/stack published; secondary should start.
    pub const RELEASED: u64 = 2;
    /// Secondary claimed the release and is entering `entry`.
    pub const RUNNING: u64 = 3;
    /// Secondary entry returned / parked itself again.
    pub const STOPPED: u64 = 4;
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ReleaseError {
    BadHart,
    NullEntry,
    BadStack,
    /// Slot not PARKED/STOPPED (already released or running).
    Busy(u64),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ReleaseInfo {
    pub entry: usize,
    pub arg: u64,
    /// 0 = use the hart's default layout stack.
    pub stack_top: usize,
    pub generation: u64,
}

/// One secondary hart's release slot. Layout is ABI with
/// `bsp/boot.s` `_secondary_entry`: eight u64 words, 64-byte
/// aligned so the slot owns its cache lines (32-byte lines;
/// 64 keeps it clear of neighbours under either geometry).
/// Word order: state, entry, arg, stack_top, generation,
/// ack_generation, magic, reserved.
#[repr(C, align(64))]
pub struct MailboxSlot {
    pub state: AtomicU64,
    pub entry: AtomicU64,
    pub arg: AtomicU64,
    pub stack_top: AtomicU64,
    pub generation: AtomicU64,
    pub ack_generation: AtomicU64,
    pub magic: AtomicU64,
    pub reserved: AtomicU64,
}

impl MailboxSlot {
    pub const fn new() -> Self {
        MailboxSlot {
            state: AtomicU64::new(mailbox_state::EMPTY),
            entry: AtomicU64::new(0),
            arg: AtomicU64::new(0),
            stack_top: AtomicU64::new(0),
            generation: AtomicU64::new(0),
            ack_generation: AtomicU64::new(0),
            magic: AtomicU64::new(0),
            reserved: AtomicU64::new(0),
        }
    }

    /// Hart-0 initialisation: publish magic + PARKED. Generation
    /// is preserved across re-init so a stale ack from a previous
    /// boot cycle can never match a future release.
    pub fn init_parked(&self) {
        self.entry.store(0, Ordering::Relaxed);
        self.arg.store(0, Ordering::Relaxed);
        self.stack_top.store(0, Ordering::Relaxed);
        self.magic.store(MAILBOX_MAGIC, Ordering::Relaxed);
        self.state.store(mailbox_state::PARKED, Ordering::Release);
    }

    pub fn state(&self) -> u64 {
        self.state.load(Ordering::Acquire)
    }
    pub fn generation(&self) -> u64 {
        self.generation.load(Ordering::Acquire)
    }
    pub fn ack_generation(&self) -> u64 {
        self.ack_generation.load(Ordering::Acquire)
    }

    /// Publish a release (pure state transition; the wrapper
    /// `release_secondary` adds fallback cache clean + fence +
    /// IPI).
    /// Only PARKED/STOPPED slots can be released, so a running
    /// hart cannot be re-entered by a stray second release.
    pub fn prepare_release(
        &self,
        hart: usize,
        entry: usize,
        arg: u64,
        stack_top: usize,
    ) -> Result<u64, ReleaseError> {
        if hart == 0 || !valid_hart(hart) {
            return Err(ReleaseError::BadHart);
        }
        if entry == 0 || entry & 3 != 0 {
            return Err(ReleaseError::NullEntry);
        }
        if stack_top != 0 && stack_top & 15 != 0 {
            return Err(ReleaseError::BadStack);
        }
        let state = self.state();
        if state != mailbox_state::PARKED
            && state != mailbox_state::STOPPED
        {
            return Err(ReleaseError::Busy(state));
        }
        let generation = self.generation.load(Ordering::Relaxed) + 1;
        self.entry.store(entry as u64, Ordering::Relaxed);
        self.arg.store(arg, Ordering::Relaxed);
        self.stack_top.store(stack_top as u64, Ordering::Relaxed);
        self.generation.store(generation, Ordering::Relaxed);
        self.magic.store(MAILBOX_MAGIC, Ordering::Relaxed);
        // Release: entry/arg/stack/generation/magic are all
        // visible to a secondary that Acquire-loads RELEASED.
        self.state.store(mailbox_state::RELEASED, Ordering::Release);
        Ok(generation)
    }

    /// Secondary side: if a valid release is published, claim it
    /// (state -> RUNNING, ack the generation) and return it.
    /// Mirrors the boot.s park loop for Rust-entered secondaries
    /// and for host tests; boot.s does the same dance in asm
    /// because it runs before any Rust/BSS exists.
    pub fn try_claim(&self) -> Option<ReleaseInfo> {
        if self.magic.load(Ordering::Acquire) != MAILBOX_MAGIC {
            return None;
        }
        if self.state() != mailbox_state::RELEASED {
            return None;
        }
        let info = ReleaseInfo {
            entry: self.entry.load(Ordering::Relaxed) as usize,
            arg: self.arg.load(Ordering::Relaxed),
            stack_top: self.stack_top.load(Ordering::Relaxed) as usize,
            generation: self.generation.load(Ordering::Relaxed),
        };
        if info.entry == 0 {
            return None;
        }
        self.ack_generation.store(info.generation, Ordering::Relaxed);
        self.state.store(mailbox_state::RUNNING, Ordering::Release);
        Some(info)
    }

    /// True once the secondary acked `generation` (RUNNING with
    /// a matching ack), i.e. it has left the park loop.
    pub fn acked(&self, generation: u64) -> bool {
        self.state() == mailbox_state::RUNNING
            && self.ack_generation() == generation
    }

    pub fn mark_stopped(&self) {
        self.state.store(mailbox_state::STOPPED, Ordering::Release);
    }
}

impl Default for MailboxSlot {
    fn default() -> Self {
        Self::new()
    }
}

/// Fixed-address mailbox slot for `hart` (memmap MAILBOX_BASE,
/// outside BSS so boot.s can poll it before/without BSS zeroing
/// and hart 0's BSS zero cannot erase a published release).
///
/// # Safety
/// Target RAM only. On the host this address is not
/// mapped; host tests use a stack `MailboxSlot` instead.
pub unsafe fn mailbox(hart: usize) -> Option<&'static MailboxSlot> {
    if !valid_hart(hart) {
        return None;
    }
    let addr = memmap::MAILBOX_BASE + hart * MAILBOX_BYTES;
    Some(unsafe { &*(addr as *const MailboxSlot) })
}

fn mailbox_addr(hart: usize) -> usize {
    memmap::MAILBOX_BASE + hart * MAILBOX_BYTES
}

/// Hart 0: initialise every secondary slot to PARKED. Fallback
/// mode also cleans the lines to RAM (pre-coherence secondaries
/// flush before reading, so the pair is coherent either way);
/// under `C2_COHERENT` the clean is skipped — dirty lines are
/// peer-visible. Call before
/// releasing any secondary; secondaries that start earlier see
/// bad magic/state and park, which is the safe order.
pub fn init_mailboxes() {
    for hart in 1..MAX_HARTS {
        if let Some(slot) = unsafe { mailbox(hart) } {
            slot.init_parked();
            mailbox_clean(mailbox_addr(hart));
        }
    }
    super::fence();
}

/// Release secondary `hart` to `entry(hartid, arg)` on
/// `stack_top` (0 = default layout stack). Publishes the
/// mailbox, cleans it to RAM in fallback mode (skipped under
/// `C2_COHERENT`), fences, then rings `msip` to
/// wake the park loop. Returns the release generation; poll
/// `wait_secondary_ack` for the RUNNING ack.
///
/// Entry contract: S mode, interrupts masked (`sie` has SS set
/// for the park wake; the entry should do its own `init_current`
/// before enabling anything), paging/PMP as hart 0 left them,
/// `gp` = heap base, `tp` = the hart's layout tp, trap stack in
/// `sscratch`. The entry must not return; if it does, boot.s
/// parks the hart in WFI (state stays RUNNING — a returned
/// entry is a bug, not a stop protocol).
pub fn release_secondary(
    hart: usize,
    entry: usize,
    arg: u64,
    stack_top: usize,
) -> Result<u64, ReleaseError> {
    let slot = unsafe { mailbox(hart) }.ok_or(ReleaseError::BadHart)?;
    let generation = slot.prepare_release(hart, entry, arg, stack_top)?;
    mailbox_clean(mailbox_addr(hart));
    super::fence();
    send_ipi(hart);
    Ok(generation)
}

/// Bounded poll for secondary `hart` to ack `generation`:
/// one immediate check, then at most `spins` polls (`spins = 0`
/// checks once). Flushes the slot line each poll in fallback
/// mode; skipped under `C2_COHERENT`.
pub fn wait_secondary_ack(hart: usize, generation: u64, spins: u32) -> bool {
    let Some(slot) = (unsafe { mailbox(hart) }) else {
        return false;
    };
    mailbox_flush(mailbox_addr(hart));
    if slot.acked(generation) {
        return true;
    }
    for _ in 0..spins {
        core::hint::spin_loop();
        mailbox_flush(mailbox_addr(hart));
        if slot.acked(generation) {
            return true;
        }
    }
    false
}

// --------------------------------------------------------- Per-hart init
/// Quiesce this hart's own interrupt sources: `sie`/`sip`
/// cleared, CSR timer and `mtimecmp[self]` disarmed, `msip`
/// cleared, PLIC context `self` threshold 0 / enable 0.
/// Global devices are hart 0's job (`super::init`); a secondary
/// must never quiesce a device another hart is driving.
pub fn init_current() {
    let hart = hartid();
    csr::interrupts_disable();
    csr::set_sie(0);
    csr::set_sip(0);
    csr::set_stimecmp(u64::MAX);
    timer::disarm_for(hart);
    timer::set_msip(hart, false);
    plic::set_threshold_for(hart, 0);
    plic::set_enable_for(hart, 0);
}

/// Enable this hart's interrupt lines in `sie` (SS/ST/SE bits
/// from `csr::IRQ_*`) and set `sstatus.SIE`. PLIC source
/// affinity is separate: enable each source in exactly one
/// hart's PLIC context (`plic::set_enable_for`), or two harts
/// race to claim it — claim/complete makes that safe for the
/// device but not for SPSC handler rings that assume one
/// producer hart per source.
pub fn enable_interrupts_current(lines: u64) {
    csr::set_sie(lines & (csr::IRQ_SS | csr::IRQ_ST | csr::IRQ_SE));
    csr::interrupts_enable();
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hart_layout_preserves_hart0_and_separates_secondaries() {
        let h0 = hart_layout(0).unwrap();
        assert_eq!(h0.tp, memmap::TP_BASE);
        assert_eq!(h0.trap_stack_top, memmap::TRAP_STACK_TOP);
        assert_eq!(h0.stack_top, memmap::STACK_TOP);
        let mut tops = [0usize; MAX_HARTS];
        for hart in 0..MAX_HARTS {
            let l = hart_layout(hart).unwrap();
            assert_eq!(l.tp & 15, 0);
            assert!(l.tp < l.trap_stack_top);
            assert!(l.trap_stack_top < l.stack_top);
            assert_eq!(l.stack_top & 15, 0);
            tops[hart] = l.stack_top;
        }
        // Secondary arenas sit below hart 0's tp page and do not
        // overlap each other or the heap.
        for hart in 1..MAX_HARTS {
            let l = hart_layout(hart).unwrap();
            assert!(l.tp >= memmap::HEAP_BASE + memmap::HEAP_SIZE);
            assert!(l.stack_top <= memmap::TP_BASE);
            if hart > 1 {
                assert_eq!(l.tp, tops[hart - 1]);
            }
        }
        assert_eq!(hart_layout(MAX_HARTS), None);
        // Mailbox arena clears every hart stack.
        assert!(memmap::MAILBOX_BASE >= tops[3]);
        const _: () = assert!(
            memmap::MAILBOX_BASE + MAX_HARTS * MAILBOX_BYTES
                <= memmap::TP_BASE);
    }

    #[test]
    fn spinlock_excludes_and_try_lock_reports() {
        let lock = SpinLock::new(0u64);
        {
            let mut g = lock.lock();
            *g = 41;
            assert!(lock.try_lock().is_none());
        }
        assert_eq!(*lock.lock(), 41);
    }

    #[test]
    fn spinlock_contended_counter_is_exact() {
        extern crate std;
        use std::sync::Arc;
        let lock = Arc::new(SpinLock::new(0u64));
        let mut joins = std::vec::Vec::new();
        for _ in 0..4 {
            let l = Arc::clone(&lock);
            joins.push(std::thread::spawn(move || {
                for _ in 0..2000 {
                    *l.lock() += 1;
                }
            }));
        }
        for j in joins {
            j.join().unwrap();
        }
        assert_eq!(*lock.lock(), 8000);
    }

    #[test]
    fn barrier_releases_all_parties_each_generation() {
        extern crate std;
        use std::sync::Arc;
        let barrier = Arc::new(Barrier::new(4));
        let counter = Arc::new(AtomicUsize::new(0));
        let mut joins = std::vec::Vec::new();
        for _ in 0..4 {
            let b = Arc::clone(&barrier);
            let c = Arc::clone(&counter);
            joins.push(std::thread::spawn(move || {
                let mut leaders = 0;
                for gen in 0..50 {
                    c.fetch_add(1, Ordering::Relaxed);
                    if b.wait() {
                        leaders += 1;
                        // Leader runs last into the flip, so all
                        // parties have counted this generation.
                        assert_eq!(
                            c.load(Ordering::Relaxed),
                            (gen + 1) * 4
                        );
                    }
                    b.wait();
                }
                leaders
            }));
        }
        let leaders: usize =
            joins.into_iter().map(|j| j.join().unwrap()).sum();
        assert_eq!(leaders, 50);
        assert_eq!(barrier.generation(), 100);
        assert!(Barrier::new(1).wait());
    }

    #[test]
    fn ipi_inbox_coalesces_and_bounds_harts() {
        let inbox = IpiInbox::new();
        assert!(inbox.post(2, ipi_kind::RESCHEDULE));
        assert!(inbox.post(2, ipi_kind::TLB_SHOOTDOWN));
        assert!(!inbox.post(MAX_HARTS, ipi_kind::RESCHEDULE));
        assert_eq!(
            inbox.peek(2),
            ipi_kind::RESCHEDULE | ipi_kind::TLB_SHOOTDOWN
        );
        assert_eq!(
            inbox.take(2),
            ipi_kind::RESCHEDULE | ipi_kind::TLB_SHOOTDOWN
        );
        assert_eq!(inbox.take(2), 0);
        assert_eq!(inbox.drains(2), 1);
        assert_eq!(inbox.take(MAX_HARTS), 0);
    }

    #[test]
    fn shootdown_generation_tagged_acks() {
        let s = ShootdownState::new();
        // No shootdown yet: generation 0, nothing ackable.
        assert_eq!(s.generation(), 0);
        assert_eq!(s.ack(1, 0), 0);
        assert!(s.complete()); // no targets
        // Out-of-map mask bits are dropped, never waited on.
        assert_eq!(ShootdownState::sanitise_mask(u32::MAX),
                   (1 << MAX_HARTS) - 1);
        let gen = s.begin(0b1110 | (1 << 9));
        assert_eq!(gen, 1);
        assert_eq!(s.target_mask(), 0b1110);
        assert_eq!(s.expected(), 3);
        assert_eq!(s.missing_mask(), 0b1110);
        assert!(!s.complete());
        // Non-target and invalid-hart acks count for nothing.
        assert_eq!(s.ack(0, gen), 0);
        assert_eq!(s.ack(MAX_HARTS, gen), 0);
        assert_eq!(s.ack(usize::MAX, gen), 0);
        // Duplicate ack from one hart is idempotent (coalesced
        // or re-rung IPI), not a second hart's ack.
        assert_eq!(s.ack(1, gen), 0b0010);
        assert_eq!(s.ack(1, gen), 0b0010);
        assert_eq!(s.acked(), 1);
        assert_eq!(s.ack(2, gen), 0b0110);
        assert!(!s.complete());
        assert_eq!(s.ack(3, gen), 0b1110);
        assert!(s.complete());
        assert_eq!(s.wait_complete(0), Ok(()));
        // Empty target set completes immediately.
        assert_eq!(s.begin(0), 2);
        assert!(s.complete());
        assert_eq!(s.wait_complete(0), Ok(()));
    }

    #[test]
    fn shootdown_late_ack_cannot_satisfy_retry() {
        // The counter-design bug this replaces: hart 2 acks
        // generation 1 only after it timed out and generation 2
        // began; that ack must not complete generation 2.
        let s = ShootdownState::new();
        let gen1 = s.begin(0b110);
        assert_eq!(s.ack(1, gen1), 0b010);
        let err = s.wait_complete(0).unwrap_err();
        assert_eq!(err.generation, gen1);
        assert_eq!(err.acked, 1);
        assert_eq!(err.expected, 2);
        assert_eq!(err.acked_mask, 0b010);
        assert_eq!(err.missing_mask, 0b100);
        assert_eq!(err.spins, 0);
        let gen2 = s.begin(0b110);
        assert_eq!(gen2, gen1 + 1);
        // Late gen-1 ack from hart 2, and hart 1's gen-1 slot:
        // neither satisfies gen 2.
        assert_eq!(s.ack(2, gen1), 0);
        assert_eq!(s.missing_mask(), 0b110);
        assert!(!s.complete());
        // A delayed handler that reads gen 2, flushes, then acks
        // gen 2 does satisfy it (one flush covers both).
        assert_eq!(s.ack(2, gen2), 0b100);
        assert_eq!(s.ack(1, gen2), 0b110);
        assert!(s.complete());
    }

    #[test]
    fn shootdown_wait_is_bounded_and_reports_missing() {
        let s = ShootdownState::new();
        let gen = s.begin(0b10);
        // spins = 0: one check, no spinning, immediate Err.
        assert_eq!(s.wait_complete(0).unwrap_err().missing_mask, 0b10);
        // A bounded spin that expires reports the same bound.
        let err = s.wait_complete(100).unwrap_err();
        assert_eq!(err.spins, 100);
        assert_eq!(err.missing_mask, 0b10);
        s.ack(1, gen);
        assert_eq!(s.wait_complete(0), Ok(()));
    }

    #[test]
    fn shootdown_handler_acks_current_generation() {
        // Exercises the real static state + inbox + handler
        // (sfence is a host stub; no MMIO is touched). The only
        // test using these statics, so no inter-test race.
        let gen = SHOOTDOWN.begin(0b10);
        assert!(INBOX.post(1, ipi_kind::TLB_SHOOTDOWN));
        assert_eq!(handle_ipi(1), ipi_kind::TLB_SHOOTDOWN);
        assert!(SHOOTDOWN.complete());
        assert_eq!(SHOOTDOWN.acked_mask(), 0b10);
        // Spurious re-drain with empty inbox acks nothing new
        // and does not disturb the recorded generation.
        assert_eq!(handle_ipi(1), 0);
        assert_eq!(shootdown_generation(), gen);
        // Invalid hart: no drain, no ack, no panic.
        assert_eq!(handle_ipi(MAX_HARTS), 0);
    }

    #[test]
    fn coherence_mode_gates_cache_maintenance() {
        // Fallback (default build): maintenance required.
        assert!(cache_maintenance_required(false));
        // C2 contract asserted: mailbox/lock/barrier/inbox need
        // no CACHE clean/flush.
        assert!(!cache_maintenance_required(true));
        assert_eq!(C2_COHERENT, cfg!(feature = "c2-coherent"));
    }

    #[test]
    fn mailbox_release_claim_ack_cycle() {
        let slot = MailboxSlot::new();
        // Garbage/empty slot: no claim, no release before init.
        assert_eq!(slot.try_claim(), None);
        assert_eq!(
            slot.prepare_release(1, 0x1000, 7, 0),
            Err(ReleaseError::Busy(mailbox_state::EMPTY))
        );
        slot.init_parked();
        assert_eq!(slot.try_claim(), None);
        // Validation: boot hart, bad hart, null/misaligned entry,
        // misaligned stack.
        assert_eq!(
            slot.prepare_release(0, 0x1000, 0, 0),
            Err(ReleaseError::BadHart)
        );
        assert_eq!(
            slot.prepare_release(MAX_HARTS, 0x1000, 0, 0),
            Err(ReleaseError::BadHart)
        );
        assert_eq!(
            slot.prepare_release(1, 0, 0, 0),
            Err(ReleaseError::NullEntry)
        );
        assert_eq!(
            slot.prepare_release(1, 0x1002, 0, 0),
            Err(ReleaseError::NullEntry)
        );
        assert_eq!(
            slot.prepare_release(1, 0x1000, 0, 0x1234),
            Err(ReleaseError::BadStack)
        );
        let gen = slot.prepare_release(1, 0x1000, 7, 0x3_0000).unwrap();
        assert_eq!(gen, 1);
        // Double release while RELEASED is refused.
        assert_eq!(
            slot.prepare_release(1, 0x2000, 0, 0),
            Err(ReleaseError::Busy(mailbox_state::RELEASED))
        );
        assert!(!slot.acked(gen));
        let info = slot.try_claim().unwrap();
        assert_eq!(info.entry, 0x1000);
        assert_eq!(info.arg, 7);
        assert_eq!(info.stack_top, 0x3_0000);
        assert_eq!(info.generation, gen);
        assert!(slot.acked(gen));
        assert_eq!(slot.try_claim(), None);
        // Re-release only after STOPPED, generation advances so
        // the old ack cannot satisfy the new wait.
        assert_eq!(
            slot.prepare_release(1, 0x2000, 0, 0),
            Err(ReleaseError::Busy(mailbox_state::RUNNING))
        );
        slot.mark_stopped();
        let gen2 = slot.prepare_release(1, 0x2000, 9, 0).unwrap();
        assert_eq!(gen2, 2);
        assert!(!slot.acked(gen2));
    }

    #[test]
    fn mailbox_slot_layout_matches_boot_asm() {
        assert_eq!(core::mem::size_of::<MailboxSlot>(), MAILBOX_BYTES);
        assert_eq!(core::mem::align_of::<MailboxSlot>(), 64);
    }

    #[test]
    fn dispatch_affinity_plic_wfi_gates() {
        // Affinity: sanitise to online+shaped, least-loaded pick.
        assert_eq!(affinity_sanitise(0b1111_1111, 0b0101), 0b0101);
        assert_eq!(affinity_sanitise(0, 0b1111), 0);
        let loads = [5u64, 1, 1, 9];
        assert_eq!(affinity_pick(0b1111, 0b1111, &loads), Some(1));
        assert_eq!(affinity_pick(0b1000, 0b0111, &loads), None);
        assert_eq!(affinity_pick(0, 0b1111, &loads), None);
        // PLIC: device pinned hart0, accel to submitter,
        // exactly one context, source 0 + duplicates dropped.
        let plan = plic_affinity_plan(0b1010, 0, 0b1100_0000_0000, 2);
        assert_eq!(plan.enable[0], 0b1010);
        assert_eq!(plan.enable[2], 0b1100_0000_0000);
        assert_eq!(plan.dropped, 0);
        let dup = plic_affinity_plan(0b011, 0, 0b010, 1);
        assert_eq!(dup.enable[0], 0b010);
        assert_eq!(dup.enable[1], 0);
        assert_eq!(dup.dropped, 2); // source0 + duplicate
        let bad = plic_affinity_plan(0b110, 9, 0, 0);
        assert_eq!(bad.dropped, 2);
        assert_eq!(bad.enable, [0; MAX_HARTS]);
        // Apply gate: shaped != wired.
        assert_eq!(plic_apply_mask(&plan, 1), 0b0001);
        assert_eq!(plic_apply_mask(&plan, 4), 0b0101);
        assert_eq!(plic_apply_mask(&plan, 0), 0);
        // WFI gate truth table (boundaries).
        let idle = WfiGate { inbox_kinds: 0, job_pending: false,
                             holds_lock: false, sie_wake_lines: 2 };
        assert!(wfi_allowed(idle));
        assert!(!wfi_allowed(WfiGate { inbox_kinds: ipi_kind::JOB_WAKE, ..idle }));
        assert!(!wfi_allowed(WfiGate { job_pending: true, ..idle }));
        assert!(!wfi_allowed(WfiGate { holds_lock: true, ..idle }));
        assert!(!wfi_allowed(WfiGate { sie_wake_lines: 0, ..idle }));
        // Release gate: hart0 never, unwired never.
        assert!(!release_allowed(0, 4));
        assert!(!release_allowed(1, WIRED_HARTS));
        assert!(release_allowed(1, 2));
        assert!(!release_allowed(MAX_HARTS, 99));
        assert_eq!(ipi_kind::JOB_WAKE, 1 << 4);
        assert_eq!(ipi_kind::ALL.count_ones(), 5);
    }
}
