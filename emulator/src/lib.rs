//! f64 Rust emulator: a faithful port of the Python golden model
//! (`golden/f64_model.py`), which remains the reference specification
//! until trace-diffing (see `trace_diff.py`) has proven this port.
//!
//! Why a second model: the Python model runs at roughly 0.1 MIPS, so
//! LenaOS on f64 gets through its banner (~2.67M instructions) and
//! then drowns in framebuffer zeroing. This emulator exists to boot
//! LenaOS to a desktop in seconds, as a LenaOS release variant
//! (DECISIONS #23), and to give the FPGA stage a fast software twin.
//! It is *not* a new specification: every encoding, trap cause, CSR
//! quirk and SoC register below mirrors the golden model, including
//! its deliberate oddities (SPP polarity, merge-on-store MMIO,
//! timing-dependent BUSY/streaming counters). Where the two disagree,
//! the Python model wins and this file has a bug.
//!
//! No external crates: the PNG dump, CRC-32 and exact FP rounding are
//! implemented here so the crate builds anywhere stable Rust does.

mod bootrom;
pub use bootrom::BOOTROM_IMAGE;

use std::collections::VecDeque;

pub const MASK64: u64 = u64::MAX;
pub const RAM_SIZE_DEFAULT: u64 = 256 * 1024 * 1024;
pub const BOOTROM_BASE: u64 = 0x2000_0000;
pub const BOOTROM_SIZE: u64 = 0x1_0000;
pub const SOC_BASE: u64 = 0x1000_0000;
pub const UART_DATA: u64 = 0x1000_0000;
pub const UART_STATUS: u64 = 0x1000_0008;
pub const TIMER_BASE: u64 = 0x1000_1000;
pub const MTIME: u64 = TIMER_BASE;
pub const MTIME_FREQ: u64 = TIMER_BASE + 0x08;
pub const MTIME_FREQ_HZ: u64 = 10_000_000;
pub const GPIO_BASE: u64 = 0x1000_2000;
pub const PLIC_BASE: u64 = 0x1000_3000;
pub const SD_BASE: u64 = 0x1000_5000;
pub const SD_BUFFER: u64 = SD_BASE + 0x200;
pub const SD_BLOCK_SIZE: usize = 512;
pub const SD_DEFAULT_BLOCKS: u64 = 1024;
pub const PS2_BASE: u64 = 0x1000_6000;
pub const DDR_BASE: u64 = 0x1000_7000;
pub const DISP_BASE: u64 = 0x1000_8000;
pub const ETH_BASE: u64 = 0x1000_9000;
pub const ETH_TX_BUF: u64 = ETH_BASE + 0x800;
pub const ETH_RX_BUF: u64 = ETH_BASE + 0x1000;
pub const AUDIO_BASE: u64 = 0x1000_B000;
pub const AUDIO_BUF: u64 = AUDIO_BASE + 0x800;
pub const INF_BASE: u64 = 0x1000_C000;
pub const BLIT_BASE: u64 = 0x1000_D000;
pub const ACCEL_CAPS_VALUE: u64 = 1 | (1 << 16) | (64 << 32) | (256 << 48);
pub const BOOT_IMAGE_LBA: u64 = 64;
pub const BOOT_IMAGE_LOAD_DEFAULT: u64 = 0x1000;

const CACHE_LINE: u64 = 32;
const SARCH: u64 = 0x1017;
// sstatus bits (SPP=1 means previous mode was U: opposite RISC-V).
const SS_SIE: u64 = 1 << 0;
const SS_SPIE: u64 = 1 << 1;
const SS_SPP: u64 = 1 << 2;
const SS_SUM: u64 = 1 << 3;
const SS_MXR: u64 = 1 << 4;
const SS_FS: u64 = 0b11 << 5;
const SS_VS: u64 = 0b11 << 7;
const SS_CFREEZE: u64 = 1 << 9;
const SSTATUS_MASK: u64 = 0x3FF;
const IRQ_SS: u64 = 1;
const IRQ_ST: u64 = 5;
const IRQ_SE: u64 = 9;
const IRQ_MASK: u64 = (1 << IRQ_SS) | (1 << IRQ_ST) | (1 << IRQ_SE);
const PTBR_MODE: u64 = 1 << 63;
const PTBR_MASK: u64 = PTBR_MODE | (0xFFFF << 44) | ((1u64 << 44) - 1);
const TLB_N: usize = 16;
// Trap causes.
pub mod cause {
    pub const MISALIGNED_FETCH: u64 = 0;
    pub const FETCH_ACCESS: u64 = 1;
    pub const ILLEGAL: u64 = 2;
    pub const BREAKPOINT: u64 = 3;
    pub const MISALIGNED_LOAD: u64 = 4;
    pub const LOAD_ACCESS: u64 = 5;
    pub const MISALIGNED_STORE: u64 = 6;
    pub const STORE_ACCESS: u64 = 7;
    pub const ECALL_U: u64 = 8;
    pub const ECALL_S: u64 = 9;
    pub const FETCH_PAGE_FAULT: u64 = 12;
    pub const LOAD_PAGE_FAULT: u64 = 13;
    pub const STORE_PAGE_FAULT: u64 = 15;
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Trap {
    pub cause: u64,
    pub epc: u64,
    pub tval: u64,
}
impl Trap {
    fn new(cause: u64, epc: u64, tval: u64) -> Self {
        Trap { cause, epc, tval }
    }
    fn illegal(epc: u64, word: u32) -> Self {
        Trap::new(cause::ILLEGAL, epc, word as u64)
    }
}
type TRes<T> = Result<T, Trap>;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Mode {
    S,
    U,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Kind {
    Fetch,
    Load,
    Store,
    Cache,
}
impl Kind {
    fn access_cause(self) -> u64 {
        match self {
            Kind::Fetch => cause::FETCH_ACCESS,
            Kind::Load => cause::LOAD_ACCESS,
            Kind::Store | Kind::Cache => cause::STORE_ACCESS,
        }
    }
    fn page_cause(self) -> u64 {
        match self {
            Kind::Fetch => cause::FETCH_PAGE_FAULT,
            Kind::Load => cause::LOAD_PAGE_FAULT,
            Kind::Store | Kind::Cache => cause::STORE_PAGE_FAULT,
        }
    }
    fn perm_bit(self) -> u32 {
        match self {
            Kind::Fetch => 2,
            Kind::Load => 0,
            Kind::Store | Kind::Cache => 1,
        }
    }
}

fn sext(v: u64, bits: u32) -> i64 {
    let v = v & ((1u128 << bits) - 1) as u64;
    if bits == 64 {
        v as i64
    } else if (v >> (bits - 1)) & 1 != 0 {
        v as i64 - (1i64 << bits)
    } else {
        v as i64
    }
}
fn s32(v: u64) -> i64 {
    sext(v, 32)
}

pub fn fnv1a32(data: &[u8], mut h: u32) -> u32 {
    for &b in data {
        h = (h ^ b as u32).wrapping_mul(16_777_619);
    }
    h
}
pub const FNV1A32_OFFSET: u32 = 2_166_136_261;

/// Ethernet FCS (CRC-32/ISO-HDLC), little-endian on the wire.
pub fn eth_fcs(frame: &[u8]) -> [u8; 4] {
    let mut crc: u32 = 0xFFFF_FFFF;
    for &b in frame {
        crc ^= b as u32;
        for _ in 0..8 {
            crc = if crc & 1 != 0 {
                (crc >> 1) ^ 0xEDB8_8320
            } else {
                crc >> 1
            };
        }
    }
    (!crc).to_le_bytes()
}
pub fn eth_wire(frame: &[u8]) -> Vec<u8> {
    let mut f = frame.to_vec();
    if f.len() < 60 {
        f.resize(60, 0);
    }
    let fcs = eth_fcs(&f);
    f.extend_from_slice(&fcs);
    f
}
pub fn sd_pattern_byte(lba: u64, offset: u64) -> u8 {
    (0xA5 + lba * 31 + offset * 7) as u8
}

/// SD card bytes with a bootable F64IMG1 image at BOOT_IMAGE_LBA
/// (mirrors golden `make_sd_image`).
pub fn make_sd_image(payload: &[u8], load_addr: u64, entry: Option<u64>) -> Vec<u8> {
    let entry = entry.unwrap_or(load_addr);
    let mut header = [0u8; SD_BLOCK_SIZE];
    let fields: [(usize, u64); 6] = [
        (0, u64::from_le_bytes(*b"F64IMG1\0")),
        (8, 1),
        (16, load_addr),
        (24, entry),
        (32, payload.len() as u64),
        (40, fnv1a32(payload, FNV1A32_OFFSET) as u64),
    ];
    for (off, val) in fields {
        header[off..off + 8].copy_from_slice(&val.to_le_bytes());
    }
    let mut card = vec![0u8; (BOOT_IMAGE_LBA as usize) * SD_BLOCK_SIZE];
    card.extend_from_slice(&header);
    card.extend_from_slice(payload);
    let pad = (SD_BLOCK_SIZE - card.len() % SD_BLOCK_SIZE) % SD_BLOCK_SIZE;
    card.resize(card.len() + pad, 0);
    card
}

// ---------------------------------------------------------------------------
// Scalar FP engine: exact integer arithmetic, mirroring the golden model
// (canonical quiet NaN, tininess-after-rounding, FTZ in/out). Mantissas
// are carried in u128 with a sticky bit; that is wide enough because
// _fp_round only needs the top p+2 bits plus guard/sticky, and the
// alignment helper truncates far-below-LSB bits into sticky exactly as
// the Python big-int version would round them.
// ---------------------------------------------------------------------------
const FP_NV: u64 = 1 << 4;
const FP_DZ: u64 = 1 << 3;
const FP_OF: u64 = 1 << 2;
const FP_UF: u64 = 1 << 1;
const FP_NX: u64 = 1 << 0;

fn fp_fmt(fmt: u32) -> (u32, i32, i32, i32, u32) {
    // (precision, emin, emax, bias, nbits)
    if fmt == 0 {
        (24, -126, 127, 127, 32)
    } else {
        (53, -1022, 1023, 1023, 64)
    }
}
fn fp_box(fmt: u32, bits: u64) -> u64 {
    if fmt == 0 {
        0xFFFF_FFFF_0000_0000 | (bits & 0xFFFF_FFFF)
    } else {
        bits
    }
}
#[derive(Clone, Copy, PartialEq)]
enum FpKind {
    Zero,
    Finite,
    Inf,
    Nan,
}
#[derive(Clone, Copy)]
struct Fp {
    sign: u64,
    kind: FpKind,
    quiet: bool,
    mant: u64,
    exp: i32,
    subnormal: bool,
    raw: u64,
}
fn fp_parse(fmt: u32, reg64: u64) -> Fp {
    let (p, emin, _emax, bias, nbits) = fp_fmt(fmt);
    let raw = if nbits == 64 {
        reg64
    } else {
        reg64 & ((1u64 << nbits) - 1)
    };
    if fmt == 0 && (reg64 >> 32) != 0xFFFF_FFFF {
        return Fp {
            sign: 0,
            kind: FpKind::Nan,
            quiet: true,
            mant: 0,
            exp: 0,
            subnormal: false,
            raw,
        };
    }
    let sign = raw >> (nbits - 1);
    let efield = (raw >> (p - 1)) & ((1u64 << (nbits - p)) - 1);
    let frac = raw & ((1u64 << (p - 1)) - 1);
    if efield == (1u64 << (nbits - p)) - 1 {
        return Fp {
            sign,
            kind: if frac != 0 { FpKind::Nan } else { FpKind::Inf },
            quiet: (frac >> (p - 2)) & 1 != 0,
            mant: 0,
            exp: 0,
            subnormal: false,
            raw,
        };
    }
    if efield == 0 {
        if frac == 0 {
            return Fp {
                sign,
                kind: FpKind::Zero,
                quiet: false,
                mant: 0,
                exp: emin - (p as i32 - 1),
                subnormal: false,
                raw,
            };
        }
        return Fp {
            sign,
            kind: FpKind::Finite,
            quiet: false,
            mant: frac,
            exp: emin - (p as i32 - 1),
            subnormal: true,
            raw,
        };
    }
    Fp {
        sign,
        kind: FpKind::Finite,
        quiet: false,
        mant: (1u64 << (p - 1)) | frac,
        exp: (efield as i32 - bias) - (p as i32 - 1),
        subnormal: false,
        raw,
    }
}
fn fp_flush(x: Fp, ftz: bool) -> Fp {
    if ftz && x.subnormal {
        Fp {
            kind: FpKind::Zero,
            mant: 0,
            subnormal: false,
            ..x
        }
    } else {
        x
    }
}
fn fp_round(fmt: u32, sign: u64, mut mant: u128, mut exp: i32, sticky: bool, rm: u32, ftz: bool) -> (u64, u64) {
    let (p, emin, emax, bias, nbits) = fp_fmt(fmt);
    if mant == 0 {
        if !sticky {
            return (sign << (nbits - 1), 0);
        }
        mant = 1;
        exp -= 1;
    }
    let bitlen = 128 - mant.leading_zeros() as i32;
    let e_unb = exp + bitlen - 1;
    let lsb_exp = (e_unb - (p as i32 - 1)).max(emin - (p as i32 - 1));
    let shift = lsb_exp - exp;
    let (mut sig, guard, inexact, sticky_bit);
    if shift > 0 {
        let sh = shift as u32;
        sig = if sh >= 128 { 0 } else { mant >> sh };
        guard = if (1..=128).contains(&sh) {
            ((mant >> (sh - 1)) & 1) as u64
        } else {
            0
        };
        let below = if sh > 1 {
            if sh - 1 >= 128 {
                mant != 0
            } else {
                mant & ((1u128 << (sh - 1)) - 1) != 0
            }
        } else {
            false
        };
        inexact = guard != 0 || below || sticky;
        sticky_bit = below || sticky;
    } else {
        sig = mant << ((-shift) as u32);
        guard = 0;
        inexact = sticky;
        sticky_bit = sticky;
    }
    let inc = match rm {
        0 => guard != 0 && (sticky_bit || sig & 1 != 0),
        4 => guard != 0,
        1 => false,
        3 => sign == 0 && inexact,
        _ => sign != 0 && inexact,
    };
    if inc {
        sig += 1;
    }
    let flags = if inexact { FP_NX } else { 0 };
    let mut e_unb = e_unb;
    if e_unb >= emin {
        if sig >> p != 0 {
            sig >>= 1;
            e_unb += 1;
        }
        if e_unb > emax {
            let to_inf = rm == 0 || rm == 4 || (rm == 3 && sign == 0) || (rm == 2 && sign != 0);
            let bits = if to_inf {
                ((1u64 << (nbits - p)) - 1) << (p - 1)
            } else {
                (((1u64 << (nbits - p)) - 2) << (p - 1)) | ((1u64 << (p - 1)) - 1)
            };
            return ((sign << (nbits - 1)) | bits, FP_OF | FP_NX);
        }
        let bits = (((e_unb + bias) as u64) << (p - 1)) | ((sig as u64) & ((1u64 << (p - 1)) - 1));
        return ((sign << (nbits - 1)) | bits, flags);
    }
    if sig >= (1u128 << (p - 1)) {
        return ((sign << (nbits - 1)) | (1u64 << (p - 1)), flags);
    }
    let mut flags = flags;
    if inexact {
        flags |= FP_UF;
    }
    if sig != 0 && ftz {
        return (sign << (nbits - 1), FP_UF | FP_NX);
    }
    ((sign << (nbits - 1)) | sig as u64, flags)
}
fn fp_zero(fmt: u32, sign: u64) -> u64 {
    fp_box(fmt, sign << (fp_fmt(fmt).4 - 1))
}
fn fp_inf(fmt: u32, sign: u64) -> u64 {
    let (p, _, _, _, nbits) = fp_fmt(fmt);
    fp_box(fmt, (sign << (nbits - 1)) | (((1u64 << (nbits - p)) - 1) << (p - 1)))
}
fn fp_nan(fmt: u32) -> u64 {
    fp_box(fmt, if fmt == 0 { 0x7FC0_0000 } else { 0x7FF8_0000_0000_0000 })
}
fn snan(x: &Fp) -> bool {
    x.kind == FpKind::Nan && !x.quiet
}

/// Signed sum of two mantissa/exponent terms, truncated to 120 bits
/// with sticky. Returns (sign, mant, exp, sticky) or None for exact 0.
fn add_terms(sa: u64, ma: u128, ea: i32, sb: u64, mb: u128, eb: i32) -> Option<(u64, u128, i32, bool)> {
    if ma == 0 && mb == 0 {
        return None;
    }
    if ma == 0 {
        return Some((sb, mb, eb, false));
    }
    if mb == 0 {
        return Some((sa, ma, ea, false));
    }
    let top_a = ea + (128 - ma.leading_zeros() as i32);
    let top_b = eb + (128 - mb.leading_zeros() as i32);
    // Exact alignment when it fits in 120 bits (always the case when
    // cancellation could make the result tiny); otherwise one term
    // dominates by >2^14 and truncating the other into sticky is safe.
    let exact_target = ea.min(eb);
    let target = if top_a.max(top_b) - exact_target <= 120 {
        exact_target
    } else {
        top_a.max(top_b) - 120
    };
    let mut sticky_sign: Option<u64> = None;
    let mut term = |sign: u64, m: u128, e: i32| -> i128 {
        if m == 0 {
            return 0;
        }
        let sh = e - target;
        let v: u128 = if sh >= 0 {
            m << (sh as u32)
        } else {
            let s = (-sh) as u32;
            let lost = if s >= 128 {
                m != 0
            } else {
                m & ((1u128 << s) - 1) != 0
            };
            if lost {
                sticky_sign = Some(sign);
            }
            if s >= 128 {
                0
            } else {
                m >> s
            }
        };
        if sign != 0 {
            -(v as i128)
        } else {
            v as i128
        }
    };
    let total = term(sa, ma, ea) + term(sb, mb, eb);
    if total == 0 {
        // With the target choice above, truncation cannot produce a
        // spurious zero: this is exact cancellation (or both zero).
        debug_assert!(sticky_sign.is_none());
        return None;
    }
    let sign = if total < 0 { 1 } else { 0 };
    let mut mant = total.unsigned_abs();
    let mut sticky = false;
    if let Some(ss) = sticky_sign {
        sticky = true;
        if ss != sign {
            // magnitude = mant*2^target - eps, 0 < eps < 2^target
            mant -= 1;
        }
    }
    Some((sign, mant, target, sticky))
}

fn fp_addsub(fmt: u32, a: Fp, b: Fp, rm: u32, ftz: bool) -> (u64, u64) {
    if a.kind == FpKind::Nan || b.kind == FpKind::Nan {
        return (fp_nan(fmt), if snan(&a) || snan(&b) { FP_NV } else { 0 });
    }
    if a.kind == FpKind::Inf || b.kind == FpKind::Inf {
        if a.kind == FpKind::Inf && b.kind == FpKind::Inf && a.sign != b.sign {
            return (fp_nan(fmt), FP_NV);
        }
        let inf = if a.kind == FpKind::Inf { a } else { b };
        return (fp_inf(fmt, inf.sign), 0);
    }
    if a.kind == FpKind::Zero && b.kind == FpKind::Zero {
        let mut sign = a.sign & b.sign;
        if rm == 2 && a.sign != b.sign {
            sign = 1;
        }
        return (fp_zero(fmt, sign), 0);
    }
    match add_terms(a.sign, a.mant as u128, a.exp, b.sign, b.mant as u128, b.exp) {
        None => (fp_zero(fmt, if rm == 2 { 1 } else { 0 }), 0),
        Some((sign, mant, exp, sticky)) => {
            let (bits, flags) = fp_round(fmt, sign, mant, exp, sticky, rm, ftz);
            (fp_box(fmt, bits), flags)
        }
    }
}
fn fp_mul(fmt: u32, a: Fp, b: Fp, rm: u32, ftz: bool) -> (u64, u64) {
    let invalid = (a.kind == FpKind::Inf && b.kind == FpKind::Zero)
        || (b.kind == FpKind::Inf && a.kind == FpKind::Zero);
    if a.kind == FpKind::Nan || b.kind == FpKind::Nan {
        return (
            fp_nan(fmt),
            if snan(&a) || snan(&b) || invalid { FP_NV } else { 0 },
        );
    }
    let sign = a.sign ^ b.sign;
    if a.kind == FpKind::Inf || b.kind == FpKind::Inf {
        if invalid {
            return (fp_nan(fmt), FP_NV);
        }
        return (fp_inf(fmt, sign), 0);
    }
    if a.kind == FpKind::Zero || b.kind == FpKind::Zero {
        return (fp_zero(fmt, sign), 0);
    }
    let (bits, flags) = fp_round(
        fmt,
        sign,
        a.mant as u128 * b.mant as u128,
        a.exp + b.exp,
        false,
        rm,
        ftz,
    );
    (fp_box(fmt, bits), flags)
}
fn fp_div(fmt: u32, a: Fp, b: Fp, rm: u32, ftz: bool) -> (u64, u64) {
    if a.kind == FpKind::Nan || b.kind == FpKind::Nan {
        return (fp_nan(fmt), if snan(&a) || snan(&b) { FP_NV } else { 0 });
    }
    let sign = a.sign ^ b.sign;
    if a.kind == FpKind::Inf && b.kind == FpKind::Inf {
        return (fp_nan(fmt), FP_NV);
    }
    if a.kind == FpKind::Zero && b.kind == FpKind::Zero {
        return (fp_nan(fmt), FP_NV);
    }
    if a.kind == FpKind::Inf {
        return (fp_inf(fmt, sign), 0);
    }
    if b.kind == FpKind::Inf || a.kind == FpKind::Zero {
        return (fp_zero(fmt, sign), 0);
    }
    if b.kind == FpKind::Zero {
        return (fp_inf(fmt, sign), FP_DZ);
    }
    // Scale so the quotient carries >=56 bits (guard+sticky exact
    // even for subnormal dividends); numerator stays <=109 bits.
    let ba = 64 - a.mant.leading_zeros() as i32;
    let bb = 64 - b.mant.leading_zeros() as i32;
    let scale = (56 + bb - ba).max(0);
    let num = (a.mant as u128) << (scale as u32);
    let quot = num / b.mant as u128;
    let rem = num % b.mant as u128;
    let (bits, flags) = fp_round(fmt, sign, quot, a.exp - b.exp - scale, rem != 0, rm, ftz);
    (fp_box(fmt, bits), flags)
}
fn isqrt(n: u128) -> u128 {
    if n < 2 {
        return n;
    }
    let mut x: u128 = 1 << ((128 - n.leading_zeros() + 1) / 2);
    loop {
        let y = (x + n / x) / 2;
        if y >= x {
            return x;
        }
        x = y;
    }
}
fn fp_sqrt(fmt: u32, a: Fp, rm: u32, ftz: bool) -> (u64, u64) {
    if a.kind == FpKind::Nan {
        return (fp_nan(fmt), if a.quiet { 0 } else { FP_NV });
    }
    if a.kind == FpKind::Zero {
        return (fp_zero(fmt, a.sign), 0);
    }
    if a.sign != 0 {
        return (fp_nan(fmt), FP_NV);
    }
    if a.kind == FpKind::Inf {
        return (fp_inf(fmt, 0), 0);
    }
    let (mut mant, mut exp) = (a.mant as u128, a.exp);
    if exp % 2 != 0 {
        mant <<= 1;
        exp -= 1;
    }
    // Scale so the root carries >=56 bits even for subnormal inputs;
    // radicand stays <=~112 bits.
    let bl = 128 - mant.leading_zeros() as i32;
    let scale = (56 - (bl + 1) / 2).max(0);
    let radicand = mant << (2 * scale as u32);
    let root = isqrt(radicand);
    let sticky = root * root != radicand;
    let (bits, flags) = fp_round(fmt, 0, root, exp / 2 - scale, sticky, rm, ftz);
    (fp_box(fmt, bits), flags)
}
fn fp_fma(fmt: u32, a: Fp, b: Fp, c: Fp, variant: u32, rm: u32, ftz: bool) -> (u64, u64) {
    let prod_sign = a.sign ^ b.sign ^ if variant >= 2 { 1 } else { 0 };
    let c_sign = c.sign ^ if variant % 2 != 0 { 1 } else { 0 };
    let any_snan = snan(&a) || snan(&b) || snan(&c);
    let prod_invalid = (a.kind == FpKind::Inf && b.kind == FpKind::Zero)
        || (b.kind == FpKind::Inf && a.kind == FpKind::Zero);
    if a.kind == FpKind::Nan || b.kind == FpKind::Nan || c.kind == FpKind::Nan || prod_invalid {
        return (
            fp_nan(fmt),
            if any_snan || prod_invalid { FP_NV } else { 0 },
        );
    }
    let prod_inf = a.kind == FpKind::Inf || b.kind == FpKind::Inf;
    if prod_inf || c.kind == FpKind::Inf {
        if prod_inf && c.kind == FpKind::Inf && prod_sign != c_sign {
            return (fp_nan(fmt), FP_NV);
        }
        return (fp_inf(fmt, if prod_inf { prod_sign } else { c_sign }), 0);
    }
    let prod_mant = a.mant as u128 * b.mant as u128;
    let prod_exp = a.exp + b.exp;
    if prod_mant == 0 && c.kind == FpKind::Zero {
        let mut sign = prod_sign & c_sign;
        if rm == 2 && prod_sign != c_sign {
            sign = 1;
        }
        return (fp_zero(fmt, sign), 0);
    }
    match add_terms(prod_sign, prod_mant, prod_exp, c_sign, c.mant as u128, c.exp) {
        None => (fp_zero(fmt, if rm == 2 { 1 } else { 0 }), 0),
        Some((sign, mant, exp, sticky)) => {
            let (bits, flags) = fp_round(fmt, sign, mant, exp, sticky, rm, ftz);
            (fp_box(fmt, bits), flags)
        }
    }
}
fn fp_compare(a: &Fp, b: &Fp) -> Option<i32> {
    if a.kind == FpKind::Nan || b.kind == FpKind::Nan {
        return None;
    }
    fn mag(x: &Fp) -> (u32, i32, u64) {
        match x.kind {
            FpKind::Inf => (2, 0, 0),
            FpKind::Zero => (0, 0, 0),
            _ => {
                let bl = 64 - x.mant.leading_zeros() as i32;
                (1, x.exp + bl, x.mant << (64 - bl as u32))
            }
        }
    }
    let (ma, mb) = (mag(a), mag(b));
    if ma.0 == 0 && mb.0 == 0 {
        return Some(0);
    }
    if a.sign != b.sign {
        return Some(if a.sign != 0 { -1 } else { 1 });
    }
    if ma == mb {
        return Some(0);
    }
    let less = ma < mb;
    Some(if less != (a.sign != 0) { -1 } else { 1 })
}
fn fp_to_int(_fmt: u32, a: Fp, width: u32, signed: bool, rm: u32, ftz: bool) -> (u64, u64) {
    let lo: i128 = if signed { -(1i128 << (width - 1)) } else { 0 };
    let hi: i128 = if signed {
        (1i128 << (width - 1)) - 1
    } else {
        (1i128 << width) - 1
    };
    let finish = |v: i128, flags: u64| -> (u64, u64) {
        let v = if width == 32 {
            s32(v as u64) as u64
        } else {
            v as u64
        };
        (v, flags)
    };
    if a.kind == FpKind::Nan {
        return finish(hi, FP_NV);
    }
    if a.kind == FpKind::Inf {
        return finish(if a.sign == 0 { hi } else { lo }, FP_NV);
    }
    let a = fp_flush(a, ftz);
    if a.kind == FpKind::Zero {
        return finish(0, 0);
    }
    let (mant, exp) = (a.mant as u128, a.exp);
    let (mut mag, inexact, guard, sticky_bit);
    if exp >= 0 {
        if exp > 70 {
            return finish(if a.sign == 0 { hi } else { lo }, FP_NV);
        }
        mag = mant << (exp as u32);
        inexact = false;
        guard = 0;
        sticky_bit = false;
    } else {
        let shift = (-exp) as u32;
        mag = if shift >= 128 { 0 } else { mant >> shift };
        guard = if (1..=128).contains(&shift) {
            ((mant >> (shift - 1)) & 1) as u64
        } else {
            0
        };
        let below = if shift > 1 {
            if shift - 1 >= 128 {
                mant != 0
            } else {
                mant & ((1u128 << (shift - 1)) - 1) != 0
            }
        } else {
            false
        };
        inexact = guard != 0 || below;
        sticky_bit = below;
    }
    let inc = match rm {
        0 => guard != 0 && (sticky_bit || mag & 1 != 0),
        4 => guard != 0,
        1 => false,
        3 => a.sign == 0 && inexact,
        _ => a.sign != 0 && inexact,
    };
    if inc {
        mag += 1;
    }
    let value: i128 = if a.sign != 0 {
        -(mag as i128)
    } else {
        mag as i128
    };
    if value > hi {
        return finish(hi, FP_NV);
    }
    if value < lo {
        return finish(lo, FP_NV);
    }
    finish(value, if inexact { FP_NX } else { 0 })
}
fn fp_from_int(fmt: u32, value: i128, rm: u32, ftz: bool) -> (u64, u64) {
    let sign = if value < 0 { 1 } else { 0 };
    let (bits, flags) = fp_round(fmt, sign, value.unsigned_abs(), 0, false, rm, ftz);
    (fp_box(fmt, bits), flags)
}
fn fp_convert(dst: u32, src: u32, a: Fp, rm: u32, ftz: bool) -> (u64, u64) {
    let _ = src;
    if a.kind == FpKind::Nan {
        return (fp_nan(dst), if a.quiet { 0 } else { FP_NV });
    }
    if a.kind == FpKind::Inf {
        return (fp_inf(dst, a.sign), 0);
    }
    let a = fp_flush(a, ftz);
    if a.kind == FpKind::Zero {
        return (fp_zero(dst, a.sign), 0);
    }
    let (bits, flags) = fp_round(dst, a.sign, a.mant as u128, a.exp, false, rm, ftz);
    (fp_box(dst, bits), flags)
}
fn fp_class(a: &Fp) -> u64 {
    match a.kind {
        FpKind::Nan => 1 << if a.quiet { 9 } else { 8 },
        FpKind::Inf => 1 << if a.sign != 0 { 0 } else { 7 },
        FpKind::Zero => 1 << if a.sign != 0 { 3 } else { 4 },
        FpKind::Finite => {
            if a.subnormal {
                1 << if a.sign != 0 { 2 } else { 5 }
            } else {
                1 << if a.sign != 0 { 1 } else { 6 }
            }
        }
    }
}
fn fp_minmax(fmt: u32, a: Fp, b: Fp, want_max: bool) -> (u64, u64) {
    let mut flags = 0;
    if snan(&a) || snan(&b) {
        flags |= FP_NV;
    }
    if a.kind == FpKind::Nan && b.kind == FpKind::Nan {
        return (fp_nan(fmt), flags);
    }
    if a.kind == FpKind::Nan {
        return (fp_box(fmt, b.raw), flags);
    }
    if b.kind == FpKind::Nan {
        return (fp_box(fmt, a.raw), flags);
    }
    let cmp = fp_compare(&a, &b).unwrap();
    if cmp == 0 {
        if a.kind == FpKind::Zero && a.sign != b.sign {
            return (fp_zero(fmt, if want_max { 0 } else { 1 }), flags);
        }
        return (fp_box(fmt, a.raw), flags);
    }
    let pick_a = if want_max { cmp > 0 } else { cmp < 0 };
    (fp_box(fmt, if pick_a { a.raw } else { b.raw }), flags)
}

// ---------------------------------------------------------------------------
// SoC register decode (DECISIONS #17/#19/#20/#24-#28): returns
// (readable, writable) or None. Mirrors golden `soc_register`.
// ---------------------------------------------------------------------------
fn in_win(pa: u64, base: u64, size: u64) -> bool {
    pa >= base && pa < base + size
}
fn soc_register(pa: u64) -> Option<(bool, bool)> {
    let rw = Some((true, true));
    let ro = Some((true, false));
    let wo = Some((false, true));
    match pa {
        UART_DATA => return rw,
        UART_STATUS => return ro,
        _ => {}
    }
    if in_win(pa, BOOTROM_BASE, BOOTROM_SIZE) {
        return ro;
    }
    // DDR discovery
    if matches!(pa, 0x1000_7000 | 0x1000_7008 | 0x1000_7010) {
        return ro;
    }
    // Display
    if (DISP_BASE..=DISP_BASE + 0x38).contains(&pa) && pa % 8 == 0 {
        return rw;
    }
    if matches!(pa, 0x1000_8040 | 0x1000_8048 | 0x1000_8050) {
        return ro;
    }
    // Ethernet
    if matches!(
        pa,
        0x1000_9000 | 0x1000_9008 | 0x1000_9010 | 0x1000_9018 | 0x1000_9020 | 0x1000_9028
    ) {
        return rw;
    }
    if matches!(pa, 0x1000_9030 | 0x1000_9040) {
        return wo;
    }
    if matches!(
        pa,
        0x1000_9038 | 0x1000_9048 | 0x1000_9050 | 0x1000_9058 | 0x1000_9060 | 0x1000_9068
            | 0x1000_9070 | 0x1000_9078 | 0x1000_9080
    ) {
        return ro;
    }
    if in_win(pa, ETH_TX_BUF, 2048) {
        return rw;
    }
    if in_win(pa, ETH_RX_BUF, 2048) {
        return ro;
    }
    // Audio
    if matches!(
        pa,
        0x1000_B000 | 0x1000_B008 | 0x1000_B010 | 0x1000_B018 | 0x1000_B020 | 0x1000_B028
            | 0x1000_B040
    ) {
        return rw;
    }
    if pa == 0x1000_B030 {
        return wo;
    }
    if matches!(
        pa,
        0x1000_B038 | 0x1000_B048 | 0x1000_B050 | 0x1000_B058 | 0x1000_B060 | 0x1000_B068
            | 0x1000_B070
    ) {
        return ro;
    }
    if in_win(pa, AUDIO_BUF, 2048) {
        return rw;
    }
    // Accelerators (#35): device regs + common tail at +0x80.
    for (base, dev_last) in [(INF_BASE, 0x40u64), (BLIT_BASE, 0x48u64)] {
        let off = pa.wrapping_sub(base);
        if pa >= base && off <= dev_last && off % 8 == 0 {
            return rw;
        }
        if pa >= base && matches!(off, 0x88 | 0x90 | 0xA0) {
            return rw;
        }
        if pa >= base && matches!(off, 0x80 | 0x98 | 0xA8 | 0xB0) {
            return ro;
        }
    }
    // Timer
    if pa == MTIME {
        return rw;
    }
    if pa == MTIME_FREQ {
        return ro;
    }
    if (TIMER_BASE + 0x10..TIMER_BASE + 0x30).contains(&pa) && pa % 8 == 0 {
        return rw; // msip[0..4]
    }
    if (TIMER_BASE + 0x40..TIMER_BASE + 0x60).contains(&pa) && pa % 8 == 0 {
        return rw; // mtimecmp[0..4]
    }
    // GPIO
    if matches!(pa, 0x1000_2000 | 0x1000_2008 | 0x1000_2018) {
        return rw;
    }
    if matches!(pa, 0x1000_2010 | 0x1000_2020) {
        return ro;
    }
    if matches!(pa, 0x1000_2028 | 0x1000_2030) {
        return wo;
    }
    // PLIC
    if pa == PLIC_BASE || pa == PLIC_BASE + 0x100 {
        return ro;
    }
    if (PLIC_BASE + 8..PLIC_BASE + 0x100).contains(&pa) && pa % 8 == 0 {
        return rw; // priority[1..32]
    }
    for c in 0..4u64 {
        let base = PLIC_BASE + 0x1000 + 0x40 * c;
        if matches!(pa, x if x == base || x == base + 8 || x == base + 0x10) {
            return rw;
        }
    }
    // SD
    if pa == SD_BASE {
        return wo;
    }
    if matches!(pa, 0x1000_5008 | 0x1000_5010 | 0x1000_5018 | 0x1000_5028) {
        return rw;
    }
    if pa == 0x1000_5020 {
        return ro;
    }
    if in_win(pa, SD_BUFFER, SD_BLOCK_SIZE as u64) {
        return rw;
    }
    // PS/2 ports
    for port in 0..2u64 {
        let base = PS2_BASE + 0x100 * port;
        if pa == base || pa == base + 8 {
            return rw; // data, status
        }
        if pa == base + 0x10 {
            return ro; // count
        }
        if pa == base + 0x18 || pa == base + 0x20 {
            return rw;
        }
    }
    None
}

// CSR indices.
const CSR_FCSR: usize = 0;
const CSR_SSTATUS: usize = 1;
const CSR_SIE: usize = 2;
const CSR_STVEC: usize = 3;
const CSR_SSCRATCH: usize = 4;
const CSR_SEPC: usize = 5;
const CSR_SCAUSE: usize = 6;
const CSR_STVAL: usize = 7;
const CSR_SIP: usize = 8;
const CSR_STIMECMP: usize = 9;
const CSR_PTBR: usize = 10;
const CSR_PMPCFG0: usize = 11;
const CSR_PMPADDR0: usize = 12; // ..+8
const CSR_CYCLE: usize = 20;
const CSR_TIME: usize = 21;
const CSR_INSTRET: usize = 22;
const CSR_HARTID: usize = 23;
const CSR_SARCH: usize = 24;
const CSR_PERF0: usize = 25; // 0xC03..=0xC0A perf counters (#38), read zero
const NCSR: usize = 33;

fn csr_by_num(num: u64) -> Option<usize> {
    Some(match num {
        0x003 => CSR_FCSR,
        0x100 => CSR_SSTATUS,
        0x104 => CSR_SIE,
        0x105 => CSR_STVEC,
        0x140 => CSR_SSCRATCH,
        0x141 => CSR_SEPC,
        0x142 => CSR_SCAUSE,
        0x143 => CSR_STVAL,
        0x144 => CSR_SIP,
        0x14D => CSR_STIMECMP,
        0x180 => CSR_PTBR,
        0x3A0 => CSR_PMPCFG0,
        0x3B0..=0x3B7 => CSR_PMPADDR0 + (num - 0x3B0) as usize,
        0xC00 => CSR_CYCLE,
        0xC01 => CSR_TIME,
        0xC02 => CSR_INSTRET,
        0xC03..=0xC0A => CSR_PERF0 + (num - 0xC03) as usize,
        0xF14 => CSR_HARTID,
        0xF15 => CSR_SARCH,
        _ => return None,
    })
}
fn csr_read_only(idx: usize) -> bool {
    matches!(idx, CSR_CYCLE | CSR_TIME | CSR_INSTRET | CSR_HARTID | CSR_SARCH)
        || idx >= CSR_PERF0
}
fn csr_u_accessible(idx: usize) -> bool {
    matches!(
        idx,
        CSR_FCSR | CSR_CYCLE | CSR_TIME | CSR_INSTRET | CSR_HARTID | CSR_SARCH
    ) || idx >= CSR_PERF0
}

#[derive(Clone, Copy)]
struct TlbEnt {
    vpn: u64,
    level: u32,
    asid: u64,
    ppn: u64,
    flags: u64,
}

#[derive(Clone, Copy)]
struct DispLatched {
    fb: u64,
    row: u64,
    stride: u64,
    visible: u64,
    period: u64,
}
#[derive(Clone, Copy)]
struct AudioLatched {
    format: u64,
    total: u64,
    watermark: u64,
    remain: u64,
}

pub struct Cpu {
    pub mem: Vec<u8>,
    pub mem_size: u64,
    pub regs: [u64; 32],
    pub vregs: [u128; 32],
    pub kregs: [u64; 8],
    pub pc: u64,
    pub mode: Mode,
    pub dispatch_traps: bool,
    pub csrs: [u64; NCSR],
    reservation: Option<u64>,
    itlb: [Option<TlbEnt>; TLB_N],
    dtlb: [Option<TlbEnt>; TLB_N],
    itlb_rr: usize,
    dtlb_rr: usize,
    pub instret: u64,
    /// Commit trace (pc, rd, value); rd=32+vd v-write (128-bit),
    /// 64+kd mask write, -1 store. Only recorded when `trace_on`.
    pub trace: Vec<(u64, i32, u128)>,
    pub trace_on: bool,
    pub uart_out: Vec<u8>,
    pub uart_in: VecDeque<u8>,
    /// Externally injected interrupt bits (IRQ numbers), as in the
    /// golden model's `pending_interrupts` set.
    pub pending_interrupts: [bool; 16],
    pub trap_count: u64,
    /// Diagnostics (not architectural): traps by cause code
    /// (exceptions 0..16, interrupts 16+code), PLIC claims by
    /// source, display CTRL enable/disable writes, last exception.
    pub trap_by_cause: [u64; 32],
    pub plic_claims: [u64; 32],
    pub disp_enable_writes: u64,
    pub disp_disable_writes: u64,
    pub last_exception: (u64, u64, u64),
    /// Write watchpoint (addr, len): diagnostic only.
    pub watch: Option<(u64, u64)>,
    pub watch_hits: Vec<String>,
    pub watch_hit_count: u64,
    pub first_exceptions: Vec<String>,
    pub mtime: u64,
    pub msip: [u64; 4],
    pub soc_mtimecmp: [u64; 4],
    pub gpio_out: u64,
    pub gpio_oe: u64,
    pub gpio_irq_mask: u64,
    pub gpio_in: u64,
    pub plic_priority: [u64; 32],
    pub plic_enable: [u64; 4],
    pub plic_threshold: [u64; 4],
    plic_claimed_by: [Option<usize>; 32],
    pub sd_present: bool,
    pub sd_blocks: u64,
    pub sd_card: Vec<u8>,
    sd_buf: Vec<u8>,
    sd_lba: u64,
    sd_irq_enable: u64,
    sd_clk_div: u64,
    sd_ready: bool,
    sd_done: bool,
    sd_error: bool,
    sd_err: u64,
    sd_r1: u64,
    sd_last_cmd: u64,
    ps2_fifo: [VecDeque<u8>; 2],
    ps2_overflow: [bool; 2],
    ps2_irq_enable: [u64; 2],
    ps2_enable: [u64; 2],
    pub ps2_out: [Vec<u8>; 2],
    pub disp_ctrl: u64,
    pub disp_fb_base: u64,
    pub disp_width: u64,
    pub disp_height: u64,
    pub disp_stride: u64,
    pub disp_format: u64,
    pub disp_period: u64,
    pub disp_frame_count: u64,
    pub disp_frame_hash: u64,
    disp_vsync: bool,
    disp_error: bool,
    disp_active: bool,
    disp_latched: Option<DispLatched>,
    disp_tick_in_frame: u64,
    disp_scan_idx: u64,
    disp_scan_row: u64,
    disp_scan_col: u64,
    disp_hash_work: u32,
    eth_ctrl: u64,
    eth_irq_enable: u64,
    eth_mac: [u8; 6],
    eth_tx_buf: Vec<u8>,
    eth_rx_buf: Vec<u8>,
    eth_tx_len: u64,
    eth_rx_len: u64,
    eth_rx_ready: bool,
    eth_tx_done: bool,
    eth_error: bool,
    pub eth_link_up: bool,
    eth_tx_frames: u64,
    eth_rx_frames: u64,
    eth_tx_errors: u64,
    eth_rx_errors: u64,
    eth_rx_filtered: u64,
    eth_rx_overflow: u64,
    pub eth_out: Vec<Vec<u8>>,
    audio_irq_enable: u64,
    audio_rate: u64,
    audio_format: u64,
    audio_total: u64,
    audio_watermark: u64,
    audio_buf: Vec<u8>,
    audio_level: u64,
    audio_head: u64,
    audio_tail: u64,
    audio_running: bool,
    audio_done: bool,
    audio_underrun: bool,
    audio_error: bool,
    audio_played: u64,
    audio_underruns: u64,
    audio_errors: u64,
    pub audio_out: Vec<u8>,
    audio_latched: Option<AudioLatched>,
    pub accel: [Accel; 2],
}

/// Accelerator register/ring state (DECISIONS #35); [inference,
/// blitter].  `regs` is indexed by register offset / 8.
#[derive(Clone, Copy, Default)]
pub struct Accel {
    pub ctrl: u64,
    pub done: bool,
    pub error: bool,
    pub err: u64,
    pub ring_base: u64,
    pub ring_size: u64,
    pub ring_head: u64,
    pub ring_tail: u64,
    pub completed: u64,
    pub errors: u64,
    pub regs: [u64; 16],
}

pub struct Config {
    pub mem_size: u64,
    pub pc: u64,
    pub dispatch_traps: bool,
    pub uart_in: Vec<u8>,
    pub gpio_in: u64,
    pub sd_present: bool,
    pub sd_blocks: u64,
    pub sd_card: Option<Vec<u8>>,
    pub ps2_kbd_in: Vec<u8>,
    pub ps2_mouse_in: Vec<u8>,
    pub eth_rx_frames: Vec<Vec<u8>>,
    pub eth_link_up: bool,
}
impl Default for Config {
    fn default() -> Self {
        Config {
            mem_size: RAM_SIZE_DEFAULT,
            pc: BOOTROM_BASE,
            dispatch_traps: false,
            uart_in: Vec::new(),
            gpio_in: 0,
            sd_present: true,
            sd_blocks: SD_DEFAULT_BLOCKS,
            sd_card: None,
            ps2_kbd_in: Vec::new(),
            ps2_mouse_in: Vec::new(),
            eth_rx_frames: Vec::new(),
            eth_link_up: true,
        }
    }
}

impl Cpu {
    pub fn new(cfg: Config) -> Cpu {
        let sd_card = match cfg.sd_card {
            None => {
                let mut card = vec![0u8; (cfg.sd_blocks as usize) * SD_BLOCK_SIZE];
                for lba in 0..cfg.sd_blocks {
                    for off in 0..SD_BLOCK_SIZE as u64 {
                        card[(lba as usize) * SD_BLOCK_SIZE + off as usize] =
                            sd_pattern_byte(lba, off);
                    }
                }
                card
            }
            Some(mut c) => {
                c.truncate((cfg.sd_blocks as usize) * SD_BLOCK_SIZE);
                c.resize((cfg.sd_blocks as usize) * SD_BLOCK_SIZE, 0);
                c
            }
        };
        let mut csrs = [0u64; NCSR];
        csrs[CSR_STIMECMP] = MASK64;
        csrs[CSR_SARCH] = SARCH;
        let mut cpu = Cpu {
            mem: vec![0u8; cfg.mem_size as usize],
            mem_size: cfg.mem_size,
            regs: [0; 32],
            vregs: [0; 32],
            kregs: [0xFFFF, 0, 0, 0, 0, 0, 0, 0],
            pc: cfg.pc,
            mode: Mode::S,
            dispatch_traps: cfg.dispatch_traps,
            csrs,
            reservation: None,
            itlb: [None; TLB_N],
            dtlb: [None; TLB_N],
            itlb_rr: 0,
            dtlb_rr: 0,
            instret: 0,
            trace: Vec::new(),
            trace_on: false,
            uart_out: Vec::new(),
            uart_in: cfg.uart_in.into_iter().collect(),
            pending_interrupts: [false; 16],
            trap_count: 0,
            trap_by_cause: [0; 32],
            plic_claims: [0; 32],
            disp_enable_writes: 0,
            disp_disable_writes: 0,
            last_exception: (u64::MAX, 0, 0),
            watch: None,
            watch_hits: Vec::new(),
            watch_hit_count: 0,
            first_exceptions: Vec::new(),
            mtime: 0,
            msip: [0; 4],
            soc_mtimecmp: [MASK64; 4],
            gpio_out: 0,
            gpio_oe: 0,
            gpio_irq_mask: 0,
            gpio_in: cfg.gpio_in & 0xFFFF_FFFF,
            plic_priority: [0; 32],
            plic_enable: [0; 4],
            plic_threshold: [0; 4],
            plic_claimed_by: [None; 32],
            sd_present: cfg.sd_present,
            sd_blocks: cfg.sd_blocks,
            sd_card,
            sd_buf: vec![0u8; SD_BLOCK_SIZE],
            sd_lba: 0,
            sd_irq_enable: 0,
            sd_clk_div: 0,
            sd_ready: false,
            sd_done: false,
            sd_error: false,
            sd_err: 0,
            sd_r1: 0xFF,
            sd_last_cmd: 0,
            ps2_fifo: [VecDeque::new(), VecDeque::new()],
            ps2_overflow: [false; 2],
            ps2_irq_enable: [0; 2],
            ps2_enable: [1; 2],
            ps2_out: [Vec::new(), Vec::new()],
            disp_ctrl: 0,
            disp_fb_base: 0x100_0000,
            disp_width: 1280,
            disp_height: 720,
            disp_stride: 1280 * 4,
            disp_format: 0,
            disp_period: 0,
            disp_frame_count: 0,
            disp_frame_hash: 0,
            disp_vsync: false,
            disp_error: false,
            disp_active: false,
            disp_latched: None,
            disp_tick_in_frame: 0,
            disp_scan_idx: 0,
            disp_scan_row: 0,
            disp_scan_col: 0,
            disp_hash_work: FNV1A32_OFFSET,
            eth_ctrl: 1,
            eth_irq_enable: 0,
            eth_mac: [0x02, 0x66, 0x34, 0x00, 0x00, 0x01],
            eth_tx_buf: vec![0u8; 2048],
            eth_rx_buf: vec![0u8; 2048],
            eth_tx_len: 0,
            eth_rx_len: 0,
            eth_rx_ready: false,
            eth_tx_done: false,
            eth_error: false,
            eth_link_up: cfg.eth_link_up,
            eth_tx_frames: 0,
            eth_rx_frames: 0,
            eth_tx_errors: 0,
            eth_rx_errors: 0,
            eth_rx_filtered: 0,
            eth_rx_overflow: 0,
            eth_out: Vec::new(),
            audio_irq_enable: 0,
            audio_rate: 48000,
            audio_format: 0,
            audio_total: 0,
            audio_watermark: 64,
            audio_buf: vec![0u8; 2048],
            audio_level: 0,
            audio_head: 0,
            audio_tail: 0,
            audio_running: false,
            audio_done: false,
            audio_underrun: false,
            audio_error: false,
            audio_played: 0,
            audio_underruns: 0,
            audio_errors: 0,
            audio_out: Vec::new(),
            audio_latched: None,
            accel: [Accel::default(); 2],
        };
        for &b in &cfg.ps2_kbd_in {
            cpu.ps2_rx(0, b);
        }
        for &b in &cfg.ps2_mouse_in {
            cpu.ps2_rx(1, b);
        }
        for frame in &cfg.eth_rx_frames {
            cpu.eth_inject(frame);
        }
        cpu
    }

    pub fn load_flat(&mut self, addr: u64, data: &[u8]) {
        let start = addr as usize;
        self.mem[start..start + data.len()].copy_from_slice(data);
    }
    pub fn load_program(&mut self, words: &[u32], base: u64) {
        for (i, w) in words.iter().enumerate() {
            let a = base as usize + 4 * i;
            self.mem[a..a + 4].copy_from_slice(&w.to_le_bytes());
        }
        self.pc = base;
    }

    // -- UART / GPIO / PS2 helpers -------------------------------------------
    fn uart_rx_ready(&self) -> bool {
        !self.uart_in.is_empty()
    }
    fn gpio_pins(&self) -> u64 {
        ((self.gpio_out & self.gpio_oe) | (self.gpio_in & !self.gpio_oe)) & 0xFFFF_FFFF
    }
    fn gpio_irq_status(&self) -> u64 {
        self.gpio_pins() & self.gpio_irq_mask
    }
    pub fn ps2_rx(&mut self, port: usize, byte: u8) {
        if self.ps2_enable[port] == 0 {
            return;
        }
        if self.ps2_fifo[port].len() >= 16 {
            self.ps2_overflow[port] = true;
        } else {
            self.ps2_fifo[port].push_back(byte);
        }
    }
    fn ps2_status(&self, port: usize) -> u64 {
        let mut st = 2u64;
        if !self.ps2_fifo[port].is_empty() {
            st |= 1;
        }
        if self.ps2_overflow[port] {
            st |= 4;
        }
        st
    }

    // -- Display --------------------------------------------------------------
    fn disp_bpp(&self) -> Option<u64> {
        match self.disp_format {
            0 => Some(4),
            1 => Some(2),
            _ => None,
        }
    }
    fn disp_mode_valid(&self) -> bool {
        let bpp = match self.disp_bpp() {
            Some(b) => b,
            None => return false,
        };
        if !(16..=1920).contains(&self.disp_width) || !(16..=1200).contains(&self.disp_height) {
            return false;
        }
        let row = self.disp_width * bpp;
        if row > self.disp_stride || self.disp_stride > 16384 {
            return false;
        }
        if self.disp_fb_base & 7 != 0 {
            return false;
        }
        let end = self.disp_fb_base as u128
            + self.disp_stride as u128 * (self.disp_height as u128 - 1)
            + row as u128;
        end <= self.mem_size as u128
    }
    fn disp_status(&self) -> u64 {
        let mut st = 0;
        if self.disp_active {
            st |= 1;
        }
        if self.disp_vsync {
            st |= 2;
        }
        if self.disp_mode_valid() {
            st |= 4;
        }
        if self.disp_error {
            st |= 8;
        }
        st
    }
    fn disp_latch(&mut self) {
        if !self.disp_mode_valid() {
            self.disp_active = false;
            self.disp_latched = None;
            self.disp_error = true;
            return;
        }
        let row = self.disp_width * self.disp_bpp().unwrap();
        let visible = row * self.disp_height;
        self.disp_latched = Some(DispLatched {
            fb: self.disp_fb_base,
            row,
            stride: self.disp_stride,
            visible,
            period: if self.disp_period != 0 {
                self.disp_period
            } else {
                visible
            },
        });
        self.disp_active = true;
        self.disp_tick_in_frame = 0;
        self.disp_scan_idx = 0;
        self.disp_scan_row = 0;
        self.disp_scan_col = 0;
        self.disp_hash_work = FNV1A32_OFFSET;
    }
    fn disp_tick(&mut self, mut n: u64) {
        while n > 0 && self.disp_active {
            let lat = self.disp_latched.unwrap();
            let step = n.min(lat.period - self.disp_tick_in_frame);
            if self.disp_scan_idx < lat.visible {
                let chunk = step.min(lat.visible - self.disp_scan_idx);
                // Hash visible bytes row-wise (stride padding
                // skipped). Row/col tracked incrementally: this
                // runs once per retired instruction, so a div/mod
                // per byte (the old form) halved emulator MIPS
                // whenever scanout was on (19 Dec 2026).
                let mut left = chunk;
                let mut h = self.disp_hash_work;
                while left > 0 {
                    let take = (lat.row - self.disp_scan_col).min(left);
                    let addr = (lat.fb
                        + self.disp_scan_row * lat.stride
                        + self.disp_scan_col) as usize;
                    h = fnv1a32(&self.mem[addr..addr + take as usize], h);
                    left -= take;
                    self.disp_scan_col += take;
                    if self.disp_scan_col >= lat.row {
                        self.disp_scan_col = 0;
                        self.disp_scan_row += 1;
                    }
                }
                self.disp_hash_work = h;
                self.disp_scan_idx += chunk;
                self.disp_tick_in_frame += chunk;
                n -= chunk;
            } else {
                self.disp_tick_in_frame += step;
                n -= step;
            }
            if self.disp_tick_in_frame >= lat.period {
                self.disp_frame_count = self.disp_frame_count.wrapping_add(1);
                self.disp_vsync = true;
                if self.disp_scan_idx >= lat.visible {
                    self.disp_frame_hash = self.disp_hash_work as u64;
                } else {
                    self.disp_error = true;
                }
                if self.disp_ctrl & 1 != 0 {
                    self.disp_latch();
                } else {
                    self.disp_active = false;
                }
            }
        }
    }
    /// Visible framebuffer bytes of the latched (or configured) frame.
    pub fn disp_frame_bytes(&self) -> Vec<u8> {
        let (fb, row, stride, rows) = match self.disp_latched {
            Some(lat) => (lat.fb, lat.row, lat.stride, lat.visible / lat.row),
            None => {
                if !self.disp_mode_valid() {
                    return Vec::new();
                }
                (
                    self.disp_fb_base,
                    self.disp_width * self.disp_bpp().unwrap(),
                    self.disp_stride,
                    self.disp_height,
                )
            }
        };
        let mut out = Vec::with_capacity((row * rows) as usize);
        for r in 0..rows {
            let start = (fb + r * stride) as usize;
            out.extend_from_slice(&self.mem[start..start + row as usize]);
        }
        out
    }

    // -- Ethernet -------------------------------------------------------------
    fn eth_status(&self) -> u64 {
        let mut st = 0;
        if self.eth_link_up {
            st |= 1;
        }
        if self.eth_rx_ready {
            st |= 4;
        }
        if self.eth_tx_done {
            st |= 8;
        }
        if self.eth_error {
            st |= 16;
        }
        st
    }
    pub fn eth_inject(&mut self, wire: &[u8]) {
        if self.eth_ctrl & 1 == 0 || !self.eth_link_up || self.eth_rx_ready {
            self.eth_rx_overflow = (self.eth_rx_overflow + 1) & 0xFFFF_FFFF;
            self.eth_error = true;
            return;
        }
        let n = wire.len().min(2048);
        // Buffer-window slice-assign semantics of the golden model.
        buf_assign(&mut self.eth_rx_buf, 0, &wire[..n]);
        if !(64..=1518).contains(&wire.len())
            || wire.len() < 4
            || eth_fcs(&wire[..wire.len() - 4]) != wire[wire.len() - 4..]
        {
            self.eth_rx_errors = (self.eth_rx_errors + 1) & 0xFFFF_FFFF;
            self.eth_error = true;
            return;
        }
        let dst = &wire[..6];
        if dst != self.eth_mac && dst[0] & 1 == 0 && self.eth_ctrl & 2 == 0 {
            self.eth_rx_filtered = (self.eth_rx_filtered + 1) & 0xFFFF_FFFF;
            return;
        }
        self.eth_rx_len = (wire.len() - 4) as u64;
        self.eth_rx_ready = true;
        self.eth_rx_frames = (self.eth_rx_frames + 1) & 0xFFFF_FFFF;
    }
    fn eth_tx_go(&mut self) {
        self.eth_tx_done = true;
        if self.eth_ctrl & 1 == 0
            || !self.eth_link_up
            || !(14..=1514).contains(&self.eth_tx_len)
        {
            self.eth_tx_errors = (self.eth_tx_errors + 1) & 0xFFFF_FFFF;
            self.eth_error = true;
            return;
        }
        let frame = self.eth_tx_buf[..self.eth_tx_len as usize].to_vec();
        self.eth_out.push(eth_wire(&frame));
        self.eth_tx_frames = (self.eth_tx_frames + 1) & 0xFFFF_FFFF;
    }

    // -- Audio ----------------------------------------------------------------
    fn audio_frame_bytes(&self) -> u64 {
        let fmt = if self.audio_running {
            self.audio_latched.unwrap().format
        } else {
            self.audio_format
        };
        audio_fmt_bytes(fmt)
    }
    fn audio_capacity(&self) -> u64 {
        2048 / self.audio_frame_bytes()
    }
    fn audio_valid(&self) -> bool {
        const RATES: [u64; 9] = [8000, 11025, 16000, 22050, 32000, 44100, 48000, 88200, 96000];
        RATES.contains(&self.audio_rate)
            && self.audio_format <= 3
            && self.audio_watermark <= 2048 / audio_fmt_bytes(self.audio_format)
    }
    fn audio_low(&self) -> bool {
        self.audio_running && self.audio_level <= self.audio_latched.unwrap().watermark
    }
    fn audio_status(&self) -> u64 {
        let mut st = 0;
        if self.audio_running {
            st |= 1;
        }
        if self.audio_low() {
            st |= 2;
        }
        if self.audio_done {
            st |= 4;
        }
        if self.audio_underrun {
            st |= 8;
        }
        if self.audio_error {
            st |= 16;
        }
        if self.audio_valid() {
            st |= 32;
        }
        st
    }
    fn audio_flush(&mut self) {
        self.audio_level = 0;
        self.audio_head = 0;
        self.audio_tail = 0;
    }
    fn audio_error_event(&mut self) {
        self.audio_error = true;
        self.audio_errors = (self.audio_errors + 1) & 0xFFFF_FFFF;
    }
    fn audio_start(&mut self) {
        self.audio_done = false;
        self.audio_underrun = false;
        self.audio_error = false;
        if !self.audio_valid() {
            self.audio_done = true;
            self.audio_error_event();
            return;
        }
        self.audio_latched = Some(AudioLatched {
            format: self.audio_format,
            total: self.audio_total,
            watermark: self.audio_watermark,
            remain: self.audio_total,
        });
        self.audio_running = true;
    }
    fn audio_commit(&mut self, n: u64) {
        if n == 0 {
            return;
        }
        if n > self.audio_capacity() - self.audio_level {
            self.audio_error_event();
            return;
        }
        self.audio_tail = (self.audio_tail + n) % self.audio_capacity();
        self.audio_level += n;
    }
    fn audio_tick(&mut self, n: u64) {
        // Bulk equivalent of the golden per-frame loop: consume FIFO
        // frames, then silence+underrun, bounded by TOTAL remain.
        if !self.audio_running || n == 0 {
            return;
        }
        let lat = self.audio_latched.unwrap();
        let steps = if lat.total != 0 {
            n.min(lat.remain)
        } else {
            n
        };
        let fb = self.audio_frame_bytes();
        let cap = self.audio_capacity();
        let consume = self.audio_level.min(steps);
        let mut done_frames = 0u64;
        while done_frames < consume {
            let run = (cap - self.audio_head).min(consume - done_frames);
            let off = (self.audio_head * fb) as usize;
            let bytes = (run * fb) as usize;
            self.audio_out
                .extend_from_slice(&self.audio_buf[off..off + bytes]);
            self.audio_head = (self.audio_head + run) % cap;
            done_frames += run;
        }
        self.audio_level -= consume;
        self.audio_played = (self.audio_played + consume) & 0xFFFF_FFFF;
        let silence = steps - consume;
        if silence > 0 {
            self.audio_out
                .resize(self.audio_out.len() + (silence * fb) as usize, 0);
            self.audio_underrun = true;
            self.audio_underruns = (self.audio_underruns + silence) & 0xFFFF_FFFF;
        }
        if lat.total != 0 {
            let mut lat = lat;
            lat.remain -= steps;
            self.audio_latched = Some(lat);
            if lat.remain == 0 {
                self.audio_running = false;
                self.audio_done = true;
            }
        }
    }

    // -- Stage 8a/8b inference + blitter (DECISIONS #35) -------------
    // Mirror of golden _accel_*: jobs complete functionally at the
    // start/doorbell store (BUSY never observed), validated whole
    // before any DMA write, exact RTL raster order so overlapping
    // buffers match.  Error codes: 1 dims/mode/shift, 2 addr, 3 bad
    // descriptor op, 4 ring config, 5 stride.
    fn accel_status(&self, i: usize) -> u64 {
        let a = &self.accel[i];
        let mut st = 0u64;
        if a.done {
            st |= 1;
        }
        if a.error {
            st |= 4;
        }
        if a.ring_head != a.ring_tail {
            st |= 8;
        }
        st | ((a.err & 0xFF) << 8)
    }
    fn accel_range_ok(&self, addr: u64, len: u128) -> bool {
        addr as u128 + len <= self.mem_size as u128
    }
    fn inf_validate(&self, a: u64, b: u64, c: u64, m: u64, k: u64, n: u64, shift: u64) -> u64 {
        if m == 0 || k == 0 || n == 0 || shift > 31 {
            return 1;
        }
        if c & 3 != 0
            || !self.accel_range_ok(a, m as u128 * k as u128)
            || !self.accel_range_ok(b, k as u128 * n as u128)
            || !self.accel_range_ok(c, m as u128 * n as u128 * 4)
        {
            return 2;
        }
        0
    }
    fn blit_validate(
        &self, src: u64, dst: u64, sstride: u64, dstride: u64, w: u64, h: u64, mode: u64,
    ) -> u64 {
        if mode > 2 || w == 0 || h == 0 {
            return 1;
        }
        if dstride < w || (mode != 0 && sstride < w) {
            return 5;
        }
        let dst_len = ((h as u128 - 1) * dstride as u128 + w as u128) * 4;
        if dst & 3 != 0 || !self.accel_range_ok(dst, dst_len) {
            return 2;
        }
        if mode != 0 {
            let src_len = ((h as u128 - 1) * sstride as u128 + w as u128) * 4;
            if src & 3 != 0 || !self.accel_range_ok(src, src_len) {
                return 2;
            }
        }
        0
    }
    fn inf_execute(&mut self, a: u64, b: u64, c: u64, m: u64, k: u64, n: u64, shift: u64, relu: bool) {
        for r in 0..m {
            for col in 0..n {
                let mut acc: i64 = 0;
                for kk in 0..k {
                    let av = self.mem[(a + r * k + kk) as usize] as i8 as i64;
                    let bv = self.mem[(b + kk * n + col) as usize] as i8 as i64;
                    acc += av * bv;
                }
                let mut v = acc >> shift;
                if relu && v < 0 {
                    v = 0;
                }
                let off = (c + (r * n + col) * 4) as usize;
                self.mem[off..off + 4].copy_from_slice(&(v as i32).to_le_bytes());
            }
        }
    }
    fn blit_execute(
        &mut self, src: u64, dst: u64, sstride: u64, dstride: u64, w: u64, h: u64, mode: u64,
        alpha: u64, colour: u64,
    ) {
        for y in 0..h {
            for x in 0..w {
                let doff = (dst + (y * dstride + x) * 4) as usize;
                let px: u32 = if mode == 0 {
                    colour as u32
                } else {
                    let soff = (src + (y * sstride + x) * 4) as usize;
                    let spx = u32::from_le_bytes(self.mem[soff..soff + 4].try_into().unwrap());
                    if mode == 2 {
                        let dpx =
                            u32::from_le_bytes(self.mem[doff..doff + 4].try_into().unwrap());
                        let mut out = 0xFF00_0000u32;
                        for ch in 0..3 {
                            let v = (((spx >> (ch * 8)) & 0xFF) as u64 * alpha
                                + ((dpx >> (ch * 8)) & 0xFF) as u64 * (255 - alpha))
                                >> 8;
                            out |= (v as u32) << (ch * 8);
                        }
                        out
                    } else {
                        spx
                    }
                };
                self.mem[doff..doff + 4].copy_from_slice(&px.to_le_bytes());
            }
        }
    }
    fn accel_finish(&mut self, i: usize, err: u64) {
        let a = &mut self.accel[i];
        a.done = true;
        a.completed = a.completed.wrapping_add(1);
        if err != 0 {
            a.error = true;
            a.err = err;
            a.errors = a.errors.wrapping_add(1);
        }
    }
    fn accel_direct_start(&mut self, i: usize) {
        let r = self.accel[i].regs;
        let err = if i == 0 {
            let e = self.inf_validate(r[2], r[3], r[4], r[5], r[6], r[7], r[8] & 0xFF);
            if e == 0 {
                self.inf_execute(r[2], r[3], r[4], r[5], r[6], r[7], r[8] & 0xFF, r[8] & 0x100 != 0);
            }
            e
        } else {
            let e = self.blit_validate(r[2], r[3], r[4], r[5], r[6], r[7], r[8] & 3);
            if e == 0 {
                self.blit_execute(
                    r[2], r[3], r[4], r[5], r[6], r[7], r[8] & 3, (r[8] >> 8) & 0xFF, r[9],
                );
            }
            e
        };
        self.accel_finish(i, err);
    }
    fn accel_ring_config_ok(&self, i: usize) -> bool {
        let a = &self.accel[i];
        (2..=256).contains(&a.ring_size)
            && a.ring_size & (a.ring_size - 1) == 0
            && a.ring_base & 63 == 0
            && self.accel_range_ok(a.ring_base, a.ring_size as u128 * 64)
    }
    fn accel_drain_ring(&mut self, i: usize) {
        if self.accel[i].ctrl & 4 == 0 || self.accel[i].ring_head == self.accel[i].ring_tail {
            return;
        }
        if !self.accel_ring_config_ok(i) {
            let a = &mut self.accel[i];
            a.done = true;
            a.error = true;
            a.err = 4;
            a.errors = a.errors.wrapping_add(1);
            return;
        }
        while self.accel[i].ring_head != self.accel[i].ring_tail {
            let base = (self.accel[i].ring_base + self.accel[i].ring_head * 64) as usize;
            let mut w = [0u64; 8];
            for (j, word) in w.iter_mut().enumerate() {
                *word = u64::from_le_bytes(
                    self.mem[base + 8 * j..base + 8 * j + 8].try_into().unwrap(),
                );
            }
            let seq = (w[0] >> 32) & 0xFFFF_FFFF;
            let err = if w[0] & 0xFF != 1 {
                3
            } else if i == 0 {
                if w[1] >> 32 != 0 || w[2] >> 32 != 0 || w[3] >> 32 != 0 {
                    2
                } else {
                    let (m, k, n) = (w[4] & 0xFFFF, (w[4] >> 16) & 0xFFFF, (w[4] >> 32) & 0xFFFF);
                    let shift = (w[4] >> 48) & 0xFF;
                    let e = self.inf_validate(w[1], w[2], w[3], m, k, n, shift);
                    if e == 0 {
                        self.inf_execute(w[1], w[2], w[3], m, k, n, shift, w[4] >> 56 & 1 != 0);
                    }
                    e
                }
            } else if w[1] >> 32 != 0 || w[2] >> 32 != 0 {
                2
            } else {
                let (ss, ds) = (w[3] & 0xFFFF, (w[3] >> 16) & 0xFFFF);
                let (wd, ht) = ((w[3] >> 32) & 0xFFFF, (w[3] >> 48) & 0xFFFF);
                let mode = w[4] & 0xFF;
                let e = self.blit_validate(w[1], w[2], ss, ds, wd, ht, mode);
                if e == 0 {
                    self.blit_execute(
                        w[1], w[2], ss, ds, wd, ht, mode, (w[4] >> 8) & 0xFF, w[4] >> 32,
                    );
                }
                e
            };
            let comp = 1 | (err << 8) | (seq << 32);
            self.mem[base + 48..base + 56].copy_from_slice(&comp.to_le_bytes());
            let size = self.accel[i].ring_size;
            self.accel[i].ring_head = (self.accel[i].ring_head + 1) % size;
            self.accel_finish(i, err);
        }
    }

    // -- PLIC -----------------------------------------------------------------
    fn plic_source_level(&self, src: usize) -> bool {
        match src {
            1 => self.uart_rx_ready(),
            2 => self.gpio_irq_status() != 0,
            3 => self.sd_irq_enable != 0 && self.sd_done,
            4 => self.ps2_irq_enable[0] != 0 && !self.ps2_fifo[0].is_empty(),
            5 => self.ps2_irq_enable[1] != 0 && !self.ps2_fifo[1].is_empty(),
            6 => self.disp_ctrl & 2 != 0 && self.disp_vsync,
            7 => {
                (self.eth_irq_enable & 1 != 0 && self.eth_rx_ready)
                    || (self.eth_irq_enable & 2 != 0 && self.eth_tx_done)
                    || (self.eth_irq_enable & 4 != 0 && self.eth_error)
            }
            8 => {
                (self.audio_irq_enable & 1 != 0 && self.audio_low())
                    || (self.audio_irq_enable & 2 != 0 && self.audio_done)
                    || (self.audio_irq_enable & 4 != 0 && self.audio_underrun)
                    || (self.audio_irq_enable & 8 != 0 && self.audio_error)
            }
            9 | 10 => {
                let a = &self.accel[src - 9];
                a.ctrl & 1 != 0 && (a.done || a.error)
            }
            _ => false,
        }
    }
    fn plic_pending_bits(&self) -> u64 {
        let mut bits = 0u64;
        for src in 1..=10 {
            // Sources 11..31 never pend (no device wired).
            if self.plic_claimed_by[src].is_none() && self.plic_source_level(src) {
                bits |= 1 << src;
            }
        }
        bits
    }
    fn plic_claim_candidate(&self, ctx: usize) -> usize {
        let mut best = 0usize;
        let mut best_pri = self.plic_threshold[ctx];
        let pending = self.plic_pending_bits();
        for src in 1..=10 {
            if pending >> src & 1 == 0 {
                continue;
            }
            if self.plic_enable[ctx] >> src & 1 == 0 {
                continue;
            }
            if self.plic_priority[src] > best_pri {
                best = src;
                best_pri = self.plic_priority[src];
            }
        }
        best
    }
    fn plic_claim(&mut self, ctx: usize) -> u64 {
        let src = self.plic_claim_candidate(ctx);
        if src != 0 {
            self.plic_claimed_by[src] = Some(ctx);
            self.plic_claims[src] += 1;
        }
        src as u64
    }
    fn plic_complete(&mut self, ctx: usize, src: u64) {
        if (1..32).contains(&src) && self.plic_claimed_by[src as usize] == Some(ctx) {
            self.plic_claimed_by[src as usize] = None;
        }
    }

    // -- SD -------------------------------------------------------------------
    fn sd_status(&self) -> u64 {
        let mut st = 0u64;
        if self.sd_done {
            st |= 2;
        }
        if self.sd_error {
            st |= 4;
        }
        if self.sd_ready {
            st |= 8 | 16;
        }
        st |= (self.sd_err & 0xFF) << 8;
        st |= (self.sd_r1 & 0xFF) << 16;
        st |= (self.sd_last_cmd & 0xFF) << 24;
        st
    }
    fn sd_command(&mut self, cmd: u64) {
        if cmd == 0 {
            return;
        }
        self.sd_last_cmd = cmd;
        self.sd_done = false;
        self.sd_error = false;
        self.sd_err = 0;
        self.sd_r1 = 0xFF;
        match cmd {
            1 => {
                self.sd_ready = false;
                if !self.sd_present {
                    self.sd_error = true;
                    self.sd_err = 1;
                } else {
                    self.sd_ready = true;
                    self.sd_r1 = 0;
                }
            }
            2 | 3 => {
                if !self.sd_ready {
                    self.sd_error = true;
                    self.sd_err = 2;
                } else if self.sd_lba >= self.sd_blocks {
                    self.sd_error = true;
                    self.sd_err = 3;
                    self.sd_r1 = 0x20;
                } else if cmd == 2 {
                    let base = (self.sd_lba as usize) * SD_BLOCK_SIZE;
                    self.sd_buf = self.sd_card[base..base + SD_BLOCK_SIZE].to_vec();
                    self.sd_r1 = 0;
                } else {
                    let base = (self.sd_lba as usize) * SD_BLOCK_SIZE;
                    let buf = self.sd_buf.clone();
                    buf_assign(&mut self.sd_card, base, &buf);
                    self.sd_r1 = 0;
                }
            }
            _ => {
                self.sd_error = true;
                self.sd_err = 4;
            }
        }
        self.sd_done = true;
    }
}
fn audio_fmt_bytes(fmt: u64) -> u64 {
    match fmt {
        0 => 4,
        1 | 2 => 2,
        3 => 1,
        _ => 4,
    }
}
/// Python bytearray slice-assign: replace buf[off..off+data.len()]
/// (clamped to current length) with data, growing if needed.
fn buf_assign(buf: &mut Vec<u8>, off: usize, data: &[u8]) {
    let end = (off + data.len()).min(buf.len());
    buf.splice(off..end, data.iter().copied());
}
fn buf_read8(buf: &[u8], off: usize) -> u64 {
    let mut out = [0u8; 8];
    if off < buf.len() {
        let n = (buf.len() - off).min(8);
        out[..n].copy_from_slice(&buf[off..off + n]);
    }
    u64::from_le_bytes(out)
}

impl Cpu {
    fn soc_read(&mut self, pa: u64) -> u64 {
        match pa {
            UART_DATA => return self.uart_in.pop_front().unwrap_or(0) as u64,
            UART_STATUS => {
                return (if self.uart_rx_ready() { 1 } else { 0 }) | 2;
            }
            _ => {}
        }
        if in_win(pa, BOOTROM_BASE, BOOTROM_SIZE) {
            let off = pa - BOOTROM_BASE;
            let mut out = [0u8; 8];
            for i in 0..8u64 {
                let o = off + i;
                if (0x48..0x50).contains(&o) {
                    out[i as usize] = (self.mem_size >> (8 * (o - 0x48))) as u8;
                } else if (o as usize) < BOOTROM_IMAGE.len() {
                    out[i as usize] = BOOTROM_IMAGE[o as usize];
                }
            }
            return u64::from_le_bytes(out);
        }
        match pa {
            0x1000_7000 => return 1 | 2 | (1 << 8),
            0x1000_7008 => return self.mem_size,
            0x1000_7010 => return 0,
            0x1000_8000 => return self.disp_ctrl,
            0x1000_8008 => return self.disp_status(),
            0x1000_8010 => return self.disp_fb_base,
            0x1000_8018 => return self.disp_width,
            0x1000_8020 => return self.disp_height,
            0x1000_8028 => return self.disp_stride,
            0x1000_8030 => return self.disp_format,
            0x1000_8038 => return self.disp_period,
            0x1000_8040 => return self.disp_frame_count,
            0x1000_8048 => return self.disp_frame_hash,
            0x1000_8050 => return 1 | (1920 << 16) | (1200 << 32) | (0b11 << 48),
            0x1000_9000 => return self.eth_ctrl,
            0x1000_9008 => return self.eth_status(),
            0x1000_9010 => return self.eth_irq_enable,
            0x1000_9018 => {
                return u32::from_le_bytes(self.eth_mac[..4].try_into().unwrap()) as u64
            }
            0x1000_9020 => {
                return u16::from_le_bytes(self.eth_mac[4..].try_into().unwrap()) as u64
            }
            0x1000_9028 => return self.eth_tx_len,
            0x1000_9038 => return self.eth_rx_len,
            0x1000_9048 => return if self.eth_link_up { 1 | 2 | (100 << 16) } else { 0 },
            0x1000_9050 => return 1 | (1514 << 16) | (2048 << 32) | (1 << 48),
            0x1000_9058 => return self.eth_tx_frames,
            0x1000_9060 => return self.eth_rx_frames,
            0x1000_9068 => return self.eth_tx_errors,
            0x1000_9070 => return self.eth_rx_errors,
            0x1000_9078 => return self.eth_rx_filtered,
            0x1000_9080 => return self.eth_rx_overflow,
            0x1000_B000 => return if self.audio_running { 1 } else { 0 },
            0x1000_B008 => return self.audio_status(),
            0x1000_B010 => return self.audio_irq_enable,
            0x1000_B018 => return self.audio_rate,
            0x1000_B020 => return self.audio_format,
            0x1000_B028 => return self.audio_total,
            0x1000_B038 => return self.audio_level,
            0x1000_B040 => return self.audio_watermark,
            0x1000_B048 => return 1 | (2048 << 16) | (0b1111 << 32) | (1 << 48),
            0x1000_B050 => return self.audio_played,
            0x1000_B058 => return self.audio_underruns,
            0x1000_B060 => return self.audio_errors,
            0x1000_B068 => return self.audio_head,
            0x1000_B070 => return self.audio_tail,
            MTIME => return self.mtime,
            MTIME_FREQ => return MTIME_FREQ_HZ,
            0x1000_2000 => return self.gpio_out,
            0x1000_2008 => return self.gpio_oe,
            0x1000_2010 => return self.gpio_pins(),
            0x1000_2018 => return self.gpio_irq_mask,
            0x1000_2020 => return self.gpio_irq_status(),
            0x1000_5008 => return self.sd_status(),
            0x1000_5010 => return self.sd_lba,
            0x1000_5018 => return self.sd_irq_enable,
            0x1000_5020 => return if self.sd_ready { self.sd_blocks } else { 0 },
            0x1000_5028 => return self.sd_clk_div,
            _ => {}
        }
        if in_win(pa, ETH_TX_BUF, 2048) {
            return buf_read8(&self.eth_tx_buf, (pa - ETH_TX_BUF) as usize);
        }
        if in_win(pa, ETH_RX_BUF, 2048) {
            return buf_read8(&self.eth_rx_buf, (pa - ETH_RX_BUF) as usize);
        }
        if in_win(pa, AUDIO_BUF, 2048) {
            return buf_read8(&self.audio_buf, (pa - AUDIO_BUF) as usize);
        }
        if (TIMER_BASE + 0x10..TIMER_BASE + 0x30).contains(&pa) && pa % 8 == 0 {
            return self.msip[((pa - TIMER_BASE - 0x10) / 8) as usize];
        }
        if (TIMER_BASE + 0x40..TIMER_BASE + 0x60).contains(&pa) && pa % 8 == 0 {
            return self.soc_mtimecmp[((pa - TIMER_BASE - 0x40) / 8) as usize];
        }
        if (PLIC_BASE..PLIC_BASE + 0x100).contains(&pa) && pa % 8 == 0 {
            return self.plic_priority[((pa - PLIC_BASE) / 8) as usize];
        }
        if pa == PLIC_BASE + 0x100 {
            return self.plic_pending_bits();
        }
        for c in 0..4u64 {
            let base = PLIC_BASE + 0x1000 + 0x40 * c;
            if pa == base {
                return self.plic_enable[c as usize];
            }
            if pa == base + 8 {
                return self.plic_threshold[c as usize];
            }
            if pa == base + 0x10 {
                return self.plic_claim(c as usize);
            }
        }
        if in_win(pa, SD_BUFFER, SD_BLOCK_SIZE as u64) {
            return buf_read8(&self.sd_buf, (pa - SD_BUFFER) as usize);
        }
        for port in 0..2u64 {
            let base = PS2_BASE + 0x100 * port;
            let i = port as usize;
            if pa == base {
                return self.ps2_fifo[i].pop_front().unwrap_or(0) as u64;
            }
            if pa == base + 8 {
                return self.ps2_status(i);
            }
            if pa == base + 0x10 {
                return self.ps2_fifo[i].len() as u64;
            }
            if pa == base + 0x18 {
                return self.ps2_irq_enable[i];
            }
            if pa == base + 0x20 {
                return self.ps2_enable[i];
            }
        }
        for (i, base) in [INF_BASE, BLIT_BASE].iter().enumerate() {
            if pa >= *base && pa < base + 0x1000 {
                let a = &self.accel[i];
                return match pa - base {
                    0x00 => a.ctrl & !2,
                    0x08 => self.accel_status(i),
                    0x80 => ACCEL_CAPS_VALUE,
                    0x88 => a.ring_base,
                    0x90 => a.ring_size,
                    0x98 => a.ring_head,
                    0xA0 => a.ring_tail,
                    0xA8 => a.completed,
                    0xB0 => a.errors,
                    off => a.regs[(off / 8) as usize],
                };
            }
        }
        unreachable!("soc_read undecodable {pa:#x}")
    }

    fn soc_write(&mut self, pa: u64, size: u64, value: u64) {
        let mask = if size >= 8 { MASK64 } else { (1u64 << (8 * size)) - 1 };
        let value = value & mask;
        let merge = |old: u64| (old & !mask) | value;
        match pa {
            UART_DATA => {
                self.uart_out.push(value as u8);
                return;
            }
            MTIME => {
                self.mtime = merge(self.mtime);
                return;
            }
            0x1000_2000 => {
                self.gpio_out = merge(self.gpio_out) & 0xFFFF_FFFF;
                return;
            }
            0x1000_2008 => {
                self.gpio_oe = merge(self.gpio_oe) & 0xFFFF_FFFF;
                return;
            }
            0x1000_2018 => {
                self.gpio_irq_mask = merge(self.gpio_irq_mask) & 0xFFFF_FFFF;
                return;
            }
            0x1000_2028 => {
                self.gpio_out = (self.gpio_out | value) & 0xFFFF_FFFF;
                return;
            }
            0x1000_2030 => {
                self.gpio_out = self.gpio_out & !value & 0xFFFF_FFFF;
                return;
            }
            SD_BASE => {
                self.sd_command(value & 0xFF);
                return;
            }
            0x1000_5008 => {
                if value & 2 != 0 {
                    self.sd_done = false;
                }
                if value & 4 != 0 {
                    self.sd_error = false;
                    self.sd_err = 0;
                }
                return;
            }
            0x1000_5010 => {
                self.sd_lba = merge(self.sd_lba) & 0xFFFF_FFFF;
                return;
            }
            0x1000_5018 => {
                self.sd_irq_enable = merge(self.sd_irq_enable) & 1;
                return;
            }
            0x1000_5028 => {
                self.sd_clk_div = merge(self.sd_clk_div) & 0xFFFF_FFFF;
                return;
            }
            0x1000_9000 => {
                self.eth_ctrl = merge(self.eth_ctrl) & 0x3;
                if self.eth_ctrl & 1 == 0 {
                    self.eth_rx_ready = false;
                    self.eth_rx_len = 0;
                }
                return;
            }
            0x1000_9008 => {
                if value & 8 != 0 {
                    self.eth_tx_done = false;
                }
                if value & 16 != 0 {
                    self.eth_error = false;
                }
                return;
            }
            0x1000_9010 => {
                self.eth_irq_enable = merge(self.eth_irq_enable) & 0x7;
                return;
            }
            0x1000_9018 => {
                let v = merge(u32::from_le_bytes(self.eth_mac[..4].try_into().unwrap()) as u64);
                self.eth_mac[..4].copy_from_slice(&(v as u32).to_le_bytes());
                return;
            }
            0x1000_9020 => {
                let v = merge(u16::from_le_bytes(self.eth_mac[4..].try_into().unwrap()) as u64);
                self.eth_mac[4..].copy_from_slice(&((v & 0xFFFF) as u16).to_le_bytes());
                return;
            }
            0x1000_9028 => {
                self.eth_tx_len = merge(self.eth_tx_len) & 0xFFFF_FFFF;
                return;
            }
            0x1000_9030 => {
                if value & 1 != 0 {
                    self.eth_tx_go();
                }
                return;
            }
            0x1000_9040 => {
                if value & 1 != 0 {
                    self.eth_rx_ready = false;
                    self.eth_rx_len = 0;
                }
                return;
            }
            0x1000_B000 => {
                if value & 2 != 0 {
                    self.audio_flush();
                }
                if value & 1 != 0 {
                    if !self.audio_running {
                        self.audio_start();
                    }
                } else {
                    self.audio_running = false;
                }
                return;
            }
            0x1000_B008 => {
                if value & 4 != 0 {
                    self.audio_done = false;
                }
                if value & 8 != 0 {
                    self.audio_underrun = false;
                }
                if value & 16 != 0 {
                    self.audio_error = false;
                }
                return;
            }
            0x1000_B010 => {
                self.audio_irq_enable = merge(self.audio_irq_enable) & 0xF;
                return;
            }
            0x1000_B018 | 0x1000_B020 | 0x1000_B028 | 0x1000_B040 => {
                if self.audio_running {
                    self.audio_error_event();
                } else if pa == 0x1000_B018 {
                    self.audio_rate = merge(self.audio_rate) & 0xFFFF_FFFF;
                } else if pa == 0x1000_B020 {
                    let new = merge(self.audio_format) & 0xFFFF_FFFF;
                    if new != self.audio_format {
                        self.audio_format = new;
                        self.audio_flush();
                    }
                } else if pa == 0x1000_B028 {
                    self.audio_total = merge(self.audio_total) & 0xFFFF_FFFF;
                } else {
                    self.audio_watermark = merge(self.audio_watermark) & 0xFFFF_FFFF;
                }
                return;
            }
            0x1000_B030 => {
                self.audio_commit(value & 0xFFFF_FFFF);
                return;
            }
            0x1000_8000 => {
                let old = self.disp_ctrl;
                self.disp_ctrl = merge(old) & 0x3;
                if self.disp_ctrl & 1 != 0 {
                    self.disp_enable_writes += 1;
                } else {
                    self.disp_disable_writes += 1;
                }
                if self.disp_ctrl & 1 != 0 && old & 1 == 0 {
                    self.disp_latch();
                } else if self.disp_ctrl & 1 == 0 {
                    self.disp_active = false;
                }
                return;
            }
            0x1000_8008 => {
                if value & 2 != 0 {
                    self.disp_vsync = false;
                }
                if value & 8 != 0 {
                    self.disp_error = false;
                }
                return;
            }
            0x1000_8010 => {
                self.disp_fb_base = merge(self.disp_fb_base);
                return;
            }
            0x1000_8018 => {
                self.disp_width = merge(self.disp_width) & 0xFFFF_FFFF;
                return;
            }
            0x1000_8020 => {
                self.disp_height = merge(self.disp_height) & 0xFFFF_FFFF;
                return;
            }
            0x1000_8028 => {
                self.disp_stride = merge(self.disp_stride) & 0xFFFF_FFFF;
                return;
            }
            0x1000_8030 => {
                self.disp_format = merge(self.disp_format) & 0xFFFF_FFFF;
                return;
            }
            0x1000_8038 => {
                self.disp_period = merge(self.disp_period) & 0xFFFF_FFFF;
                return;
            }
            _ => {}
        }
        if (TIMER_BASE + 0x10..TIMER_BASE + 0x30).contains(&pa) && pa % 8 == 0 {
            let h = ((pa - TIMER_BASE - 0x10) / 8) as usize;
            self.msip[h] = merge(self.msip[h]) & 1;
            return;
        }
        if (TIMER_BASE + 0x40..TIMER_BASE + 0x60).contains(&pa) && pa % 8 == 0 {
            let h = ((pa - TIMER_BASE - 0x40) / 8) as usize;
            self.soc_mtimecmp[h] = merge(self.soc_mtimecmp[h]);
            return;
        }
        if (PLIC_BASE + 8..PLIC_BASE + 0x100).contains(&pa) && pa % 8 == 0 {
            let i = ((pa - PLIC_BASE) / 8) as usize;
            self.plic_priority[i] = merge(self.plic_priority[i]) & 0x7;
            return;
        }
        for c in 0..4u64 {
            let base = PLIC_BASE + 0x1000 + 0x40 * c;
            if pa == base {
                self.plic_enable[c as usize] =
                    merge(self.plic_enable[c as usize]) & 0xFFFF_FFFE;
                return;
            }
            if pa == base + 8 {
                self.plic_threshold[c as usize] =
                    merge(self.plic_threshold[c as usize]) & 0x7;
                return;
            }
            if pa == base + 0x10 {
                self.plic_complete(c as usize, value & 0xFFFF_FFFF);
                return;
            }
        }
        let bytes = value.to_le_bytes();
        if in_win(pa, SD_BUFFER, SD_BLOCK_SIZE as u64) {
            buf_assign(&mut self.sd_buf, (pa - SD_BUFFER) as usize, &bytes[..size as usize]);
            return;
        }
        for port in 0..2u64 {
            let base = PS2_BASE + 0x100 * port;
            let i = port as usize;
            if pa == base {
                self.ps2_out[i].push(value as u8);
                return;
            }
            if pa == base + 8 {
                if value & 4 != 0 {
                    self.ps2_overflow[i] = false;
                }
                return;
            }
            if pa == base + 0x18 {
                self.ps2_irq_enable[i] = merge(self.ps2_irq_enable[i]) & 1;
                return;
            }
            if pa == base + 0x20 {
                self.ps2_enable[i] = value & 1;
                if value & 2 != 0 || self.ps2_enable[i] == 0 {
                    self.ps2_fifo[i].clear();
                    self.ps2_overflow[i] = false;
                }
                return;
            }
        }
        if in_win(pa, ETH_TX_BUF, 2048) {
            buf_assign(&mut self.eth_tx_buf, (pa - ETH_TX_BUF) as usize, &bytes[..size as usize]);
            return;
        }
        if in_win(pa, AUDIO_BUF, 2048) {
            buf_assign(&mut self.audio_buf, (pa - AUDIO_BUF) as usize, &bytes[..size as usize]);
            return;
        }
        for (i, base) in [INF_BASE, BLIT_BASE].iter().enumerate() {
            if pa >= *base && pa < base + 0x1000 {
                let off = pa - base;
                match off {
                    0x00 => {
                        let old = self.accel[i].ctrl;
                        let new = merge(old) & 5; // irq_en | ring_en
                        self.accel[i].ctrl = new;
                        if old & 4 != 0 && new & 4 == 0 {
                            self.accel[i].ring_head = 0;
                            self.accel[i].ring_tail = 0;
                        }
                        if value & 2 != 0 {
                            self.accel_direct_start(i);
                        }
                        if new & 4 != 0 && old & 4 == 0 {
                            self.accel_drain_ring(i);
                        }
                    }
                    0x08 => {
                        if value & 1 != 0 {
                            self.accel[i].done = false;
                        }
                        if value & 4 != 0 {
                            self.accel[i].error = false;
                            self.accel[i].err = 0;
                        }
                    }
                    0x88 => self.accel[i].ring_base = merge(self.accel[i].ring_base),
                    0x90 => {
                        self.accel[i].ring_size =
                            merge(self.accel[i].ring_size) & 0xFFFF_FFFF
                    }
                    0xA0 => {
                        let tail = merge(self.accel[i].ring_tail) & 0xFFFF_FFFF;
                        if self.accel[i].ring_size != 0
                            && tail >= self.accel[i].ring_size
                        {
                            let a = &mut self.accel[i];
                            a.done = true;
                            a.error = true;
                            a.err = 4;
                            a.errors = a.errors.wrapping_add(1);
                        } else {
                            self.accel[i].ring_tail = tail;
                            self.accel_drain_ring(i);
                        }
                    }
                    _ => {
                        let width = if (i == 0 && matches!(off, 0x28 | 0x30 | 0x38))
                            || (i == 1 && matches!(off, 0x20 | 0x28 | 0x30 | 0x38))
                        {
                            0xFFFF
                        } else {
                            0xFFFF_FFFF
                        };
                        let idx = (off / 8) as usize;
                        self.accel[i].regs[idx] =
                            merge(self.accel[i].regs[idx]) & width;
                    }
                }
                return;
            }
        }
        unreachable!("soc_write undecodable {pa:#x}")
    }

    // -- PMP / paging ---------------------------------------------------------
    fn pmp_region(&self, addr: u64) -> Option<usize> {
        let cfg = self.csrs[CSR_PMPCFG0];
        for i in 0..8 {
            let byte = (cfg >> (8 * i)) & 0xFF;
            let mode = (byte >> 3) & 0x3;
            if mode == 0 {
                continue;
            }
            let pmpaddr = self.csrs[CSR_PMPADDR0 + i];
            if mode == 1 {
                let lo: u128 = if i > 0 {
                    (self.csrs[CSR_PMPADDR0 + i - 1] as u128) << 2
                } else {
                    0
                };
                let hi: u128 = (pmpaddr as u128) << 2;
                if (addr as u128) >= lo && (addr as u128) < hi {
                    return Some(i);
                }
            } else if mode == 3 {
                let trailing = pmpaddr.trailing_ones();
                let size: u128 = 1u128 << (trailing + 3);
                let base: u128 = ((pmpaddr >> (trailing + 1)) as u128) << (trailing + 3);
                if (addr as u128) >= base && (addr as u128) < base + size {
                    return Some(i);
                }
            }
            // mode 2 (NA4) never matches in the golden model.
        }
        None
    }
    fn pmp_denied(&self, addr: u64, perm_bit: u32, mode: Mode) -> bool {
        match self.pmp_region(addr) {
            None => mode == Mode::U,
            Some(i) => {
                let byte = (self.csrs[CSR_PMPCFG0] >> (8 * i)) & 0xFF;
                if mode == Mode::S && byte & 0x80 == 0 {
                    return false;
                }
                (byte >> perm_bit) & 1 == 0
            }
        }
    }
    fn pmp_check(&self, addr: u64, size: u64, kind: Kind, epc: u64, tval: u64) -> TRes<()> {
        // Fast path: in S mode only a locked region can deny.
        if self.mode == Mode::S && self.csrs[CSR_PMPCFG0] & 0x8080_8080_8080_8080 == 0 {
            return Ok(());
        }
        for a in addr..addr + size {
            if self.pmp_denied(a, kind.perm_bit(), self.mode) {
                return Err(Trap::new(kind.access_cause(), epc, tval));
            }
        }
        Ok(())
    }
    fn paging_on(&self) -> bool {
        self.csrs[CSR_PTBR] & PTBR_MODE != 0
    }
    fn tlb_flush(&mut self) {
        self.itlb = [None; TLB_N];
        self.dtlb = [None; TLB_N];
        self.itlb_rr = 0;
        self.dtlb_rr = 0;
    }
    fn pte_perm_ok(&self, flags: u64, kind: Kind) -> bool {
        // PTE: V1 R2 W4 X8 U16 G32 A64 D128
        let status = self.csrs[CSR_SSTATUS];
        let mxr = status & SS_MXR != 0;
        if kind == Kind::Fetch {
            if flags & 8 == 0 && !(mxr && flags & 2 != 0) {
                return false;
            }
            if flags & 16 != 0 {
                if self.mode != Mode::U {
                    return false;
                }
            } else if self.mode != Mode::S {
                return false;
            }
        } else {
            match kind {
                Kind::Load => {
                    if flags & 2 == 0 && !(mxr && flags & 8 != 0) {
                        return false;
                    }
                }
                Kind::Store => {
                    if flags & 4 == 0 {
                        return false;
                    }
                }
                _ => {
                    if flags & (2 | 4) == 0 && !(mxr && flags & 8 != 0) {
                        return false;
                    }
                }
            }
            if flags & 16 != 0 {
                if self.mode == Mode::S && status & SS_SUM == 0 {
                    return false;
                }
            } else if self.mode != Mode::S {
                return false;
            }
        }
        if flags & 64 == 0 {
            return false;
        }
        if kind == Kind::Store && flags & 128 == 0 {
            return false;
        }
        true
    }
    fn translate(&mut self, va: u64, kind: Kind, epc: u64) -> TRes<u64> {
        if !self.paging_on() {
            return Ok(va);
        }
        let fault = || Trap::new(kind.page_cause(), epc, va);
        if (va >> 39) != if va >> 38 & 1 != 0 { MASK64 >> 39 } else { 0 } {
            return Err(fault());
        }
        let asid = (self.csrs[CSR_PTBR] >> 44) & 0xFFFF;
        let tlb = if kind == Kind::Fetch { &self.itlb } else { &self.dtlb };
        for ent in tlb.iter().flatten() {
            let shift = 12 + 9 * ent.level;
            if (va >> shift) != (ent.vpn >> (9 * ent.level)) {
                continue;
            }
            if ent.flags & 32 == 0 && ent.asid != asid {
                continue;
            }
            if !self.pte_perm_ok(ent.flags, kind) {
                return Err(fault());
            }
            return Ok((ent.ppn << 12) | (va & ((1u64 << shift) - 1)));
        }
        let mut ppn = self.csrs[CSR_PTBR] & ((1u64 << 44) - 1);
        for level in [2u32, 1, 0] {
            if ppn >> 28 != 0 {
                return Err(fault());
            }
            let idx = (va >> (12 + 9 * level)) & 0x1FF;
            let pte_pa = (ppn << 12) + idx * 8;
            if pte_pa + 8 > self.mem_size || self.pmp_denied(pte_pa, 0, Mode::S) {
                return Err(fault());
            }
            let pte = u64::from_le_bytes(
                self.mem[pte_pa as usize..pte_pa as usize + 8]
                    .try_into()
                    .unwrap(),
            );
            let flags = pte & 0xFF;
            if flags & 1 == 0 || pte & 0x300 != 0 {
                return Err(fault());
            }
            if flags & 4 != 0 && flags & 2 == 0 {
                return Err(fault());
            }
            ppn = (pte >> 10) & ((1u64 << 44) - 1);
            if flags & (2 | 4 | 8) == 0 {
                if level == 0 {
                    return Err(fault());
                }
                continue;
            }
            if ppn & ((1u64 << (9 * level)) - 1) != 0 {
                return Err(fault());
            }
            if ppn >> 28 != 0 {
                return Err(fault());
            }
            if !self.pte_perm_ok(flags, kind) {
                return Err(fault());
            }
            let ent = TlbEnt {
                vpn: va >> 12,
                level,
                asid,
                ppn,
                flags,
            };
            if kind == Kind::Fetch {
                self.itlb[self.itlb_rr] = Some(ent);
                self.itlb_rr = (self.itlb_rr + 1) % TLB_N;
            } else {
                self.dtlb[self.dtlb_rr] = Some(ent);
                self.dtlb_rr = (self.dtlb_rr + 1) % TLB_N;
            }
            let shift = 12 + 9 * level;
            return Ok((ppn << 12) | (va & ((1u64 << shift) - 1)));
        }
        Err(fault())
    }

    fn check(&mut self, addr: u64, size: u64, kind: Kind, epc: u64) -> TRes<u64> {
        if addr % size != 0 {
            let c = match kind {
                Kind::Load => cause::MISALIGNED_LOAD,
                Kind::Store => cause::MISALIGNED_STORE,
                Kind::Fetch => cause::MISALIGNED_FETCH,
                Kind::Cache => unreachable!(),
            };
            return Err(Trap::new(c, epc, addr));
        }
        let pa = self.translate(addr, kind, epc)?;
        self.pmp_check(pa, size, kind, epc, addr)?;
        if kind == Kind::Load || kind == Kind::Store {
            if let Some((readable, writable)) = soc_register(pa) {
                if size > 8
                    || (kind == Kind::Load && !readable)
                    || (kind == Kind::Store && !writable)
                {
                    return Err(Trap::new(kind.access_cause(), epc, addr));
                }
                return Ok(pa);
            }
        }
        if kind == Kind::Fetch
            && pa >= BOOTROM_BASE
            && pa - BOOTROM_BASE + size <= BOOTROM_SIZE
        {
            return Ok(pa);
        }
        if pa > self.mem_size || size > self.mem_size - pa {
            return Err(Trap::new(kind.access_cause(), epc, addr));
        }
        Ok(pa)
    }
    fn ram_fast(&self, addr: u64, size: u64) -> bool {
        self.mode == Mode::S
            && !self.paging_on()
            && self.csrs[CSR_PMPCFG0] & 0x8080_8080_8080_8080 == 0
            && addr % size == 0
            && addr < SOC_BASE
            && addr <= self.mem_size
            && size <= self.mem_size - addr
    }
    pub fn read_mem(&mut self, addr: u64, size: u64, epc: u64) -> TRes<u64> {
        if self.ram_fast(addr, size) {
            let mut out = [0u8; 8];
            out[..size as usize]
                .copy_from_slice(&self.mem[addr as usize..(addr + size) as usize]);
            return Ok(u64::from_le_bytes(out));
        }
        let pa = self.check(addr, size, Kind::Load, epc)?;
        if soc_register(pa).is_some() {
            let v = self.soc_read(pa);
            return Ok(if size >= 8 { v } else { v & ((1u64 << (8 * size)) - 1) });
        }
        let mut out = [0u8; 8];
        out[..size as usize].copy_from_slice(&self.mem[pa as usize..(pa + size) as usize]);
        Ok(u64::from_le_bytes(out))
    }
    fn drop_reservation(&mut self, pa: u64) {
        if let Some(r) = self.reservation {
            if pa & !(CACHE_LINE - 1) == r {
                self.reservation = None;
            }
        }
    }
    fn watch_check(&mut self, addr: u64, size: u64, value: u64, epc: u64) {
        if let Some((wa, wl)) = self.watch {
            if addr < wa + wl && wa < addr + size {
                self.watch_hit_count += 1;
                if self.watch_hits.len() < 20 {
                    self.watch_hits.push(format!(
                        "instret={} pc={epc:#x} addr={addr:#x} size={size} value={value:#x} sp={:#x} ra={:#x}",
                        self.instret, self.regs[2], self.regs[1]
                    ));
                }
            }
        }
    }
    pub fn write_mem(&mut self, addr: u64, size: u64, value: u64, epc: u64) -> TRes<()> {
        self.watch_check(addr, size, value, epc);
        if self.ram_fast(addr, size) {
            let bytes = value.to_le_bytes();
            self.mem[addr as usize..(addr + size) as usize]
                .copy_from_slice(&bytes[..size as usize]);
            self.drop_reservation(addr);
            return Ok(());
        }
        let pa = self.check(addr, size, Kind::Store, epc)?;
        if soc_register(pa).is_some() {
            self.soc_write(pa, size, value);
            return Ok(());
        }
        let bytes = value.to_le_bytes();
        self.mem[pa as usize..(pa + size) as usize].copy_from_slice(&bytes[..size as usize]);
        self.drop_reservation(pa);
        Ok(())
    }

    // -- register writes / trace ----------------------------------------------
    fn wr(&mut self, rd: usize, value: u64, pc: u64) {
        if rd != 0 {
            self.regs[rd] = value;
        }
        if self.trace_on {
            self.trace.push((pc, rd as i32, if rd != 0 { value as u128 } else { 0 }));
        }
    }
    fn wr_fp(&mut self, vd: usize, low64: u64, pc: u64) {
        self.vregs[vd] = low64 as u128;
        if self.trace_on {
            self.trace.push((pc, 32 + vd as i32, low64 as u128));
        }
    }
    fn fp_dirty(&mut self, flags: u64) {
        if flags != 0 {
            self.csrs[CSR_FCSR] |= flags & 0x1F;
        }
        self.csrs[CSR_SSTATUS] = (self.csrs[CSR_SSTATUS] | SS_FS) & SSTATUS_MASK;
    }
    fn wr_vec(&mut self, vd: usize, value: u128, pc: u64) {
        self.vregs[vd] = value;
        if self.trace_on {
            self.trace.push((pc, 32 + vd as i32, value));
        }
    }
    fn wr_mask(&mut self, kd: usize, value: u64, pc: u64) {
        let value = value & 0xFFFF;
        if kd != 0 {
            self.kregs[kd] = value;
            if self.trace_on {
                self.trace.push((pc, 64 + kd as i32, value as u128));
            }
        } else if self.trace_on {
            self.trace.push((pc, 64, 0));
        }
    }
    fn vec_dirty(&mut self, flags: u64, fp: bool) {
        if flags != 0 {
            self.csrs[CSR_FCSR] |= flags & 0x1F;
        }
        let bits = SS_VS | if fp { SS_FS } else { 0 };
        self.csrs[CSR_SSTATUS] = (self.csrs[CSR_SSTATUS] | bits) & SSTATUS_MASK;
    }
    fn trace_store(&mut self, pc: u64) {
        if self.trace_on {
            self.trace.push((pc, -1, 0));
        }
    }

    // -- interrupts / traps -----------------------------------------------------
    fn hw_pending_bits(&self) -> u64 {
        let mut bits = 0u64;
        for (i, &p) in self.pending_interrupts.iter().enumerate() {
            if p && [IRQ_SS, IRQ_ST, IRQ_SE].contains(&(i as u64)) {
                bits |= 1 << i;
            }
        }
        if self.csrs[CSR_TIME] >= self.csrs[CSR_STIMECMP] {
            bits |= 1 << IRQ_ST;
        }
        if self.msip[0] != 0 {
            bits |= 1 << IRQ_SS;
        }
        if self.mtime >= self.soc_mtimecmp[0] {
            bits |= 1 << IRQ_ST;
        }
        if self.plic_claim_candidate(0) != 0 {
            bits |= 1 << IRQ_SE;
        }
        bits
    }
    fn sip_read(&self) -> u64 {
        (self.csrs[CSR_SIP] & (1 << IRQ_SS)) | self.hw_pending_bits()
    }
    fn wfi_fast_forward(&mut self) {
        let sie = self.csrs[CSR_SIE] & IRQ_MASK;
        if sie == 0 || sie & self.sip_read() != 0 {
            return;
        }
        let mut deltas: Vec<u64> = Vec::new();
        if sie & (1 << IRQ_ST) != 0 {
            for (cmp_v, now) in [
                (self.soc_mtimecmp[0], self.mtime),
                (self.csrs[CSR_STIMECMP], self.csrs[CSR_TIME]),
            ] {
                if cmp_v > now {
                    deltas.push(cmp_v - now);
                }
            }
        }
        if sie & (1 << IRQ_SE) != 0
            && self.disp_active
            && self.disp_ctrl & 2 != 0
            && !self.disp_vsync
            && self.plic_claimed_by[6].is_none()
            && (self.plic_enable[0] >> 6) & 1 != 0
            && self.plic_priority[6] > self.plic_threshold[0]
        {
            deltas.push(self.disp_latched.unwrap().period - self.disp_tick_in_frame);
        }
        if sie & (1 << IRQ_SE) != 0
            && self.audio_running
            && self.plic_claimed_by[8].is_none()
            && (self.plic_enable[0] >> 8) & 1 != 0
            && self.plic_priority[8] > self.plic_threshold[0]
        {
            let lat = self.audio_latched.unwrap();
            let mut cand: Vec<u64> = Vec::new();
            if self.audio_irq_enable & 1 != 0 && !self.audio_low() {
                cand.push(self.audio_level - lat.watermark);
            }
            if self.audio_irq_enable & 4 != 0
                && !self.audio_underrun
                && (lat.total == 0 || lat.remain > self.audio_level)
            {
                cand.push(self.audio_level + 1);
            }
            if self.audio_irq_enable & 2 != 0 && lat.total != 0 {
                cand.push(lat.remain);
            }
            cand.retain(|&c| c > 0);
            if let Some(&m) = cand.iter().min() {
                deltas.push(m);
            }
        }
        if deltas.is_empty() {
            return;
        }
        let delta = (*deltas.iter().min().unwrap()).min(50_000_000);
        self.mtime = self.mtime.wrapping_add(delta);
        if self.csrs[CSR_SSTATUS] & SS_CFREEZE == 0 {
            self.csrs[CSR_CYCLE] = self.csrs[CSR_CYCLE].wrapping_add(delta);
            self.csrs[CSR_TIME] = self.csrs[CSR_TIME].wrapping_add(delta);
        }
        self.disp_tick(delta);
        self.audio_tick(delta);
    }
    fn take_interrupt(&mut self) -> bool {
        if !self.dispatch_traps {
            return false;
        }
        if self.csrs[CSR_SSTATUS] & SS_SIE == 0 {
            return false;
        }
        if self.csrs[CSR_STVEC] == 0 {
            return false;
        }
        let pending = self.csrs[CSR_SIE] & self.sip_read() & IRQ_MASK;
        if pending == 0 {
            return false;
        }
        for irq in [IRQ_SE, IRQ_ST, IRQ_SS] {
            if pending & (1 << irq) != 0 {
                let cause = (1u64 << 63) | irq;
                let pc = self.pc;
                self.dispatch(cause, pc, 0, irq);
                return true;
            }
        }
        false
    }
    fn dispatch(&mut self, cause: u64, epc: u64, tval: u64, vector_index: u64) {
        self.reservation = None;
        self.trap_count += 1;
        let code = (cause & 0xFF) as usize;
        let idx = if cause >> 63 != 0 { 16 + code } else { code };
        if idx < 32 {
            self.trap_by_cause[idx] += 1;
        }
        if cause >> 63 == 0 {
            self.last_exception = (cause, epc, tval);
            if self.first_exceptions.len() < 8 {
                self.first_exceptions.push(format!(
                    "instret={} cause={cause} epc={epc:#x} tval={tval:#x} sp={:#x} ra={:#x} sscratch={:#x}",
                    self.instret, self.regs[2], self.regs[1],
                    self.csrs[CSR_SSCRATCH]
                ));
            }
        }
        let stvec = self.csrs[CSR_STVEC];
        self.csrs[CSR_SEPC] = epc;
        self.csrs[CSR_SCAUSE] = cause;
        self.csrs[CSR_STVAL] = tval;
        let mut status = self.csrs[CSR_SSTATUS];
        let was_sie = status & SS_SIE != 0;
        status &= !(SS_SPP | SS_SPIE | SS_SIE);
        if self.mode == Mode::U {
            status |= SS_SPP;
        }
        if was_sie {
            status |= SS_SPIE;
        }
        self.csrs[CSR_SSTATUS] = status & SSTATUS_MASK;
        self.mode = Mode::S;
        let base = stvec & !0x3;
        self.pc = if stvec & 0x3 == 1 {
            base.wrapping_add(4 * vector_index)
        } else {
            base
        };
    }

    /// Run until EBREAK ("ebreak"), another trap propagates, or the
    /// step budget is exhausted ("step-limit"). Mirrors golden `run`.
    pub fn run(&mut self, max_steps: u64) -> Result<&'static str, Trap> {
        for _ in 0..max_steps {
            match self.step() {
                Ok(()) => {}
                Err(t) if t.cause == cause::BREAKPOINT => return Ok("ebreak"),
                Err(t) => return Err(t),
            }
        }
        Ok("step-limit")
    }
    pub fn step(&mut self) -> TRes<()> {
        if self.take_interrupt() {
            return Ok(());
        }
        match self.step_inner() {
            Ok(()) => Ok(()),
            Err(t) => {
                if self.dispatch_traps && self.csrs[CSR_STVEC] != 0 {
                    self.dispatch(t.cause, t.epc, t.tval, t.cause);
                    Ok(())
                } else {
                    Err(t)
                }
            }
        }
    }
}

impl Cpu {
    fn step_inner(&mut self) -> TRes<()> {
        let pc = self.pc;
        if self.ram_fast(pc, 4) {
            let word =
                u32::from_le_bytes(self.mem[pc as usize..pc as usize + 4].try_into().unwrap());
            return self.exec_word(pc, word);
        }
        let pa = self.check(pc, 4, Kind::Fetch, pc)?;
        let word = if in_win(pa, BOOTROM_BASE, BOOTROM_SIZE) {
            let off = (pa - BOOTROM_BASE) as usize;
            let mut b = [0u8; 4];
            if off < BOOTROM_IMAGE.len() {
                let n = (BOOTROM_IMAGE.len() - off).min(4);
                b[..n].copy_from_slice(&BOOTROM_IMAGE[off..off + n]);
            }
            u32::from_le_bytes(b)
        } else {
            u32::from_le_bytes(self.mem[pa as usize..pa as usize + 4].try_into().unwrap())
        };
        self.exec_word(pc, word)
    }
    fn exec_word(&mut self, pc: u64, word: u32) -> TRes<()> {
        if word == 0 {
            return Err(Trap::illegal(pc, word));
        }
        let op = word >> 25;
        let rd = ((word >> 20) & 0x1F) as usize;
        let rs1 = ((word >> 15) & 0x1F) as usize;
        let rs2 = ((word >> 10) & 0x1F) as usize;
        let funct = word & 0x3FF;
        let imm15 = sext((word & 0x7FFF) as u64, 15);
        let imm20 = (word & 0xF_FFFF) as u64;
        let a = self.regs[rs1];
        let b = self.regs[rs2];
        let mut npc = pc.wrapping_add(4);
        match op {
            0x00 => {
                let r = self.alu_r(funct, a, b, rs2, pc, word)?;
                self.wr(rd, r, pc);
            }
            0x11 => {
                let rs3 = ((word >> 5) & 0x1F) as usize;
                let c = self.regs[rs3];
                let r = match word & 0x1F {
                    0 => a.wrapping_add(b).wrapping_add(c & 1),
                    1 => a.wrapping_sub(b).wrapping_sub(c & 1),
                    2 => a.wrapping_mul(b).wrapping_add(c),
                    _ => return Err(Trap::illegal(pc, word)),
                };
                self.wr(rd, r, pc);
            }
            0x01..=0x06 | 0x0D => {
                let imm = imm15 as u64;
                let r = match op {
                    0x01 => a.wrapping_add(imm),
                    0x02 => a & imm,
                    0x03 => a | imm,
                    0x04 => a ^ imm,
                    0x05 => ((a as i64) < imm15) as u64,
                    0x06 => (a < imm) as u64,
                    _ => s32(((a & 0xFFFF_FFFF) as i64 + imm15) as u64) as u64,
                };
                self.wr(rd, r, pc);
            }
            0x07..=0x09 | 0x0E..=0x10 => {
                if word & 0x7FC0 != 0 {
                    return Err(Trap::illegal(pc, word));
                }
                let sh = word & 0x3F;
                let r = match op {
                    0x07 => a << sh,
                    0x08 => a >> sh,
                    0x09 => ((a as i64) >> sh) as u64,
                    0x0E => s32((a & 0xFFFF_FFFF) << (sh & 31)) as u64,
                    0x0F => s32((a & 0xFFFF_FFFF) >> (sh & 31)) as u64,
                    _ => s32((s32(a) >> (sh & 31)) as u64) as u64,
                };
                self.wr(rd, r, pc);
            }
            0x0A => self.wr(rd, s32(imm20 << 12) as u64, pc),
            0x0B => self.wr(rd, pc.wrapping_add(s32(imm20 << 12) as u64), pc),
            0x0C => self.wr(rd, sext(imm20, 20) as u64, pc),
            0x18..=0x1E => {
                let size = match op {
                    0x18 | 0x1C => 1,
                    0x19 | 0x1D => 2,
                    0x1A | 0x1E => 4,
                    _ => 8,
                };
                let raw = self.read_mem(a.wrapping_add(imm15 as u64), size, pc)?;
                let raw = if matches!(op, 0x18 | 0x19 | 0x1A) {
                    sext(raw, (8 * size) as u32) as u64
                } else {
                    raw
                };
                self.wr(rd, raw, pc);
            }
            0x1F => {} // PREFETCH: hint, no state change
            0x20..=0x23 => {
                let size = 1u64 << (op - 0x20);
                let data = self.regs[rd];
                self.write_mem(a.wrapping_add(imm15 as u64), size, data, pc)?;
                self.trace_store(pc);
            }
            0x28..=0x2D => {
                let imm = sext((((word >> 20) & 0x1F) << 10 | (word & 0x3FF)) as u64, 15);
                let taken = match op {
                    0x28 => a == b,
                    0x29 => a != b,
                    0x2A => (a as i64) < (b as i64),
                    0x2B => (a as i64) >= (b as i64),
                    0x2C => a < b,
                    _ => a >= b,
                };
                if taken {
                    npc = pc.wrapping_add((imm << 2) as u64);
                }
            }
            0x2E => {
                self.wr(rd, pc.wrapping_add(4), pc);
                npc = pc.wrapping_add((sext(imm20, 20) << 2) as u64);
            }
            0x2F => {
                let target = a.wrapping_add(imm15 as u64);
                self.wr(rd, pc.wrapping_add(4), pc);
                npc = target;
            }
            0x30..=0x36 => self.fp(op, rd, rs1, rs2, funct, imm15, pc, word)?,
            0x38..=0x3D => self.vector(op, rd, rs1, rs2, funct, pc, word)?,
            0x40 => {
                npc = self.system((word & 0x7FFF) as u64, rd, rs1, pc, word)?;
            }
            0x41..=0x46 => self.csr(op, rd, rs1, (word & 0x7FFF) as u64, pc, word)?,
            0x47 => {
                let f = (word & 0x7FFF) as u64;
                if matches!(f, 0 | 1 | 2) {
                    let pa = self.translate(a, Kind::Cache, pc)?;
                    self.pmp_check(pa, 1, Kind::Store, pc, a)?;
                    if matches!(f, 1 | 2) {
                        self.drop_reservation(pa);
                    }
                }
            }
            0x48..=0x4A => self.atomic(op, rd, rs2, funct, a, b, pc, word)?,
            _ => return Err(Trap::illegal(pc, word)),
        }
        self.pc = npc;
        self.instret += 1;
        self.csrs[CSR_INSTRET] = self.instret;
        if self.csrs[CSR_SSTATUS] & SS_CFREEZE == 0 {
            self.csrs[CSR_CYCLE] = self.csrs[CSR_CYCLE].wrapping_add(1);
            self.csrs[CSR_TIME] = self.csrs[CSR_TIME].wrapping_add(1);
        }
        self.mtime = self.mtime.wrapping_add(1);
        if self.disp_active {
            self.disp_tick(1);
        }
        if self.audio_running {
            self.audio_tick(1);
        }
        Ok(())
    }

    fn atomic(
        &mut self,
        op: u32,
        rd: usize,
        rs2_field: usize,
        funct: u32,
        addr: u64,
        src: u64,
        pc: u64,
        word: u32,
    ) -> TRes<()> {
        let size_code = (funct >> 7) & 0x7;
        let operation = funct & 0x1F;
        if !matches!(size_code, 2 | 3)
            || (op == 0x48 && (operation != 0 || rs2_field != 0))
            || (op == 0x49 && operation != 0)
            || (op == 0x4A && operation > 8)
        {
            return Err(Trap::illegal(pc, word));
        }
        let size: u64 = if size_code == 2 { 4 } else { 8 };
        if addr % size != 0 {
            let c = if op == 0x48 {
                cause::MISALIGNED_LOAD
            } else {
                cause::MISALIGNED_STORE
            };
            return Err(Trap::new(c, pc, addr));
        }
        let mut pa = 0u64;
        if op == 0x48 || op == 0x4A {
            pa = self.translate(addr, Kind::Load, pc)?;
            self.pmp_check(pa, size, Kind::Load, pc, addr)?;
        }
        if op == 0x49 || op == 0x4A {
            pa = self.translate(addr, Kind::Store, pc)?;
            self.pmp_check(pa, size, Kind::Store, pc, addr)?;
        }
        if soc_register(pa).is_some() || pa > self.mem_size || size > self.mem_size - pa {
            let c = if op == 0x48 {
                cause::LOAD_ACCESS
            } else {
                cause::STORE_ACCESS
            };
            return Err(Trap::new(c, pc, addr));
        }
        let mut buf = [0u8; 8];
        buf[..size as usize].copy_from_slice(&self.mem[pa as usize..(pa + size) as usize]);
        let old = u64::from_le_bytes(buf);
        if op == 0x48 {
            self.reservation = Some(pa & !(CACHE_LINE - 1));
            self.wr(rd, sext(old, (8 * size) as u32) as u64, pc);
            return Ok(());
        }
        if op == 0x49 {
            let success = self.reservation == Some(pa & !(CACHE_LINE - 1));
            self.reservation = None;
            if success {
                let bytes = src.to_le_bytes();
                self.mem[pa as usize..(pa + size) as usize]
                    .copy_from_slice(&bytes[..size as usize]);
            }
            self.wr(rd, if success { 0 } else { 1 }, pc);
            return Ok(());
        }
        let bits = (8 * size) as u32;
        let mask = if bits >= 64 { MASK64 } else { (1u64 << bits) - 1 };
        let operand = src & mask;
        let new = match operation {
            0 => old.wrapping_add(operand) & mask,
            1 => operand,
            2 => old ^ operand,
            3 => old & operand,
            4 => old | operand,
            5 => {
                if sext(old, bits) <= sext(operand, bits) {
                    old
                } else {
                    operand
                }
            }
            6 => {
                if sext(old, bits) >= sext(operand, bits) {
                    old
                } else {
                    operand
                }
            }
            7 => old.min(operand),
            _ => old.max(operand),
        };
        let bytes = new.to_le_bytes();
        self.mem[pa as usize..(pa + size) as usize].copy_from_slice(&bytes[..size as usize]);
        self.drop_reservation(pa);
        self.wr(rd, sext(old, bits) as u64, pc);
        Ok(())
    }

    fn fp_rm(&self, rm_field: u32, pc: u64, word: u32) -> TRes<u32> {
        let rm = if rm_field == 7 {
            ((self.csrs[CSR_FCSR] >> 5) & 0x7) as u32
        } else {
            rm_field
        };
        if rm > 4 {
            return Err(Trap::illegal(pc, word));
        }
        Ok(rm)
    }
    fn fp(
        &mut self,
        op: u32,
        rd: usize,
        rs1: usize,
        rs2: usize,
        funct: u32,
        imm15: i64,
        pc: u64,
        word: u32,
    ) -> TRes<()> {
        if self.csrs[CSR_SSTATUS] & SS_FS == 0 {
            return Err(Trap::illegal(pc, word));
        }
        let ftz = self.csrs[CSR_FCSR] & (1 << 8) != 0;
        let a64 = self.vregs[rs1] as u64;
        let b64 = self.vregs[rs2] as u64;
        if op == 0x30 || op == 0x31 {
            let size = if op == 0x30 { 4 } else { 8 };
            let raw = self.read_mem(self.regs[rs1].wrapping_add(imm15 as u64), size, pc)?;
            self.wr_fp(rd, if size == 4 { fp_box(0, raw) } else { raw }, pc);
            self.fp_dirty(0);
            return Ok(());
        }
        if op == 0x32 || op == 0x33 {
            let size: u64 = if op == 0x32 { 4 } else { 8 };
            let data = self.vregs[rd] as u64 & if size == 4 { 0xFFFF_FFFF } else { MASK64 };
            self.write_mem(self.regs[rs1].wrapping_add(imm15 as u64), size, data, pc)?;
            self.trace_store(pc);
            self.fp_dirty(0);
            return Ok(());
        }
        if op == 0x34 {
            let fmt = (funct >> 7) & 0x7;
            let operation = funct & 0xF;
            if fmt > 1 || operation > 12 {
                return Err(Trap::illegal(pc, word));
            }
            let rm = self.fp_rm((funct >> 4) & 0x7, pc, word)?;
            if operation == 4 && rs2 != 0 {
                return Err(Trap::illegal(pc, word));
            }
            let mut a = fp_parse(fmt, a64);
            let mut b = fp_parse(fmt, b64);
            if operation <= 4 {
                a = fp_flush(a, ftz);
                b = fp_flush(b, ftz);
            }
            let (result, flags) = match operation {
                0 => fp_addsub(fmt, a, b, rm, ftz),
                1 => {
                    b.sign ^= 1;
                    fp_addsub(fmt, a, b, rm, ftz)
                }
                2 => fp_mul(fmt, a, b, rm, ftz),
                3 => fp_div(fmt, a, b, rm, ftz),
                4 => fp_sqrt(fmt, a, rm, ftz),
                5 => fp_minmax(fmt, a, b, false),
                6 => fp_minmax(fmt, a, b, true),
                7..=9 => {
                    let cmp = fp_compare(&a, &b);
                    let (value, flags) = match cmp {
                        None => {
                            let flags = if operation != 7 || snan(&a) || snan(&b) {
                                FP_NV
                            } else {
                                0
                            };
                            (0, flags)
                        }
                        Some(c) => {
                            let v = match operation {
                                7 => c == 0,
                                8 => c < 0,
                                _ => c <= 0,
                            };
                            (v as u64, 0)
                        }
                    };
                    self.wr(rd, value, pc);
                    self.fp_dirty(flags);
                    return Ok(());
                }
                _ => {
                    let nbits = fp_fmt(fmt).4;
                    let sign_b = (b64 >> (nbits - 1)) & 1;
                    let sign = match operation {
                        10 => sign_b,
                        11 => sign_b ^ 1,
                        _ => ((a64 >> (nbits - 1)) & 1) ^ sign_b,
                    };
                    let magnitude = a64 & ((1u64 << (nbits - 1)) - 1);
                    (fp_box(fmt, (sign << (nbits - 1)) | magnitude), 0)
                }
            };
            self.wr_fp(rd, result, pc);
            self.fp_dirty(flags);
            return Ok(());
        }
        if op == 0x35 {
            let fmt = (funct >> 4) & 0x1;
            let variant = (funct >> 2) & 0x3;
            if funct & 0x3 != 0 {
                return Err(Trap::illegal(pc, word));
            }
            let rm = self.fp_rm(7, pc, word)?;
            let rs3 = ((word >> 5) & 0x1F) as usize;
            let a = fp_flush(fp_parse(fmt, a64), ftz);
            let b = fp_flush(fp_parse(fmt, b64), ftz);
            let c = fp_flush(fp_parse(fmt, self.vregs[rs3] as u64), ftz);
            let (result, flags) = fp_fma(fmt, a, b, c, variant, rm, ftz);
            self.wr_fp(rd, result, pc);
            self.fp_dirty(flags);
            return Ok(());
        }
        // FP_MV
        let operation = funct & 0x7F;
        if rs2 != 0 || operation > 23 {
            return Err(Trap::illegal(pc, word));
        }
        let rm = self.fp_rm((funct >> 7) & 0x7, pc, word)?;
        let flags;
        match operation {
            0 => {
                let (r, f) = fp_convert(0, 1, fp_parse(1, a64), rm, ftz);
                self.wr_fp(rd, r, pc);
                flags = f;
            }
            1 => {
                let (r, f) = fp_convert(1, 0, fp_parse(0, a64), rm, ftz);
                self.wr_fp(rd, r, pc);
                flags = f;
            }
            2..=9 => {
                // FCVT.W/WU/L/LU . S/D
                let fmt = if operation <= 5 { 0 } else { 1 };
                let width = if matches!(operation, 2 | 3 | 6 | 7) { 32 } else { 64 };
                let signed = matches!(operation, 2 | 4 | 6 | 8);
                let (v, f) = fp_to_int(fmt, fp_parse(fmt, a64), width, signed, rm, ftz);
                self.wr(rd, v, pc);
                flags = f;
            }
            10..=17 => {
                let fmt = if operation <= 13 { 0 } else { 1 };
                let gpr = self.regs[rs1];
                let value: i128 = match operation % 4 {
                    2 => s32(gpr) as i128,                    // W
                    3 => (gpr & 0xFFFF_FFFF) as i128,         // WU
                    0 => gpr as i64 as i128,                  // L (14,10? see below)
                    _ => gpr as i128,                         // LU
                };
                // operation%4: 10->2 W, 11->3 WU, 12->0 L, 13->1 LU,
                //              14->2 W, 15->3 WU, 16->0 L, 17->1 LU. OK.
                let (r, f) = fp_from_int(fmt, value, rm, ftz);
                self.wr_fp(rd, r, pc);
                flags = f;
            }
            18 => {
                self.wr(rd, s32(a64) as u64, pc);
                flags = 0;
            }
            19 => {
                self.wr_fp(rd, fp_box(0, self.regs[rs1] & 0xFFFF_FFFF), pc);
                flags = 0;
            }
            20 => {
                self.wr(rd, a64, pc);
                flags = 0;
            }
            21 => {
                self.wr_fp(rd, self.regs[rs1], pc);
                flags = 0;
            }
            _ => {
                let fmt = operation - 22;
                self.wr(rd, fp_class(&fp_parse(fmt, a64)), pc);
                flags = 0;
            }
        }
        self.fp_dirty(flags);
        Ok(())
    }
}

impl Cpu {
    fn vector(
        &mut self,
        op: u32,
        rd: usize,
        rs1: usize,
        rs2: usize,
        funct: u32,
        pc: u64,
        word: u32,
    ) -> TRes<()> {
        if self.csrs[CSR_SSTATUS] & SS_VS == 0 {
            return Err(Trap::illegal(pc, word));
        }
        let ftz = self.csrs[CSR_FCSR] & (1 << 8) != 0;
        let width = (funct >> 7) & 0x7;
        let operation = (funct >> 3) & 0xF;
        let mask_reg = (funct & 0x7) as usize;
        let kmask = self.kregs[mask_reg];
        let illegal = || Trap::illegal(pc, word);
        if op == 0x38 || op == 0x39 {
            let imm12 = sext(((word >> 3) & 0xFFF) as u64, 12);
            let addr = self.regs[rs1].wrapping_add((imm12 << 4) as u64);
            let active: Vec<usize> = (0..16).filter(|&i| kmask >> i & 1 != 0).collect();
            let mut pa = addr;
            if !active.is_empty() {
                if addr % 16 != 0 {
                    let c = if op == 0x38 {
                        cause::MISALIGNED_LOAD
                    } else {
                        cause::MISALIGNED_STORE
                    };
                    return Err(Trap::new(c, pc, addr));
                }
                let kind = if op == 0x38 { Kind::Load } else { Kind::Store };
                pa = self.translate(addr, kind, pc)?;
                for &i in &active {
                    self.pmp_check(pa + i as u64, 1, kind, pc, addr)?;
                    if pa + i as u64 >= self.mem_size {
                        return Err(Trap::new(kind.access_cause(), pc, addr));
                    }
                }
            }
            if op == 0x38 {
                let mut result = self.vregs[rd];
                for &i in &active {
                    result = (result & !(0xFFu128 << (8 * i)))
                        | ((self.mem[(pa as usize) + i] as u128) << (8 * i));
                }
                self.wr_vec(rd, result, pc);
            } else {
                let data = self.vregs[rd];
                for &i in &active {
                    self.mem[(pa as usize) + i] = (data >> (8 * i)) as u8;
                }
                if !active.is_empty() {
                    self.drop_reservation(pa);
                }
                self.trace_store(pc);
            }
            self.vec_dirty(0, false);
            return Ok(());
        }
        if width > 5 {
            return Err(illegal());
        }
        let ebits: u32 = [8, 16, 32, 64, 32, 64][width as usize];
        let lanes = (128 / ebits) as usize;
        let emask: u128 = (1u128 << ebits) - 1;
        let is_fp = width >= 4;
        let fmt = width.wrapping_sub(4);
        let lane = |val: u128, i: usize| -> u128 { (val >> (i as u32 * ebits)) & emask };
        let slane = |val: u128, i: usize| -> i128 { sext(lane(val, i) as u64, ebits) as i128 };
        // sext() only handles <=64 bits; ebits<=64 so lane fits u64.
        let merge = |old: u128, new: &[i128], lane_bits: u32, count: usize| -> u128 {
            let mut result = old;
            let lm: u128 = (1u128 << lane_bits) - 1;
            for i in 0..count {
                if kmask >> i & 1 != 0 {
                    result = (result & !(lm << (i as u32 * lane_bits)))
                        | (((new[i] as u128) & lm) << (i as u32 * lane_bits));
                }
            }
            result
        };
        let a128 = self.vregs[rs1];
        let b128 = self.vregs[rs2];
        let old = self.vregs[rd];
        let fp_gate = |cpu: &Cpu| -> TRes<u32> {
            if cpu.csrs[CSR_SSTATUS] & SS_FS == 0 {
                return Err(illegal());
            }
            let rm = ((cpu.csrs[CSR_FCSR] >> 5) & 0x7) as u32;
            if rm > 4 {
                return Err(illegal());
            }
            Ok(rm)
        };
        if op == 0x3A {
            // V_R: operation 0..15 all defined.
            let mut flags = 0u64;
            if operation == 11 || operation == 12 {
                // VCMP_EQ / VCMP_LT -> mask register
                if rd >> 3 != 0 {
                    return Err(illegal());
                }
                if is_fp {
                    fp_gate(self)?;
                }
                let mut result = 0u64;
                for i in 0..lanes {
                    if kmask >> i & 1 == 0 {
                        continue;
                    }
                    let hit = if is_fp {
                        let fa = fp_parse(fmt, fp_box(fmt, lane(a128, i) as u64));
                        let fb = fp_parse(fmt, fp_box(fmt, lane(b128, i) as u64));
                        match fp_compare(&fa, &fb) {
                            None => {
                                if operation == 12 || snan(&fa) || snan(&fb) {
                                    flags |= FP_NV;
                                }
                                false
                            }
                            Some(c) => {
                                if operation == 11 {
                                    c == 0
                                } else {
                                    c < 0
                                }
                            }
                        }
                    } else if operation == 11 {
                        lane(a128, i) == lane(b128, i)
                    } else {
                        slane(a128, i) < slane(b128, i)
                    };
                    if hit {
                        result |= 1 << i;
                    }
                }
                self.wr_mask(rd, result, pc);
                self.vec_dirty(flags, is_fp);
                return Ok(());
            }
            if operation == 13 {
                // VSHUFFLE
                if width != 0 {
                    return Err(illegal());
                }
                let new: Vec<i128> = (0..16)
                    .map(|i| ((a128 >> (8 * (lane(b128, i) & 15) as u32)) & 0xFF) as i128)
                    .collect();
                let r = merge(old, &new, ebits, lanes);
                self.wr_vec(rd, r, pc);
                self.vec_dirty(0, false);
                return Ok(());
            }
            if operation == 14 {
                // VDOT s8
                if width != 2 {
                    return Err(illegal());
                }
                let mut new = Vec::new();
                for i in 0..4 {
                    let mut acc = s32((old >> (32 * i)) as u64) as i128;
                    for j in 0..4 {
                        acc += sext((a128 >> (8 * (4 * i + j))) as u64 & 0xFF, 8) as i128
                            * sext((b128 >> (8 * (4 * i + j))) as u64 & 0xFF, 8) as i128;
                    }
                    new.push(acc & 0xFFFF_FFFF);
                }
                let r = merge(old, &new, ebits, lanes);
                self.wr_vec(rd, r, pc);
                self.vec_dirty(0, false);
                return Ok(());
            }
            if operation == 15 {
                // VFMA
                if !is_fp {
                    return Err(illegal());
                }
                let rm = fp_gate(self)?;
                let mut new = Vec::new();
                for i in 0..lanes {
                    if kmask >> i & 1 == 0 {
                        new.push(0);
                        continue;
                    }
                    let fa = fp_flush(fp_parse(fmt, fp_box(fmt, lane(a128, i) as u64)), ftz);
                    let fb = fp_flush(fp_parse(fmt, fp_box(fmt, lane(b128, i) as u64)), ftz);
                    let fc = fp_flush(fp_parse(fmt, fp_box(fmt, lane(old, i) as u64)), ftz);
                    let (bits, fl) = fp_fma(fmt, fa, fb, fc, 0, rm, ftz);
                    flags |= fl;
                    new.push((bits as u128 & emask) as i128);
                }
                let r = merge(old, &new, ebits, lanes);
                self.wr_vec(rd, r, pc);
                self.vec_dirty(flags, true);
                return Ok(());
            }
            if matches!(operation, 8 | 9 | 10) && is_fp {
                return Err(illegal());
            }
            let fp_arith = is_fp && operation <= 4;
            let rm = if fp_arith { fp_gate(self)? } else { 0 };
            let mut new = Vec::new();
            for i in 0..lanes {
                if fp_arith && kmask >> i & 1 == 0 {
                    new.push(0);
                    continue;
                }
                let x = lane(a128, i);
                let y = lane(b128, i);
                let sx = slane(a128, i);
                let sy = slane(b128, i);
                if fp_arith {
                    let mut fa = fp_parse(fmt, fp_box(fmt, x as u64));
                    let mut fb = fp_parse(fmt, fp_box(fmt, y as u64));
                    if operation <= 2 {
                        fa = fp_flush(fa, ftz);
                        fb = fp_flush(fb, ftz);
                    }
                    let (bits, fl) = match operation {
                        0 => fp_addsub(fmt, fa, fb, rm, ftz),
                        1 => {
                            fb.sign ^= 1;
                            fp_addsub(fmt, fa, fb, rm, ftz)
                        }
                        2 => fp_mul(fmt, fa, fb, rm, ftz),
                        3 => fp_minmax(fmt, fa, fb, false),
                        _ => fp_minmax(fmt, fa, fb, true),
                    };
                    flags |= fl;
                    new.push((bits as u128 & emask) as i128);
                } else {
                    let v: i128 = match operation {
                        0 => (x + y) as i128,
                        1 => (x as i128) - (y as i128),
                        2 => (x * y) as i128,
                        3 => sx.min(sy),
                        4 => sx.max(sy),
                        5 => (x & y) as i128,
                        6 => (x | y) as i128,
                        7 => (x ^ y) as i128,
                        8 => (x << ((y as u32) & (ebits - 1))) as i128,
                        9 => (x >> ((y as u32) & (ebits - 1))) as i128,
                        _ => sx >> ((y as u32) & (ebits - 1)),
                    };
                    new.push(v);
                }
            }
            let r = merge(old, &new, ebits, lanes);
            self.wr_vec(rd, r, pc);
            self.vec_dirty(flags, fp_arith);
            return Ok(());
        }
        if op == 0x3B {
            // V_R2
            if operation > 8 {
                return Err(illegal());
            }
            match operation {
                0 | 1 => {
                    if is_fp {
                        return Err(illegal());
                    }
                    let lo: i128 = -(1i128 << (ebits - 1));
                    let hi: i128 = (1i128 << (ebits - 1)) - 1;
                    let new: Vec<i128> = (0..lanes)
                        .map(|i| {
                            let v = if operation == 0 {
                                slane(a128, i) + slane(b128, i)
                            } else {
                                slane(a128, i) - slane(b128, i)
                            };
                            v.clamp(lo, hi)
                        })
                        .collect();
                    let r = merge(old, &new, ebits, lanes);
                    self.wr_vec(rd, r, pc);
                }
                2 => {
                    // VMUL_WIDE
                    if width > 1 {
                        return Err(illegal());
                    }
                    let new: Vec<i128> = (0..lanes / 2)
                        .map(|i| slane(a128, i) * slane(b128, i))
                        .collect();
                    let r = merge(old, &new, ebits * 2, lanes / 2);
                    self.wr_vec(rd, r, pc);
                }
                3 => {
                    // VQMOVN
                    if width != 0 {
                        return Err(illegal());
                    }
                    let mut new = Vec::new();
                    for i in 0..4 {
                        let mut v = s32((a128 >> (32 * i)) as u64) as i128;
                        let sh = ((b128 >> (32 * i)) as u64 & 0xFFFF_FFFF) & 31;
                        if sh != 0 {
                            v = (v + (1i128 << (sh - 1))) >> sh;
                        }
                        new.push(v.clamp(-128, 127));
                    }
                    let r = merge(old, &new, 8, 4);
                    self.wr_vec(rd, r, pc);
                }
                4 => {
                    // VDOT_U8S8
                    if width != 2 {
                        return Err(illegal());
                    }
                    let mut new = Vec::new();
                    for i in 0..4 {
                        let mut acc = s32((old >> (32 * i)) as u64) as i128;
                        for j in 0..4 {
                            acc += (((a128 >> (8 * (4 * i + j))) as u64 & 0xFF) as i128)
                                * sext((b128 >> (8 * (4 * i + j))) as u64 & 0xFF, 8) as i128;
                        }
                        new.push(acc & 0xFFFF_FFFF);
                    }
                    let r = merge(old, &new, ebits, lanes);
                    self.wr_vec(rd, r, pc);
                }
                5 | 6 | 8 => {
                    if rs2 != 0 {
                        return Err(illegal());
                    }
                    let new: Vec<i128> = if operation == 5 {
                        // VABS
                        (0..lanes)
                            .map(|i| {
                                if is_fp {
                                    (lane(a128, i) & (emask >> 1)) as i128
                                } else {
                                    let s = slane(a128, i);
                                    if s == -(1i128 << (ebits - 1)) {
                                        s
                                    } else {
                                        s.abs()
                                    }
                                }
                            })
                            .collect()
                    } else if operation == 6 {
                        (0..lanes).map(|i| !(lane(a128, i) as i128)).collect()
                    } else {
                        // VDEINTERLEAVE
                        let mut v: Vec<i128> =
                            (0..lanes / 2).map(|i| lane(a128, 2 * i) as i128).collect();
                        v.extend((0..lanes / 2).map(|i| lane(a128, 2 * i + 1) as i128));
                        v
                    };
                    let r = merge(old, &new, ebits, lanes);
                    self.wr_vec(rd, r, pc);
                }
                _ => {
                    // VINTERLEAVE
                    let mut new = Vec::new();
                    for i in 0..lanes / 2 {
                        new.push(lane(a128, i) as i128);
                        new.push(lane(b128, i) as i128);
                    }
                    let r = merge(old, &new, ebits, lanes);
                    self.wr_vec(rd, r, pc);
                }
            }
            self.vec_dirty(0, false);
            return Ok(());
        }
        if op == 0x3C {
            // V_BCAST
            if operation > 2 {
                return Err(illegal());
            }
            let elem: u128 = match operation {
                0 => {
                    if rs2 != 0 {
                        return Err(illegal());
                    }
                    self.regs[rs1] as u128 & emask
                }
                1 => {
                    if rs2 != 0 {
                        return Err(illegal());
                    }
                    a128 & emask
                }
                _ => {
                    if rs2 >> 4 != 0 {
                        return Err(illegal());
                    }
                    lane(a128, (rs2 & 0xF) & (lanes - 1))
                }
            };
            let new = vec![elem as i128; lanes];
            let r = merge(old, &new, ebits, lanes);
            self.wr_vec(rd, r, pc);
            self.vec_dirty(0, false);
            return Ok(());
        }
        // V_I (0x3D)
        if !matches!(operation, 0 | 1 | 2 | 3 | 8 | 9 | 10 | 11 | 12 | 13) {
            return Err(illegal());
        }
        let imm5 = rs2;
        if operation >= 8 {
            // mask logic
            if width != 0 || mask_reg != 0 {
                return Err(illegal());
            }
            if operation == 13 {
                // KMOV_X_K
                if rs1 >> 3 != 0 {
                    return Err(illegal());
                }
                let v = self.kregs[rs1];
                self.wr(rd, v, pc);
                self.vec_dirty(0, false);
                return Ok(());
            }
            if rd >> 3 != 0 {
                return Err(illegal());
            }
            match operation {
                12 => {
                    let v = self.regs[rs1] & 0xFFFF;
                    self.wr_mask(rd, v, pc);
                }
                11 => {
                    if rs1 >> 3 != 0 || imm5 != 0 {
                        return Err(illegal());
                    }
                    let v = !self.kregs[rs1];
                    self.wr_mask(rd, v, pc);
                }
                _ => {
                    if rs1 >> 3 != 0 || imm5 >> 3 != 0 {
                        return Err(illegal());
                    }
                    let (x, y) = (self.kregs[rs1], self.kregs[imm5]);
                    let v = match operation {
                        8 => x & y,
                        9 => x | y,
                        _ => x ^ y,
                    };
                    self.wr_mask(rd, v, pc);
                }
            }
            self.vec_dirty(0, false);
            return Ok(());
        }
        if operation == 0 {
            // VSPLAT
            if rs1 != 0 || is_fp {
                return Err(illegal());
            }
            let elem = (sext(imm5 as u64, 5) as u128) & emask;
            let new = vec![elem as i128; lanes];
            let r = merge(old, &new, ebits, lanes);
            self.wr_vec(rd, r, pc);
        } else {
            if is_fp {
                return Err(illegal());
            }
            let sh = (imm5 as u32) & (ebits - 1);
            let new: Vec<i128> = (0..lanes)
                .map(|i| {
                    let x = lane(a128, i);
                    match operation {
                        1 => (x << sh) as i128,
                        2 => (x >> sh) as i128,
                        _ => slane(a128, i) >> sh,
                    }
                })
                .collect();
            let r = merge(old, &new, ebits, lanes);
            self.wr_vec(rd, r, pc);
        }
        self.vec_dirty(0, false);
        Ok(())
    }

    fn system(&mut self, funct15: u64, rd: usize, rs1: usize, pc: u64, word: u32) -> TRes<u64> {
        if rd != 0 || rs1 != 0 {
            return Err(Trap::illegal(pc, word));
        }
        match funct15 {
            0 => Err(Trap::new(
                if self.mode == Mode::S {
                    cause::ECALL_S
                } else {
                    cause::ECALL_U
                },
                pc,
                0,
            )),
            1 => Err(Trap::new(cause::BREAKPOINT, pc, 0)),
            3 => {
                // ERET
                if self.mode == Mode::U {
                    return Err(Trap::illegal(pc, word));
                }
                let mut status = self.csrs[CSR_SSTATUS];
                self.mode = if status & SS_SPP != 0 { Mode::U } else { Mode::S };
                status &= !SS_SIE;
                if status & SS_SPIE != 0 {
                    status |= SS_SIE;
                }
                status |= SS_SPIE;
                self.csrs[CSR_SSTATUS] = status & SSTATUS_MASK;
                self.reservation = None;
                Ok(self.csrs[CSR_SEPC])
            }
            2 => {
                if self.mode == Mode::U {
                    return Err(Trap::illegal(pc, word));
                }
                self.wfi_fast_forward();
                Ok(pc.wrapping_add(4))
            }
            6 => {
                if self.mode == Mode::U {
                    return Err(Trap::illegal(pc, word));
                }
                self.tlb_flush();
                Ok(pc.wrapping_add(4))
            }
            4 | 5 => Ok(pc.wrapping_add(4)),
            _ => Err(Trap::illegal(pc, word)),
        }
    }

    fn csr_read(&self, idx: usize) -> u64 {
        if idx == CSR_SIP {
            self.sip_read()
        } else {
            self.csrs[idx]
        }
    }
    fn csr_write(&mut self, idx: usize, mut value: u64) {
        match idx {
            CSR_SSTATUS => value &= SSTATUS_MASK,
            CSR_SIE => value &= IRQ_MASK,
            CSR_SIP => value &= 1 << IRQ_SS,
            CSR_FCSR => value &= 0x1FF,
            CSR_SEPC => value &= !0x3,
            CSR_PTBR => value &= PTBR_MASK,
            CSR_PMPCFG0 => {
                let old = self.csrs[CSR_PMPCFG0];
                let mut out = old;
                for i in 0..8 {
                    if (old >> (8 * i)) & 0x80 != 0 {
                        continue;
                    }
                    let byte = (value >> (8 * i)) & 0x9F;
                    out = (out & !(0xFFu64 << (8 * i))) | (byte << (8 * i));
                }
                value = out;
            }
            CSR_PMPADDR0..=CSR_PMPADDR0_PLUS7 => {
                let i = idx - CSR_PMPADDR0;
                if (self.csrs[CSR_PMPCFG0] >> (8 * i)) & 0x80 != 0 {
                    return;
                }
            }
            _ => {}
        }
        self.csrs[idx] = value;
    }
    fn csr(&mut self, op: u32, rd: usize, rs1: usize, csr_num: u64, pc: u64, word: u32) -> TRes<()> {
        let idx = match csr_by_num(csr_num) {
            Some(i) => i,
            None => return Err(Trap::illegal(pc, word)),
        };
        if self.mode == Mode::U && !csr_u_accessible(idx) {
            return Err(Trap::illegal(pc, word));
        }
        if idx == CSR_FCSR && self.csrs[CSR_SSTATUS] & SS_FS == 0 {
            return Err(Trap::illegal(pc, word));
        }
        let old = self.csr_read(idx);
        let src = if op >= 0x44 { rs1 as u64 } else { self.regs[rs1] };
        let writes = !(matches!(op, 0x42 | 0x43 | 0x45 | 0x46) && rs1 == 0);
        if writes {
            if csr_read_only(idx) {
                return Err(Trap::illegal(pc, word));
            }
            let new = match op {
                0x41 | 0x44 => src,
                0x42 | 0x45 => old | src,
                _ => old & !src,
            };
            self.csr_write(idx, new);
            if idx == CSR_FCSR {
                self.fp_dirty(0);
            }
        }
        self.wr(rd, old, pc);
        Ok(())
    }

    fn alu_r(&self, funct: u32, a: u64, b: u64, rs2_field: usize, pc: u64, word: u32) -> TRes<u64> {
        if funct > 40 {
            return Err(Trap::illegal(pc, word));
        }
        // Unary: CLZ CTZ POPCNT REV8 SEXT_B/H/W
        if matches!(funct, 20 | 21 | 22 | 27 | 38 | 39 | 40) && rs2_field != 0 {
            return Err(Trap::illegal(pc, word));
        }
        let sa = a as i64;
        let sb = b as i64;
        let a32 = a & 0xFFFF_FFFF;
        let b32 = b & 0xFFFF_FFFF;
        let r: u64 = match funct {
            0 => a.wrapping_add(b),
            1 => a.wrapping_sub(b),
            2 => a & b,
            3 => a | b,
            4 => a ^ b,
            5 => a << (b & 63),
            6 => a >> (b & 63),
            7 => (sa >> (b & 63)) as u64,
            8 => (sa < sb) as u64,
            9 => (a < b) as u64,
            10 => a.wrapping_mul(b),
            11 => ((sa as i128 * sb as i128) >> 64) as u64,
            12 => ((sa as i128 * b as i128) >> 64) as u64,
            13 => ((a as u128 * b as u128) >> 64) as u64,
            14 | 15 => {
                if sb == 0 {
                    MASK64
                } else if sa == i64::MIN && sb == -1 {
                    sa as u64
                } else {
                    (sa / sb) as u64
                }
            }
            16 | 17 => {
                // 16 REM (signed), 17 REMU handled below via funct check
                if funct == 16 {
                    if sb == 0 {
                        a
                    } else if sa == i64::MIN && sb == -1 {
                        0
                    } else {
                        (sa % sb) as u64
                    }
                } else if b == 0 {
                    a
                } else {
                    a % b
                }
            }
            18 => a.rotate_left((b & 63) as u32),
            19 => a.rotate_right((b & 63) as u32),
            20 => a.leading_zeros() as u64,
            21 => a.trailing_zeros() as u64,
            22 => a.count_ones() as u64,
            23 => sa.min(sb) as u64,
            24 => sa.max(sb) as u64,
            25 => a.min(b),
            26 => a.max(b),
            27 => a.swap_bytes(),
            28 => s32(a32.wrapping_add(b32)) as u64,
            29 => s32(a32.wrapping_sub(b32)) as u64,
            30 => s32(a32 << (b & 31)) as u64,
            31 => s32(a32 >> (b & 31)) as u64,
            32 => s32((s32(a) >> (b & 31)) as u64) as u64,
            33 => s32(a32.wrapping_mul(b32)) as u64,
            34 => {
                let (x, y) = (s32(a), s32(b));
                if y == 0 {
                    MASK64
                } else if x == -(1i64 << 31) && y == -1 {
                    x as u64
                } else {
                    (x / y) as u64
                }
            }
            35 => {
                if b32 == 0 {
                    MASK64
                } else {
                    s32(a32 / b32) as u64
                }
            }
            36 => {
                let (x, y) = (s32(a), s32(b));
                if y == 0 {
                    x as u64
                } else if x == -(1i64 << 31) && y == -1 {
                    0
                } else {
                    (x % y) as u64
                }
            }
            37 => {
                if b32 == 0 {
                    s32(a) as u64
                } else {
                    s32(a32 % b32) as u64
                }
            }
            38 => sext(a, 8) as u64,
            39 => sext(a, 16) as u64,
            _ => s32(a) as u64,
        };
        // DIVU (15) is not signed DIV: fix up (funct 14=DIV, 15=DIVU).
        if funct == 15 {
            return Ok(if b == 0 { MASK64 } else { a / b });
        }
        Ok(r)
    }
}
const CSR_PMPADDR0_PLUS7: usize = CSR_PMPADDR0 + 7;
