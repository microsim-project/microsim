//! The G0's PLL, as RCC_PLLCFGR sets it up: RM0444 rev 6 sections 5.2.4 and
//! 5.4.4.
//!
//! The PLL divides its input by M, multiplies it by N in the VCO, and divides
//! the VCO by P, Q and R into its three outputs. Frequencies are kept as
//! fractions, as the input divided by M need not be a whole number of hertz.
//! The input is HSI16 or the HSE, as PLLSRC selects it, and the caller gives
//! its frequency.

use microsim_core::PeripheralFault;

pub const PLLSRC: u32 = 0b11;
pub const PLLSRC_HSI16: u32 = 0b10;
pub const PLLSRC_HSE: u32 = 0b11;
pub const PLLM: u32 = 0b111 << 4;
pub const PLLN: u32 = 0x7F << 8;
pub const PLLPEN: u32 = 1 << 16;
pub const PLLP: u32 = 0b1_1111 << 17;
pub const PLLQEN: u32 = 1 << 24;
pub const PLLQ: u32 = 0b111 << 25;
pub const PLLREN: u32 = 1 << 28;
pub const PLLR: u32 = 0b111 << 29;
/// The output enables, which may change while the PLL runs.
pub const ENABLES: u32 = PLLPEN | PLLQEN | PLLREN;
/// The bits of RCC_PLLCFGR. The others are reserved.
pub const BITS: u32 = PLLSRC | PLLM | PLLN | ENABLES | PLLP | PLLQ | PLLR;
/// RCC_PLLCFGR after reset: N = 16, the rest 0.
pub const RESET: u32 = 0x0000_1000;

/// A frequency range in hertz, both ends included.
type Range = (u64, u64);

/// The limits of the VCO and of the P, Q and R outputs in a voltage range.
struct Limits {
    vco: Range,
    p: Range,
    q: Range,
    r: Range,
}

/// DS12232 rev 5 table 43, and RM0444 rev 6 table 36, which agree but for
/// PLLQCLK in range 2.
// Sources disagree, and no hardware test settles it: RM0444 table 36 gives
// PLLQCLK in range 2 at most 32 MHz, DS12232 table 43 33 MHz. The model takes
// the lower.
const LIMITS: [Limits; 2] = [
    Limits {
        vco: (96_000_000, 344_000_000),
        p: (3_090_000, 122_000_000),
        q: (12_000_000, 128_000_000),
        r: (12_000_000, 64_000_000),
    },
    Limits {
        vco: (96_000_000, 128_000_000),
        p: (3_090_000, 40_000_000),
        q: (12_000_000, 32_000_000),
        r: (12_000_000, 16_000_000),
    },
];

/// DS12232 rev 5 table 43: fPLL_IN, the input after M, is 2.66 to 16 MHz.
const INPUT: Range = (2_660_000, 16_000_000);

/// PLLM's division factor, 1 to 8.
fn m(pllcfgr: u32) -> u64 {
    u64::from((pllcfgr & PLLM) >> 4) + 1
}

/// PLLN's multiplication factor, as written.
fn n(pllcfgr: u32) -> u64 {
    u64::from((pllcfgr & PLLN) >> 8)
}

/// The VCO's frequency, as a fraction, from the input at `hz`.
fn vco(pllcfgr: u32, hz: u64) -> (u64, u64) {
    (hz * n(pllcfgr), m(pllcfgr))
}

/// Whether the fraction `(numerator, denominator)` is within `range`.
fn within((numerator, denominator): (u64, u64), (min, max): Range) -> bool {
    min * denominator <= numerator && numerator <= max * denominator
}

/// An output: its enable, its divider field, what its reserved divider and
/// a frequency outside its limits are, and its limits.
struct Output {
    enable: u32,
    field: u32,
    reserved: &'static str,
    too_fast: &'static str,
    limits: fn(&Limits) -> Range,
}

const OUTPUTS: [Output; 3] = [
    Output {
        enable: PLLPEN,
        field: PLLP,
        reserved: "the reserved PLLP value 00000 in RCC_PLLCFGR",
        too_fast: "a PLLPCLK frequency outside the voltage range's limits (DS12232 rev 5 table 43)",
        limits: |limits| limits.p,
    },
    Output {
        enable: PLLQEN,
        field: PLLQ,
        reserved: "the reserved PLLQ value 000 in RCC_PLLCFGR",
        too_fast: "a PLLQCLK frequency outside the voltage range's limits (DS12232 rev 5 table 43)",
        limits: |limits| limits.q,
    },
    Output {
        enable: PLLREN,
        field: PLLR,
        reserved: "the reserved PLLR value 000 in RCC_PLLCFGR",
        too_fast: "a PLLRCLK frequency outside the voltage range's limits (DS12232 rev 5 table 43)",
        limits: |limits| limits.r,
    },
];

/// The division factor of an output's field: 001 gives 2, and so on. 0 is
/// reserved.
fn divider(pllcfgr: u32, field: u32) -> u64 {
    u64::from((pllcfgr & field) >> field.trailing_zeros()) + 1
}

fn unmodelled(what: &'static str) -> PeripheralFault {
    PeripheralFault::Unmodelled { what }
}

/// Check a write to RCC_PLLCFGR that the PLL's state allows: its reserved
/// bits and PLLSRC's reserved value.
pub fn check_write(pllcfgr: u32) -> Result<(), PeripheralFault> {
    if pllcfgr & !BITS != 0 {
        return Err(unmodelled("setting a reserved bit in an RCC register"));
    }
    match pllcfgr & PLLSRC {
        0b01 => Err(unmodelled("the reserved PLLSRC value 01 in RCC_PLLCFGR")),
        _ => Ok(()),
    }
}

/// Check that the PLL can start with `pllcfgr`, its input at `hz`, in
/// voltage range `range`: an input, PLLN, and the frequencies of the
/// input after M, the VCO and the enabled outputs.
///
/// RM0444 rev 6 section 5.4.4 gives PLLN's values 8 to 86, and its cautions
/// the limits of the input and the VCO.
pub fn check_start(pllcfgr: u32, hz: u64, range: usize) -> Result<(), PeripheralFault> {
    if pllcfgr & PLLSRC == 0 {
        return Err(unmodelled("starting the PLL with no input clock (RCC_PLLCFGR PLLSRC 00)"));
    }
    if !within((hz, m(pllcfgr)), INPUT) {
        return Err(unmodelled("a PLL input frequency after PLLM outside 2.66 to 16 MHz"));
    }
    if !(8..=86).contains(&n(pllcfgr)) {
        return Err(unmodelled("a reserved PLLN value in RCC_PLLCFGR (8 to 86 exist)"));
    }
    if !within(vco(pllcfgr, hz), LIMITS[range - 1].vco) {
        return Err(unmodelled(
            "a PLL VCO frequency outside the voltage range's limits (DS12232 rev 5 table 43)",
        ));
    }
    check_outputs(pllcfgr, pllcfgr & ENABLES, hz, range)
}

/// Check the outputs of `enabled` for a running PLL set up by `pllcfgr`,
/// its input at `hz`.
pub fn check_outputs(
    pllcfgr: u32,
    enabled: u32,
    hz: u64,
    range: usize,
) -> Result<(), PeripheralFault> {
    let (numerator, denominator) = vco(pllcfgr, hz);
    for output in OUTPUTS.iter().filter(|output| enabled & output.enable != 0) {
        if pllcfgr & output.field == 0 {
            return Err(unmodelled(output.reserved));
        }
        let hz = (numerator, denominator * divider(pllcfgr, output.field));
        if !within(hz, (output.limits)(&LIMITS[range - 1])) {
            return Err(unmodelled(output.too_fast));
        }
    }
    Ok(())
}

/// PLLRCLK's frequency as a fraction, from the input at `hz`.
pub fn r(pllcfgr: u32, hz: u64) -> (u64, u64) {
    let (numerator, denominator) = vco(pllcfgr, hz);
    (numerator, denominator * divider(pllcfgr, PLLR))
}

/// How many cycles of PLLQCLK there are in each cycle of a clock that
/// divides PLLRCLK by `prescaler`, if that is a whole number.
pub fn q_per(pllcfgr: u32, prescaler: u64) -> Option<u64> {
    let (q, cycles) = (divider(pllcfgr, PLLQ), divider(pllcfgr, PLLR) * prescaler);
    (cycles % q == 0).then_some(cycles / q)
}
