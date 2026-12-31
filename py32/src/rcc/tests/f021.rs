//! Tests of the PY32F021's RCC against its Reference Manual (Chinese) V0.5
//! ("RM") and its Datasheet (Chinese) V0.5 ("DS"), for what differs from the
//! PY32F031's.

use super::*;
use crate::py32f021;

const PWR_CR1: u32 = 0x4000_7000;
const DBP: u32 = 1 << 8;

/// The whole chip, seen from RCC, with RCC_BDCR open to writes.
fn chip() -> crate::testing::Bench {
    let mut b = crate::testing::Bench::with(Config::new(py32f021::device()), 0x4002_1000);
    b.or(0x4002_103C, 1 << 28).or(PWR_CR1, DBP);
    b
}

/// RM section 8.6.5: RCC_ECSCR has 0x0003_0003 after reset, though bits 17 and
/// 16 are reserved. Writing it back changes nothing.
#[test]
fn ecscr_starts_with_reserved_bits_at_1() {
    let mut b = chip();
    assert_eq!(b.read(ECSCR), 0x0003_0003);
    assert_eq!(b.set(ECSCR, 0x0003_0003).read(ECSCR), 0x0003_0003);
}

/// RM sections 8.6.5, 8.6.6, 8.6.8 and 8.6.18: where the PY32F031 has the LSE's
/// drive, start-up time, interrupt, security system, enable and bypass, and the
/// LSCO, the bits are reserved.
#[test]
fn the_bits_of_the_lse_are_refused() {
    for (offset, bits) in [
        (ECSCR, [1 << 16, 1 << 17, 1 << 20, 1 << 21].as_slice()),
        (CIER, &[LSERDYF]),
        (CICR, &[LSERDYF, LSECSSC]),
        (BDCR, &[LSEON, LSEBYP, LSECSSON, LSCOEN, LSCOSEL]),
    ] {
        for bit in bits {
            let mut b = chip();
            let value = b.read(offset) ^ bit;
            let text = b.refused(offset, value);
            assert!(text.contains("reserved on this chip"), "{offset:#x}, {bit:#x}: {text}");
        }
    }
}

/// RM sections 8.6.3, 8.6.17 and 8.6.18: SW, MCOSEL, LPTIMSEL and RTCSEL have
/// no LSE to select, whose values are reserved. The LSI is where it is on the
/// PY32F031.
#[test]
fn no_clock_can_be_the_lse() {
    for (offset, value) in
        [(CFGR, LSE), (CFGR, 0b0111 << 24), (CCIPR, LPTIM_LSE), (BDCR, RTCSEL_LSE)]
    {
        let text = chip().refused(offset, value);
        assert!(text.contains("this chip not"), "{offset:#x}, {value:#x}: {text}");
    }
    for (offset, value) in [(CFGR, 0b0110 << 24), (CCIPR, LPTIM_LSI), (BDCR, RTCSEL_LSI)] {
        let mut b = chip();
        assert_eq!(b.set(CSR, LSION).set(offset, value).read(offset), value, "{offset:#x}");
    }
}

/// DS table 5-12: tSU(HSE) is 1.6 ms at 4 MHz and 0.3 ms at 32 MHz, typical.
#[test]
fn a_crystal_starts_in_the_datasheets_time() {
    for (mhz, us) in [(4, 1_600), (18, 950), (32, 300)] {
        assert_eq!((F021.hse_start_up)(mhz * MHZ), Time::from_us(us), "{mhz} MHz");
    }
}
