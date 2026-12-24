//! Tests of the crystals of the HSE and the LSE, on whole chips.
//!
//! RM is the PY32F030 Reference Manual V1.6.

use microsim_core::sim::net::{Crystal, Element};
use microsim_core::units::Frequency;
use microsim_loader::Segment;

use super::*;
use crate::testing::{Bench, HSE_PADS, LSE_PADS, add_crystal};
use crate::{py32f002a, py32f030};

const BASE: u32 = 0x4002_1000;
/// GPIOA_MODER and GPIOF_MODER.
const GPIOA: u32 = 0x5000_0000;
const GPIOF: u32 = 0x5000_1400;

/// The PY32F030 with a crystal of `hz` on `pads` that gives no start-up time,
/// ports A and F clocked, DBP set, and HSE_FREQ set for `hz`.
fn bench(pads: [&str; 2], hz: u64) -> Bench {
    let mut b = bare();
    let ends = pads.map(|pad| b.mcu.pad(pad).unwrap());
    add_crystal(&mut b.mcu.sim, ends, b.mcu.rails.gnd, hz, None);
    let freq = if hz > 16_000_000 { 0b11 } else { 0b01 };
    b.set(ECSCR, ECSCR_RESET | freq << 2);
    b
}

/// The PY32F030 without a crystal.
fn bare() -> Bench {
    let mut b = Bench::new(BASE);
    b.set(0x34, 1 << 5 | 1).or(BASE + 0x3C, 1 << 28).or(0x4000_7000, 1 << 8);
    b
}

/// The PY32F030's HSE without a crystal is refused, and so is its LSE.
#[test]
fn an_oscillator_without_a_crystal_is_refused() {
    let mut b = bare();
    b.set(ECSCR, ECSCR_RESET | 0b11 << 2);
    let fault = b.refused(CR, HSION | HSEON);
    assert!(fault.contains("without an HSE crystal (RCC_CR HSEON)"), "{fault}");
    let fault = b.refused(BDCR, LSEON);
    assert!(fault.contains("without an LSE crystal (RCC_BDCR LSEON)"), "{fault}");
}

/// RM section 8.1.1 has load capacitors CL1 and CL2 at the ends of the HSE's
/// crystal, and Datasheet V1.8 section 5.3.6.4 mentions the LSE's.
#[test]
fn an_oscillator_without_load_capacitors_is_a_finding() {
    for (pads, hz, register, on, what) in [
        (HSE_PADS, 8_000_000, CR, HSION | HSEON, "the HSE started without a load capacitor on PF0"),
        (LSE_PADS, 32_768, BDCR, LSEON, "the LSE started without a load capacitor on PA10"),
    ] {
        let mut b = bare();
        let ends = pads.map(|pad| b.mcu.pad(pad).unwrap());
        let crystal = Crystal::new(Frequency::from_hz(hz));
        b.mcu.sim.build_component("Y1", None).add_element(Element::Crystal { ends, crystal });
        b.set(ECSCR, ECSCR_RESET | 0b01 << 2);
        let fault = b.refused(register, on);
        assert!(fault.contains(what), "{fault}");
    }
}

/// RM section 8.6.5: HSE_FREQ 11 is for 16 to 32 MHz. Datasheet V1.8 table 5-14
/// is for an LSE crystal of 32.768 kHz.
#[test]
fn a_crystal_that_the_oscillator_does_not_take_is_named() {
    let mut b = bench(HSE_PADS, 8_000_000);
    b.set(ECSCR, ECSCR_RESET | 0b11 << 2);
    let fault = b.refused(CR, HSION | HSEON);
    assert!(fault.contains("Y1 on the board") && fault.contains("HSE_FREQ"), "{fault}");
    let mut b = bench(LSE_PADS, 32_000);
    let fault = b.refused(BDCR, LSEON);
    assert!(fault.contains("Y1 on the board") && fault.contains("RCC_BDCR LSEON"), "{fault}");
}

/// Datasheet V1.8 table 5-13: tSU(HSE) is typically 3 ms at 32 MHz and 15 ms at
/// 4 MHz. The model draws a line between them.
#[test]
fn an_hse_crystal_starts_in_the_typical_time_of_its_frequency() {
    for (hz, us) in [(4_000_000, 15_000), (18_000_000, 9_000), (32_000_000, 3_000)] {
        let mut b = bench(HSE_PADS, hz);
        b.set(CR, HSION | HSEON);
        // 8 cycles in a microsecond.
        let on = b.mcu.cycles();
        b.at(on + 8 * us - 1);
        assert_eq!(b.read(CR) & HSERDY, 0, "{hz} Hz");
        b.at(on + 8 * us);
        assert_eq!(b.read(CR) & HSERDY, HSERDY, "{hz} Hz");
    }
}

/// PY32F002A Datasheet V0.2 table 5-12: tSU(HSE) is typically 3 ms at 24 MHz
/// and 15 ms at 4 MHz.
#[test]
fn the_py32f002as_hse_starts_in_3_ms_at_24_mhz() {
    assert_eq!((F002A.hse_start_up)(24_000_000), Time::from_ms(3));
    assert_eq!((F002A.hse_start_up)(4_000_000), Time::from_ms(15));
    let config = py32f002a::Config::new(py32f002a::device()).skip_start_up();
    let mut mcu = py32f002a::Standalone::new(config).unwrap();
    // The stack's top, the reset vector, and `b .`.
    let words = [0x2000_0400_u32, 0x0800_0009, 0xE7FE_E7FE];
    let data = words.iter().flat_map(|word| word.to_le_bytes()).collect();
    mcu.load(&[Segment { addr: 0x0800_0000, data }]).unwrap();
    let ends = HSE_PADS.map(|pad| mcu.pad(pad).unwrap());
    add_crystal(&mut mcu.sim, ends, mcu.rails.gnd, 24_000_000, None);
    mcu.write(BASE + ECSCR, Size::Word, ECSCR_RESET | 0b11 << 2).unwrap();
    mcu.write(BASE + CR, Size::Word, HSION | HSEON).unwrap();
    let on = mcu.now();
    mcu.advance_to(on + Time::from_us(2_999)).unwrap();
    assert_eq!(mcu.read(BASE + CR, Size::Word).unwrap() & HSERDY, 0);
    mcu.advance_to(on + Time::from_us(3_001)).unwrap();
    assert_eq!(mcu.read(BASE + CR, Size::Word).unwrap() & HSERDY, HSERDY);
}

/// Datasheet V1.8 table 5-14: tSU(LSE) is 3 s, typical.
#[test]
fn the_lse_starts_in_3_s() {
    let mut b = bench(LSE_PADS, 32_768);
    b.set(BDCR, LSEON);
    let on = b.mcu.cycles();
    b.at(on + 24_000_000 - 1);
    assert_eq!(b.read(BDCR), LSEON);
    b.at(on + 24_000_000);
    assert_eq!(b.read(BDCR), LSEON | LSERDY);
}

/// RM section 9.3.13: with HSEON or LSEON set, "the corresponding port needs to
/// be configured as an analog port by software".
#[test]
fn an_oscillator_needs_its_pins_in_analog_mode() {
    let mut b = bench(HSE_PADS, 32_000_000);
    let analog = b.mcu.read(GPIOF, Size::Word).unwrap();
    b.mcu.write(GPIOF, Size::Word, analog & !0b1100).unwrap();
    let fault = b.refused(CR, HSION | HSEON);
    assert!(fault.contains("not in analog mode (RCC_CR HSEON)"), "{fault}");
    b.mcu.write(GPIOF, Size::Word, analog).unwrap();
    b.set(CR, HSION | HSEON);

    let mut b = bench(LSE_PADS, 32_768);
    let analog = b.mcu.read(GPIOA, Size::Word).unwrap();
    b.mcu.write(GPIOA, Size::Word, analog & !(0b11 << 18)).unwrap();
    let fault = b.refused(BDCR, LSEON);
    assert!(fault.contains("not in analog mode (RCC_BDCR LSEON)"), "{fault}");
}

/// RM section 9.3.13: when an oscillator is off, its pins "can be used as
/// normal GPIOs". PY32F030 Datasheet V1.8 table 3-2 has the LSE on PA10 and
/// PA9.
#[test]
fn a_running_oscillator_has_its_pins_until_it_stops() {
    let (f, a) = (0b11, 0b11 << 20);
    for (pads, hz, register, bit, port, mode) in
        [(HSE_PADS, 32_000_000, CR, HSEON, GPIOF, f), (LSE_PADS, 32_768, BDCR, LSEON, GPIOA, a)]
    {
        let mut b = bench(pads, hz);
        let analog = b.mcu.read(port, Size::Word).unwrap();
        let off = b.read(register);
        b.set(register, off | bit);
        let fault = b.mcu.write(port, Size::Word, analog & !mode).unwrap_err().to_string();
        assert!(fault.contains("has while it runs"), "{fault}");
        b.set(register, off);
        b.mcu.write(port, Size::Word, analog & !mode).unwrap();
    }
}

/// The LSE, and so its pins, stay through a system reset: RM section 8.6.18,
/// RCC_BDCR is reset by a power reset only.
#[test]
fn the_lse_keeps_its_pins_through_a_system_reset() {
    let mut b = bench(LSE_PADS, 32_768);
    b.set(BDCR, LSEON);
    b.system_reset();
    b.set(0x34, 1);
    let analog = b.mcu.read(GPIOA, Size::Word).unwrap();
    let write = b.mcu.write(GPIOA, Size::Word, analog & !(0b11 << 20));
    assert!(write.unwrap_err().to_string().contains("the LSE has while it runs"));
}

/// The packages with one pad only of an oscillator's have no such oscillator.
///
/// PY32F030 Datasheet V1.8 table 3-4: one of the 20-pin packages has OSC32_OUT
/// but no OSC32_IN.
#[test]
fn a_part_without_both_pins_has_no_oscillator() {
    let parts = crate::f0::py32f030().unwrap().parts;
    let part = parts.iter().map(|listed| py32f030::part(&listed.name).unwrap());
    let part = part.into_iter().find(|part| part.lse_pins.is_none()).unwrap();
    let config = py32f030::Config::new(Box::leak(Box::new(part)));
    let mut mcu = py32f030::Standalone::new(config).unwrap();
    mcu.write(BASE + 0x3C, Size::Word, 1 << 28).unwrap();
    let cr1 = mcu.read(0x4000_7000, Size::Word).unwrap();
    mcu.write(0x4000_7000, Size::Word, cr1 | 1 << 8).unwrap();
    let fault = mcu.write(BASE + BDCR, Size::Word, LSEON).unwrap_err().to_string();
    assert!(fault.contains("without an LSE crystal"), "{fault}");
}
