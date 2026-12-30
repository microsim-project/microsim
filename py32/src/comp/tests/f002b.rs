//! Tests of the PY32F002B's comparators.
//!
//! RM is the PY32F002B Reference Manual V1.0, DS the PY32F002B Datasheet V1.8.
//! The chip is on 3.2 V. PCLK runs at 24 MHz, so a microsecond is 24 cycles.

use super::*;
use crate::testing::RCC_CFGR;
use crate::{Param, py32f002b};

/// Cycles in a microsecond.
const US: u64 = 24;
/// tSTART of a comparator, 5 µs, and of VREFCMP and VREFBUF, 15 µs: DS tables
/// 5-25, 5-29 and 5-28.
const COMPARATOR_START: u64 = 5 * US;
const REFERENCE_START: u64 = 15 * US;
const VCC: f64 = 3.2;
/// ADC_CR, and its `Vref_buffere`.
const ADC_CR: u32 = 0x4001_2408;
const VREFBUF: u32 = 1 << 5;

/// The bench with the clocks of the comparators and the ADC on.
fn chip() -> Bench {
    chip_with(Config::new(py32f002b::device()))
}

/// The same with `config`.
fn chip_with(config: Config) -> Bench {
    let mut chip = Chip::with(config, COMP1).enable(RCC_APBENR2, 0b111 << 20);
    chip.mcu.volts_set(VCC);
    chip.at(100);
    Bench { chip, sources: BTreeMap::new() }
}

/// The bench with PB1 at 1 V against PB0 at 2 V on COMP1, which has started.
fn pair(extra: u32) -> Bench {
    let mut b = chip();
    b.volts("PB1", 1.0).volts("PB0", 2.0);
    b.put(COMP1, extra | EN).wait(COMPARATOR_START + 10);
    b
}

/// The bench with VREFCMP and VREFBUF at their longest start-up times.
fn slow_references() -> Bench {
    let config = Config::new(py32f002b::device()).param("tstart_VREFCMP", Param::Maximum).unwrap();
    chip_with(config.param("tstart_VREFBUF", Param::Maximum).unwrap())
}

/// The text of the fault that stops the chip within a microsecond.
fn fault(b: &mut Bench) -> String {
    let later = b.mcu.now() + Time::from_us(1);
    b.mcu.advance_to(later).unwrap_err().to_string()
}

// ---- the inputs ----

/// RM section 14.4.1, INNSEL: PB0 and PB1. RM section 14.4.3, INPSEL 0: PA3.
/// INMSEL: PA4 and PA3. DS table 3-2: the positive input of COMP1 is PB1.
#[test]
fn each_comparator_compares_its_pins() {
    for (base, select, plus, minus) in [(COMP1, 0, "PB1", "PB0"), (COMP2, 0, "PA3", "PA4")] {
        for (above, below) in [(plus, minus), (minus, plus)] {
            let mut b = chip();
            b.volts(above, 1.1).volts(below, 1.0).put(base, select | EN);
            b.wait(COMPARATOR_START + 10);
            assert_eq!(b.out(base), above == plus, "{plus} against {minus}");
        }
    }
    // A pin against itself, by INNSEL and INMSEL at 1, is at the threshold.
    for (base, pin) in [(COMP1, "PB1"), (COMP2, "PA3")] {
        let mut b = chip();
        b.volts(pin, 1.0).put(base, F002B_INMSEL | EN).wait(COMPARATOR_START + 10);
        assert!(b.out(base));
    }
}

/// RM section 14.4.1, WINMODE: "The forward input of COMP1 is consistent with
/// the forward input of COMP2".
#[test]
fn in_window_mode_comp1_has_the_positive_input_of_comp2() {
    let mut b = chip();
    b.volts("PB0", 1.0).volts("PA4", 2.0).volts("PA3", 0.5);
    b.put(COMP1, WINMODE | EN).put(COMP2, EN).wait(COMPARATOR_START + 10);
    for (volts, outputs) in [(0.5, (false, false)), (1.5, (true, false)), (2.5, (true, true))] {
        b.volts("PA3", volts).wait(10);
        assert_eq!((b.out(COMP1), b.out(COMP2)), outputs, "{volts} V");
    }
    // VREFCMP too: 16/16 of VCC, which COMP1's PB0 is below.
    b.put(COMP1, WINMODE | VCDIV | VCDIV_EN | VCSEL | EN).put(COMP2, F002B_INPSEL | EN);
    b.volts("PB0", VCC - 0.01).wait(REFERENCE_START + 10);
    assert!(b.out(COMP1));
    b.volts("PB0", VCC + 0.01).wait(10);
    assert!(!b.out(COMP1));
}

/// RM section 14.4.1, COMP_VCDIV: "0: 1/16" to "15: 16/16" of VREFBUF, which is
/// 1.5 V, or with COMP_VCSEL of VCC.
#[test]
fn vrefcmp_is_a_number_of_sixteenths_of_vrefbuf_or_vcc() {
    for (source, full) in [(0, 1.5), (VCSEL, VCC)] {
        for part in 0..16 {
            let mut b = chip();
            let expected = full * f64::from(part + 1) / 16.0;
            b.put(ADC_CR, if source == 0 { VREFBUF } else { 0 });
            b.volts("PA4", expected - 0.001);
            b.put(COMP1, source | VCDIV_EN | part << 22).put(COMP2, F002B_INPSEL | EN);
            b.wait(REFERENCE_START + 10);
            assert!(b.out(COMP2), "above {expected} V less 1 mV");
            b.volts("PA4", expected + 0.001).wait(10);
            assert!(!b.out(COMP2), "below {expected} V and 1 mV");
        }
    }
}

/// VREFCMP is a divider of the supply, so it moves with it.
#[test]
fn vrefcmp_of_vcc_follows_the_supply() {
    let mut b = chip();
    b.volts("PA4", 1.7).put(COMP1, VCSEL | VCDIV_EN | 7 << 22).put(COMP2, F002B_INPSEL | EN);
    b.wait(REFERENCE_START + 10);
    assert!(!b.out(COMP2), "1.6 V");
    for (vcc, high) in [(3.6, true), (3.3, false), (3.5, true), (3.39, false)] {
        b.mcu.volts_set(vcc);
        b.wait(10);
        assert_eq!(b.out(COMP2), high, "half of {vcc} V");
    }
}

/// RM section 14.4.1: COMP_VCDIV_EN enables VREFCMP, and "VREFBUF is not
/// available at COMP_VCSEL = 1". Section 13.10.3: `Vref_buffere` enables
/// VREFBUF.
#[test]
fn vrefcmp_without_its_source_is_a_fault() {
    for (cr, csr, what) in [
        (VREFBUF, 0, "without COMP1_CSR's COMP_VCDIV_EN"),
        (0, VCDIV_EN, "which the ADC has off"),
        (VREFBUF, VCDIV_EN | VCSEL, "a part of VCC with VREFBUF on"),
    ] {
        let mut b = chip();
        b.volts("PA4", 1.0).put(ADC_CR, cr).put(COMP1, csr).put(COMP2, F002B_INPSEL | EN);
        let text = fault(&mut b);
        assert!(text.contains(what), "{what}: {text}");
    }
    // Switched off while the comparator is on.
    let mut b = chip();
    b.volts("PA4", 1.0).put(ADC_CR, VREFBUF).put(COMP1, VCDIV_EN).put(COMP2, F002B_INPSEL | EN);
    b.wait(REFERENCE_START).put(ADC_CR, 0);
    assert!(fault(&mut b).contains("which the ADC has off"));
}

// ---- timing ----

/// DS table 5-25: the propagation delay is 200 ns "from low to high" and 150 ns
/// "from high to low", which are 4.8 and 3.6 cycles.
#[test]
fn the_output_rises_after_200_ns_and_falls_after_150_ns() {
    let mut b = pair(0);
    b.volts("PB1", 3.0);
    assert_eq!(b.changes_after(20), Some(5));
    b.volts("PB1", 1.0);
    assert_eq!(b.changes_after(20), Some(4));
}

/// DS tables 5-25, 5-28 and 5-29: a comparator starts in up to 5 µs, and
/// VREFBUF and VREFCMP in up to 15 µs, which the chip here takes.
#[test]
fn a_comparator_is_low_until_it_and_its_reference_have_started() {
    let mut b = chip();
    b.mcu.sim.allow(FindingKind::Busy);
    b.volts("PB1", 2.0).volts("PB0", 1.0).put(COMP1, EN).wait(COMPARATOR_START - 1);
    assert!(!b.out(COMP1));
    assert_eq!(b.kinds(), [FindingKind::Busy]);
    b.wait(1 + 5);
    assert!(b.out(COMP1));
    // The one of VREFCMP and VREFBUF that is switched on last.
    for (first, second) in [
        ((ADC_CR, VREFBUF), (COMP1, VCDIV_EN | VCDIV)),
        ((COMP1, VCDIV_EN | VCDIV), (ADC_CR, VREFBUF)),
    ] {
        let mut b = slow_references();
        b.mcu.sim.allow(FindingKind::Busy);
        b.volts("PA4", 1.0).put(first.0, first.1).wait(100);
        b.put(second.0, second.1).put(COMP2, F002B_INPSEL | EN).wait(REFERENCE_START - 1);
        assert!(!b.out(COMP2));
        assert_eq!(b.kinds(), [FindingKind::Busy]);
        b.wait(1 + 5);
        assert!(b.out(COMP2));
    }
}

/// DS tables 5-28 and 5-29: VREFBUF and VREFCMP start in 10 µs typical, as
/// the bench has them. Reading COMP_OUT before 15 µs is a finding still.
#[test]
fn a_reference_starts_at_the_chips_own_start_up_time() {
    let mut b = chip();
    b.mcu.sim.allow(FindingKind::Busy);
    b.volts("PA4", 1.0).put(ADC_CR, VREFBUF).put(COMP1, VCDIV_EN | VCDIV);
    b.put(COMP2, F002B_INPSEL | EN).wait(10 * US + 5);
    assert!(b.out(COMP2));
    assert_eq!(b.kinds(), [FindingKind::Busy]);
    b.wait(5 * US);
    assert!(b.out(COMP2));
    assert_eq!(b.kinds().len(), 1);
}

/// RM section 14.3.6: "the filtering response time is (FLTCNT+1)T". RM section
/// 8.6.17 has COMP1SEL at bit 10 of RCC_CCIPR, and there is no other clock than
/// PCLK without it.
#[test]
fn the_filter_passes_what_holds_for_fltcnt_plus_1_periods() {
    let mut b = chip();
    b.volts("PB1", 1.0).volts("PB0", 2.0).put(COMP1 + reg::FR, 9 << 16 | FLTEN);
    b.put(COMP1, EN).wait(COMPARATOR_START + 10).volts("PB1", 3.0);
    assert_eq!(b.changes_after(40), Some(5 + 10));
    assert_eq!(b.get(RCC_CFGR) >> 8 & 0xF, 0, "PCLK is HCLK");
}

/// RM section 8.6.17 has COMP1SEL and COMP2SEL at bits 10 and 11 of RCC_CCIPR,
/// and bits 8 and 9 as reserved. `__HAL_RCC_COMP1_CONFIG` of Puya's HAL sets
/// each in both places.
#[test]
fn the_clock_can_be_selected_at_both_places_at_once() {
    let mut b = chip();
    b.put(RCC_CCIPR, 0x500);
    assert_eq!(b.get(RCC_CCIPR), 0x400);
    b.put(RCC_CCIPR, 0xF00);
    assert_eq!(b.get(RCC_CCIPR), 0xC00);
    assert!(b.mcu.write(RCC_CCIPR, Size::Word, 0x600).is_err());
    assert!(b.mcu.write(RCC_CCIPR, Size::Word, 0x100).is_err());
}

// ---- the registers ----

/// RM sections 14.4.1 to 14.4.4. COMP_VCDIV resets to 0111 in the table of
/// COMP1_CSR, and to 0 in the register's reset value and in the register map,
/// which the model takes.
// TODO: check on hardware.
#[test]
fn the_registers_have_only_the_bits_of_the_manual() {
    let ones = EN | F002B_INMSEL | WINMODE | POLARITY | VCDIV | VCDIV_EN | VCSEL;
    let twos = EN | F002B_INMSEL | F002B_INPSEL | POLARITY;
    for (base, bits) in [(COMP1, ones), (COMP2, twos)] {
        let mut b = chip();
        assert_eq!((b.get(base), b.get(base + reg::FR)), (0, 0));
        let bits = bits & !EN;
        b.put(base, bits);
        assert_eq!(b.get(base) & !COMP_OUT, bits);
        for bit in (0..32).filter(|&bit| bit != 30 && (bits | EN) >> bit & 1 == 0) {
            let text = b.mcu.write(base, Size::Word, 1 << bit).unwrap_err().to_string();
            assert!(text.contains("a reserved bit of COMPx_CSR"), "bit {bit}: {text}");
        }
    }
}

/// DS table 3-4 and 3-5: COMP1_OUT is AF4 of PB3, and COMP2_OUT AF4 of PA2.
#[test]
fn the_outputs_go_to_the_pins() {
    let mut b = chip();
    b.or(0x4002_1034, 0b11); // RCC_IOPENR: GPIOA and GPIOB
    for (port, pin) in [(0x5000_0000, 2), (0x5000_0400, 3)] {
        let moder = b.get(port);
        b.put(port + 0x20, 4 << (4 * pin));
        b.put(port, moder & !(0b11 << (2 * pin)) | 0b10 << (2 * pin));
    }
    b.volts("PB1", 2.0).volts("PB0", 1.0).volts("PA3", 1.0).volts("PA4", 2.0);
    b.put(COMP1, EN).put(COMP2, EN).wait(COMPARATOR_START + 10);
    let level = |b: &Bench, pin| b.mcu.nets().level(b.mcu.pad(pin).unwrap());
    assert_eq!((level(&b, "PB3"), level(&b, "PA2")), (Level::High, Level::Low));
    b.volts("PB1", 0.5).volts("PA3", 2.5).wait(10);
    assert_eq!((level(&b, "PB3"), level(&b, "PA2")), (Level::Low, Level::High));
}
