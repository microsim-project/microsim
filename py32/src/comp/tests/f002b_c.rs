//! Tests of the PY32F002B-C's comparators. What they share with the
//! PY32F002B's is tested there.
//!
//! RM is the PY32F002B-C Reference Manual V1.0, DS the PY32F002B-C Datasheet
//! V1.1. The chip is on 3.2 V. PCLK runs at 24 MHz, so a microsecond is 24
//! cycles.

use super::*;
use crate::{Param, py32f002b_c};

/// Cycles in a microsecond.
const US: u64 = 24;
/// tSTART of a comparator, 5 µs, and of VREFCMP and VREFBUF, 15 µs: DS tables
/// 5-26, 5-30 and 5-29.
const COMPARATOR_START: u64 = 5 * US;
const REFERENCE_START: u64 = 15 * US;
const VCC: f64 = 3.2;
/// ADC_CR and its `Vrefbuff_en`, and ADC_CCR and its VREFEN.
const ADC_CR: u32 = 0x4001_2408;
const VREFBUF: u32 = 1 << 5;
const ADC_CCR: u32 = 0x4001_2708;
const VREFEN: u32 = 1 << 22;

/// The bench with the clocks of the comparators and the ADC on.
fn chip() -> Bench {
    chip_with(Config::new(py32f002b_c::device()))
}

/// The same with `config`.
fn chip_with(config: Config) -> Bench {
    let mut chip = Chip::with(config, COMP1).enable(RCC_APBENR2, 0b111 << 20);
    chip.mcu.volts_set(VCC);
    chip.at(100);
    Bench { chip, sources: BTreeMap::new() }
}

/// The text of the fault that stops the chip within a microsecond.
fn fault(b: &mut Bench) -> String {
    let later = b.mcu.now() + Time::from_us(1);
    b.mcu.advance_to(later).unwrap_err().to_string()
}

/// RM section 14.4.1, INNSEL: PB0 and PB1, and figure 14-1: PB1 is the positive
/// input. RM section 14.4.3: PA3, against PA4 and PA3.
#[test]
fn each_comparator_compares_its_pins() {
    for (base, plus, minus) in [(COMP1, "PB1", "PB0"), (COMP2, "PA3", "PA4")] {
        for (above, below) in [(plus, minus), (minus, plus)] {
            let mut b = chip();
            b.volts(above, 1.1).volts(below, 1.0).put(base, EN).wait(COMPARATOR_START + 10);
            assert_eq!(b.out(base), above == plus, "{plus} against {minus}");
        }
    }
}

/// RM sections 14.3.8 and 14.4.1: VREFCMP is 1 to 16 sixteenths of VREFBUF, at
/// 1.5 V, 2.048 V or 2.5 V by ADC_CR's `Vrefbuff_sel` (section 13.4.3), or with
/// COMP_VCSEL of VCC.
#[test]
fn vrefcmp_is_a_number_of_sixteenths_of_the_selected_vrefbuf_or_vcc() {
    let cases = [
        (0, VREFBUF, 1.5),
        (0, 0b01 << 6 | VREFBUF, 2.048),
        (0, 0b10 << 6 | VREFBUF, 2.5),
        (VCSEL, 0, VCC),
    ];
    for (source, cr, full) in cases {
        for part in [0, 6, 15] {
            let mut b = chip();
            let expected = full * f64::from(part + 1) / 16.0;
            b.put(ADC_CCR, if cr == 0 { 0 } else { VREFEN }).put(ADC_CR, cr);
            b.volts("PA4", expected - 0.001);
            b.put(COMP1, source | VCDIV_EN | part << 22).put(COMP2, F002B_INPSEL | EN);
            b.wait(REFERENCE_START + 10);
            assert!(b.out(COMP2), "above {expected} V less 1 mV");
            b.volts("PA4", expected + 0.001).wait(10);
            assert!(!b.out(COMP2), "below {expected} V and 1 mV");
        }
    }
}

/// DS table 5-29: VREFBUF takes up to 15 µs to start, which the model has a
/// change of its voltage take too, here on a chip that takes that long.
#[test]
fn a_new_voltage_of_vrefbuf_reaches_a_running_comparator_after_15_us() {
    let config = Config::new(py32f002b_c::device()).param("tstart_VREFBUF", Param::Maximum);
    let mut b = chip_with(config.unwrap());
    b.mcu.sim.allow(FindingKind::Busy);
    b.volts("PA4", 1.0).put(ADC_CCR, VREFEN).put(ADC_CR, VREFBUF);
    b.put(COMP1, VCDIV_EN | 7 << 22).put(COMP2, F002B_INPSEL | EN).wait(REFERENCE_START + 10);
    assert!(!b.out(COMP2), "0.75 V");
    b.put(ADC_CR, 0b10 << 6 | VREFBUF).wait(REFERENCE_START - 1);
    assert!(!b.out(COMP2));
    assert_eq!(b.kinds(), [FindingKind::Busy]);
    b.wait(1 + 5);
    assert!(b.out(COMP2), "1.25 V");
}

/// RM section 14.3.8: "Configure the VREFEN bit in the ADC_CCR of the ADC
/// module and turn on the VREFBUF reference voltage". Section 14.4.1: "VCC,
/// VREFINT, and VREFBUF are closed at COMP_VCSEL = 1".
#[test]
fn vrefcmp_without_its_source_is_a_fault() {
    for (ccr, cr, csr, what) in [
        (VREFEN, VREFBUF, 0, "without COMP1_CSR's COMP_VCDIV_EN"),
        (VREFEN, 0, VCDIV_EN, "which the ADC has off"),
        (0, VREFBUF, VCDIV_EN, "VREFEN clear"),
        (VREFEN, VREFBUF, VCDIV_EN | VCSEL, "a part of VCC with VREFBUF on"),
    ] {
        let mut b = chip();
        b.volts("PA4", 1.0).put(ADC_CCR, ccr).put(ADC_CR, cr);
        b.put(COMP1, csr).put(COMP2, F002B_INPSEL | EN);
        let text = fault(&mut b);
        assert!(text.contains(what), "{what}: {text}");
    }
    // Switched off while the comparator is on.
    let mut b = chip();
    b.volts("PA4", 1.0).put(ADC_CCR, VREFEN).put(ADC_CR, VREFBUF);
    b.put(COMP1, VCDIV_EN).put(COMP2, F002B_INPSEL | EN).wait(REFERENCE_START);
    b.put(ADC_CCR, 0);
    assert!(fault(&mut b).contains("VREFEN clear"));
}

/// RM section 14.4.1, COMP_OUT: "This read-only flag reflects the level of the
/// comparator 1 output before the polarity selector". DS table 3-5: COMP1_OUT
/// is AF4 of PB3.
#[test]
fn polarity_reverses_the_pin_and_not_comp_out() {
    for polarity in [0, POLARITY] {
        let mut b = chip();
        b.or(0x4002_1034, 0b10); // RCC_IOPENR: GPIOB
        let moder = b.get(0x5000_0400);
        b.put(0x5000_0420, 4 << 12).put(0x5000_0400, moder & !(0b11 << 6) | 0b10 << 6);
        b.volts("PB1", 2.0).volts("PB0", 1.0).put(COMP1, polarity | EN);
        for (volts, high) in [(2.0, true), (0.5, false)] {
            b.volts("PB1", volts).wait(COMPARATOR_START + 10);
            assert_eq!(b.out(COMP1), high);
            let pin = b.mcu.nets().level(b.mcu.pad("PB3").unwrap());
            assert_eq!(pin == Level::High, high == (polarity == 0));
        }
    }
}
