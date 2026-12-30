//! Tests of the comparators of the PY32F071-E and the PY32F072-E against their
//! Reference Manual V0.2 ("RM") and the PY32F072-E Datasheet V1.2 ("DS"), for
//! what differs from the PY32F040-E's and the PY32F07x's.

use super::f07x::{COMP3, chip_with};
use super::f040::{DIVIDER_START, START, VCC, fault};
use super::*;
use crate::{py32f071_e, py32f072, py32f072_e};

const ADC_CR2: u32 = 0x4001_2408;
const OPA_CR1: u32 = 0x4001_0334;
const TSVREFE: u32 = 1 << 23;
const VREFBUFFERE: u32 = 1 << 25;
/// INPSEL of COMP3 for PB1, and INNSEL for the divider.
const PB1: u32 = 1 << 6;
const DIVIDER: u32 = 0b1010 << 2;

/// The bench with the clocks of the comparators, the ADC and the operational
/// amplifiers on.
fn chip() -> Bench {
    let mut b = chip_with(Config::new(py32f072_e::device()));
    b.or(RCC_APBENR2, 1 << 9).or(RCC_APBENR1, 1 << 30);
    b
}

/// RM section 18.4.5: INPSEL 0000 to 0011 are PA5, PB1, PB11 and PB14, and
/// INNSEL 0000 to 0100 these and PC7.
#[test]
fn comp3_compares_the_pins_that_its_register_selects() {
    const PINS: [&str; 5] = ["PA5", "PB1", "PB11", "PB14", "PC7"];
    for device in [py32f071_e::device(), py32f072_e::device()] {
        let mut b = chip_with(Config::new(device));
        for pin in PINS {
            b.volts(pin, 1.0);
        }
        for (plus, minus) in [(0, 1), (1, 0), (2, 3), (3, 2), (0, 4)] {
            b.put(COMP3, 0).put(COMP3, (plus << 6 | minus << 2) as u32 | EN);
            b.volts(PINS[minus], 1.5).wait(START);
            assert!(!b.out(COMP3), "{plus} below {minus}");
            b.volts(PINS[plus], 2.0).wait(3);
            assert!(b.out(COMP3), "{plus} above {minus}");
            b.volts(PINS[plus], 1.0).volts(PINS[minus], 1.0);
        }
        assert_eq!(b.kinds(), []);
    }
}

/// RM section 18.4.5: "COMP3_INP4 from OPA3 output". With both inputs of OPA3
/// at a fixed voltage it is 0.1 V or VCC - 0.2 V (DS table 5-30).
#[test]
fn opa3_is_a_positive_input_of_comp3() {
    let mut b = chip();
    b.put(OPA_CR1, 1 << 7);
    b.volts("PC7", 1.5).volts("PB13", 1.1).volts("PB12", 1.0).wait(200);
    b.put(COMP3, 4 << 6 | 4 << 2 | EN).wait(START);
    assert!(b.out(COMP3), "3 V against 1.5 V");
    b.volts("PB13", 0.9).wait(20);
    assert!(!b.out(COMP3), "0.1 V against 1.5 V");
    assert_eq!(b.kinds(), []);
}

/// RM section 18.4.5, "COMP3_INM10 from VREFCMP", and section 18.4.1:
/// COMP_VCSEL and COMP_VCDIV of COMP1_CSR make the "COMP1,COMP2,COMP3 Reference
/// Voltage". DS tables 5-33 and 5-34 have the references.
#[test]
fn comp3_compares_with_the_divider_of_comp1_csr() {
    let cases = [
        (0, F040_E_VCSEL_VCC, VCC),
        (VREFBUFFERE | 0b01 << 26, F040_E_VCSEL_VREFBUF, 2.048),
        (0, F040_E_VCSEL_VREF1P2, 1.2),
    ];
    for (cr2, vcsel, reference) in cases {
        for parts in [1, 21, 42, 64] {
            let expected = reference * f64::from(parts) / 64.0;
            let mut b = chip();
            b.volts("PB1", expected - 0.001).put(ADC_CR2, cr2);
            b.put(COMP1, vcsel | (parts - 1) << 20).put(COMP3, PB1 | DIVIDER | EN);
            b.wait(DIVIDER_START);
            assert!(!b.out(COMP3), "below {parts} parts of {reference} V");
            b.volts("PB1", expected + 0.001).wait(3);
            assert!(b.out(COMP3), "above {parts} parts of {reference} V");
            assert_eq!(b.kinds(), []);
        }
    }
}

/// RM section 18.4.1: COMP_VCDIV can change while COMP3 compares.
#[test]
fn comp3_follows_a_change_of_the_divider() {
    let mut b = chip();
    b.volts("PB1", 1.0).put(COMP1, F040_E_VCSEL_VCC | 31 << 20).put(COMP3, PB1 | DIVIDER | EN);
    b.wait(DIVIDER_START);
    assert!(!b.out(COMP3), "1 V against 1.6 V");
    b.put(COMP1, F040_E_VCSEL_VCC | 15 << 20).wait(DIVIDER_START);
    assert!(b.out(COMP3), "1 V against 0.8 V");
}

/// RM section 18.4.5: what the register reserves, and references that are off.
#[test]
fn inputs_of_comp3_that_are_reserved_or_off_are_refused() {
    let mut cases = vec![
        (DIVIDER, "COMP_VCSEL at 00"),
        (7 << 2, "the temperature sensor, which the ADC has off"),
        (8 << 2, "TSVREFE in ADC_CR2 clear"),
        (9 << 2, "which the ADC has off"),
    ];
    cases.extend((7..16).map(|inpsel| (inpsel << 6, "a reserved input of COMP3_CSR's INPSEL")));
    cases.extend((11..16).map(|innsel| (innsel << 2, "a reserved input of COMP3_CSR's INNSEL")));
    for (csr, what) in cases {
        let mut b = chip();
        b.put(COMP3, csr | EN);
        let text = fault(&mut b);
        assert!(text.contains(what), "{what}: {text}");
    }
}

/// RM section 18.4.5, INNSEL 1000 and 1001, with the voltages of DS tables 5-33
/// and 5-34.
#[test]
fn comp3_compares_with_the_references_of_the_adc() {
    for (cr2, innsel, volts) in
        [(TSVREFE, 8, 1.2), (VREFBUFFERE, 9, 1.5), (VREFBUFFERE | 0b10 << 26, 9, 2.5)]
    {
        let mut b = chip();
        b.volts("PB1", volts - 0.001).put(ADC_CR2, cr2).put(COMP3, PB1 | innsel << 2 | EN);
        b.wait(START);
        assert!(!b.out(COMP3), "below {volts} V");
        b.volts("PB1", volts + 0.001).wait(3);
        assert!(b.out(COMP3), "above {volts} V");
    }
}

/// RM section 18.3.7, "APB clock and COMP clock": COMP3 without its clock holds
/// its output, as COMP1 does, on this chip and on the PY32F072.
#[test]
fn comp3_holds_its_output_without_its_clock() {
    for device in [py32f072::device(), py32f072_e::device()] {
        let mut b = chip_with(Config::new(device));
        b.mcu.sim.allow(FindingKind::ClockStopped);
        b.volts("PB1", 1.0).volts("PA5", 2.0).put(COMP3, PB1 | EN).wait(START);
        let on = b.get(RCC_APBENR2);
        b.put(RCC_APBENR2, on & !(1 << 22)).volts("PB1", 3.0).wait(1000);
        let out = b.mcu.nets().find("COMP3_OUT").unwrap();
        assert_eq!(b.mcu.nets().level(out), Level::Low);
        b.put(RCC_APBENR2, on).wait(3);
        assert!(b.out(COMP3));
        assert_eq!(b.kinds(), [FindingKind::ClockStopped]);
    }
}
