//! Tests of the PY32F040-E's comparators against its Reference Manual V0.2
//! ("RM") and its Datasheet V1.2 ("DS"), for what differs from the PY32F040's.

use super::f040::*;
use super::*;
use crate::py32f040_e;

const OPA_CR1: u32 = 0x4001_0334;
/// PC4 as COMP1's negative input.
const PC4: u32 = 8 << 2;
/// The pin of INNSEL 1111.
const LAST: u32 = 0b1111 << 2;

/// The bench with the clocks of the comparators, the ADC and the operational
/// amplifiers on.
fn chip() -> Bench {
    let mut b = chip_with(Config::new(py32f040_e::device()));
    let on = b.get(RCC_APBENR2);
    b.put(RCC_APBENR2, on | 1 << 9);
    let on = b.get(RCC_APBENR1);
    b.put(RCC_APBENR1, on | 1 << 30);
    b
}

/// RM sections 17.4.1 and 17.4.3: INPSEL 0000 of COMP1 is OPA1's output, and
/// 1001 of COMP2 OPA2's. With both inputs at a fixed voltage it is 0.1 V or VCC
/// - 0.2 V (DS table 5-29).
#[test]
fn an_operational_amplifier_is_a_positive_input() {
    let cases = [
        (COMP1, PC4, "PC4", 1 << 5, ["PA9", "PA10"]),
        (COMP2, 9 << 6, "PC0", 1 << 6, ["PA7", "PA6"]),
    ];
    for (base, select, against, enable, [plus, minus]) in cases {
        let mut b = chip();
        b.put(OPA_CR1, enable);
        b.volts(against, 1.5).volts(plus, 1.1).volts(minus, 1.0).wait(200);
        b.put(base, select | EN).wait(START);
        assert!(b.out(base), "3 V against 1.5 V");
        b.volts(plus, 0.9).wait(20);
        assert!(!b.out(base), "0.1 V against 1.5 V");
    }
}

/// RM sections 17.4.1 and 17.4.3: INNSEL 1111 is PC0 for COMP1 and PB12 for
/// COMP2.
#[test]
fn innsel_1111_is_a_pin() {
    for (base, inpsel, pin) in [(COMP1, 4 << 6, "PC0"), (COMP2, 0, "PB12")] {
        let mut b = chip();
        b.volts("PA0", 1.0).volts(pin, 1.5).put(base, inpsel | LAST | EN).wait(START);
        assert!(!b.out(base), "{pin}");
        b.volts(pin, 0.5).wait(3);
        assert!(b.out(base), "{pin}");
    }
}

/// RM section 17.4.1, COMP_VCSEL: 01 is VCCA, 10 VREFBUF and 11 VREF1P2, of
/// which COMP_VCDIV gives 1 to 64 parts in 64. DS table 5-33: VREFBUF is 1.5 V,
/// 2.048 V or 2.5 V, and RM section 15.11.3 its VREFBUFF_SEL.
#[test]
fn comp_vcsel_selects_what_the_divider_is_on() {
    let cases = [
        (0, F040_E_VCSEL_VCC, VCC),
        (VREFBUFFERE, F040_E_VCSEL_VREFBUF, 1.5),
        (VREFBUFFERE | 0b01 << 26, F040_E_VCSEL_VREFBUF, 2.048),
        (VREFBUFFERE | 0b10 << 26, F040_E_VCSEL_VREFBUF, 2.5),
        (0, F040_E_VCSEL_VREF1P2, 1.2),
    ];
    for (base, inpsel) in [(COMP1, 4 << 6), (COMP2, 0)] {
        for (cr2, vcsel, reference) in cases {
            for parts in [16, 32, 64] {
                let expected = reference * f64::from(parts) / 64.0;
                let common = vcsel | (parts - 1) << 20;
                let mut b = chip();
                b.volts("PA0", expected - 0.001).put(ADC_CR2, cr2).put(COMP1, common);
                let own = if base == COMP1 { common } else { 0 };
                b.put(base, own | inpsel | DIVIDER | EN).wait(DIVIDER_START);
                assert!(!b.out(base), "below {parts} parts of {reference} V");
                b.volts("PA0", expected + 0.001).wait(3);
                assert!(b.out(base), "above {parts} parts of {reference} V");
                assert_eq!(b.kinds(), []);
            }
        }
    }
}

/// DS table 5-28: the scaler takes 100 µs to start, typical. A change of
/// COMP_VCSEL to another reference starts it again.
#[test]
fn the_divider_starts_again_with_another_reference() {
    let mut b = chip();
    b.mcu.sim.allow(FindingKind::Busy);
    b.volts("PA0", 3.0).put(COMP1, F040_E_VCSEL_VREF1P2).put(COMP2, DIVIDER | EN);
    b.wait(DIVIDER_START);
    assert!(b.out(COMP2));
    b.put(COMP1, F040_E_VCSEL_VCC).wait(790);
    assert!(!b.out(COMP2));
    b.wait(20);
    assert!(b.out(COMP2));
}

/// RM sections 17.4.1 and 17.4.3, INNSEL 1101 and 1110, with the voltages of DS
/// tables 5-32 and 5-33.
#[test]
fn the_references_of_the_adc_are_inputs() {
    let cases = [(TSVREFE, VREF1P2, 1.2), (VREFBUFFERE, VREFBUF, 1.5)];
    for (cr2, innsel, volts) in cases {
        let mut b = chip();
        b.volts("PA0", volts - 0.001).put(ADC_CR2, cr2).put(COMP2, innsel | EN);
        b.wait(DIVIDER_START);
        assert!(!b.out(COMP2), "below {volts} V");
        b.volts("PA0", volts + 0.001).wait(3);
        assert!(b.out(COMP2), "above {volts} V");
    }
}

/// RM section 17.4.1: INPSEL 1111 and INNSEL 1010 are reserved, COMP_VCSEL 00
/// is "voltage divider not enabled", and VREFINT as an input needs TSVREFE.
#[test]
fn inputs_that_are_reserved_or_off_are_refused() {
    let cases = [
        (0b1010 << 2, "the reserved input 1010"),
        (0b1111 << 6, "the reserved input 1111"),
        (DIVIDER, "COMP_VCSEL at 00"),
        (F040_E_VCSEL_VREFBUF | DIVIDER, "which the ADC has off"),
        (VREF1P2, "TSVREFE in ADC_CR2 clear"),
        (0b10 << 18, "a reserved value of COMPx_CSR's PWRMODE"),
    ];
    for (csr, what) in cases {
        let mut b = chip();
        b.put(COMP1, csr | EN);
        let text = fault(&mut b);
        assert!(text.contains(what), "{what}: {text}");
    }
}
