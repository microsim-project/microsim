//! Tests of the PY32F07x's COMP3. What it shares with the PY32F040's
//! comparators is tested there.
//!
//! RM is the PY32F07X Reference Manual V0.2, DS the PY32F072 Datasheet V1.3.
//! The chip is on 3.2 V. PCLK runs at 8 MHz, so a cycle is 125 ns.

use super::*;
use crate::{Param, py32f072};

const COMP3: u32 = 0x4001_0220;
/// The pins that INPSEL and INNSEL select from 0 on: RM section 18.4.5, and DS
/// table 3-2.
const PINS: [&str; 5] = ["PA5", "PB1", "PB11", "PB14", "PC7"];
/// The most that a comparator takes to start in medium speed mode: DS table
/// 5-27.
const START: u64 = 120;
/// INPSEL for PB1.
const ON_PB1: u32 = 1 << 6;

/// The bench with the three comparators' clocks on.
fn chip() -> Bench {
    chip_with(Config::new(py32f072::device()))
}

/// The same with `config`.
fn chip_with(config: Config) -> Bench {
    let mut chip = Chip::with(config, COMP3).enable(RCC_APBENR2, 0b111 << 20);
    chip.mcu.set_volts(3.2);
    chip.at(100);
    Bench { chip, sources: BTreeMap::new() }
}

#[test]
fn comp3_compares_the_pins_that_its_register_selects() {
    let mut b = chip();
    for pin in PINS {
        b.volts(pin, 1.0);
    }
    for (plus, minus) in [(0, 1), (1, 0), (2, 3), (3, 2), (4, 0), (0, 4)] {
        let (high, low) = (PINS[plus], PINS[minus]);
        b.put(COMP3, 0).put(COMP3, (plus << 6 | minus << 2) as u32 | EN);
        b.volts(low, 1.5).wait(START);
        assert!(!b.out(COMP3), "{high} below {low}");
        b.volts(high, 2.0).wait(3);
        assert!(b.out(COMP3), "{high} above {low}");
        b.volts(low, 2.5).wait(3);
        assert!(!b.out(COMP3), "{high} below {low} again");
        b.volts(high, 1.0).volts(low, 1.0);
    }
    assert_eq!(b.kinds(), []);
}

/// RM section 18.4.5, INNSEL 1000 and 1001: VREF1P2 and VREFBUF. The voltages
/// are those of DS tables 5-31 and 5-32.
#[test]
fn comp3_compares_with_the_references_of_the_adc() {
    const ADC_CR2: u32 = 0x4001_2408;
    for (cr2, innsel, volts) in
        [(1 << 23, 8, 1.2), (1 << 25 | 0b01 << 26, 9, 2.14), (1 << 25 | 0b10 << 26, 9, 2.66)]
    {
        let mut b = chip();
        b.or(RCC_APBENR2, 1 << 9);
        b.volts("PB1", volts - 0.001).put(ADC_CR2, cr2).put(COMP3, ON_PB1 | innsel << 2 | EN);
        b.wait(START);
        assert!(!b.out(COMP3), "below {volts} V");
        b.volts("PB1", volts + 0.001).wait(3);
        assert!(b.out(COMP3), "above {volts} V");
        assert_eq!(b.kinds(), []);
    }
}

/// RM section 18.4.5, INNSEL 1010: OPA3_VIN. With both inputs of OPA3 at a
/// fixed voltage it is 0.1 V or VCC - 0.2 V (DS table 5-28).
#[test]
fn comp3_compares_with_the_third_operational_amplifier() {
    const OPA_CR1: u32 = 0x4001_0334;
    let mut b = chip();
    b.or(RCC_APBENR1, 1 << 30);
    b.put(OPA_CR1, 1 << 7);
    b.volts("PB1", 2.0).volts("PB13", 1.1).volts("PB12", 1.0).wait(200);
    b.put(COMP3, ON_PB1 | 0b1010 << 2 | EN).wait(START);
    assert!(!b.out(COMP3), "2 V against 3 V");
    b.volts("PB13", 0.9).wait(20);
    assert!(b.out(COMP3), "2 V against 0.1 V");
    assert_eq!(b.kinds(), []);
}

/// RM section 18.4.5: what INPSEL and INNSEL reserve, and what has no model.
#[test]
fn inputs_of_comp3_that_are_not_modelled_are_refused() {
    let mut cases = vec![
        (7 << 2, "the temperature sensor"),
        (0b10 << 18, "a reserved value of COMPx_CSR's PWRMODE"),
    ];
    cases.extend((7..16).map(|inpsel| (inpsel << 6, "a reserved input of COMP3_CSR's INPSEL")));
    cases.extend((11..16).map(|innsel| (innsel << 2, "a reserved input of COMP3_CSR's INNSEL")));
    cases.extend([5 << 6, 6 << 6, 5 << 2, 6 << 2].map(|dac| (dac, "the DAC")));
    for (csr, what) in cases {
        let mut b = chip();
        b.put(COMP3, csr | EN);
        let later = b.mcu.now() + Time::from_us(1);
        let text = b.mcu.advance_to(later).unwrap_err().to_string();
        assert!(text.contains(what), "{what}: {text}");
    }
}

/// RM section 18.4.5: no WINMODE and no divider, and COMP3_HYST in bit 1.
#[test]
fn comp3s_register_has_only_the_bits_of_the_manual() {
    const BITS: u32 = 0x000C_83FF;
    let mut b = chip();
    assert_eq!((b.get(COMP3), b.get(COMP3 + reg::FR)), (0, 0));
    b.put(COMP3, BITS & !EN);
    assert_eq!(b.get(COMP3) & !COMP_OUT, BITS & !EN);
    for bit in (0..32).filter(|&bit| bit != 30 && BITS >> bit & 1 == 0) {
        let text = b.mcu.write(COMP3, Size::Word, 1 << bit).unwrap_err().to_string();
        assert!(text.contains("a reserved bit of COMPx_CSR"), "bit {bit}: {text}");
    }
}

/// RM section 18.4.5, COMP3_HYST: "about 20mV". The model has half of it on
/// either side of the threshold.
#[test]
fn comp3_has_a_hysteresis_of_its_own() {
    let mut b = chip();
    b.volts("PB1", 0.5).volts("PA5", 1.0).put(COMP3, ON_PB1 | 1 << 1 | EN).wait(START);
    for (volts, expected) in [(1.009, false), (1.011, true), (0.991, true), (0.989, false)] {
        b.volts("PB1", volts).wait(3);
        assert_eq!(b.out(COMP3), expected, "{volts} V");
    }
}

/// DS table 5-27: tD is 40 ns typical and 70 ns at most in high speed mode, and
/// 0.9 µs and 2.3 µs in medium speed mode, for 0 and 7.2, and 0 and 18.4
/// cycles.
#[test]
fn comp3_follows_after_the_propagation_delay_of_its_mode() {
    let cases = [
        (0, Param::Typical, 1),
        (0, Param::Maximum, 1),
        (MEDIUM_SPEED, Param::Typical, 8),
        (MEDIUM_SPEED, Param::Maximum, 19),
    ];
    for (mode, param, cycles) in cases {
        let config = Config::new(py32f072::device());
        let config = config.param("tD(HS)", param).unwrap().param("tD(MS)", param).unwrap();
        let mut b = chip_with(config);
        b.volts("PB1", 1.0).volts("PA5", 2.0).put(COMP3, ON_PB1 | mode | EN).wait(START);
        b.volts("PB1", 3.0);
        let after = (1..=40).find(|_| {
            b.wait(1);
            b.out(COMP3)
        });
        assert_eq!(after, Some(cycles), "{mode:#X} {param:?}");
    }
}

/// RM section 8.5.17: COMP3SEL, bit 10 of RCC_CCIPR, puts COMP3 on the LSC.
#[test]
fn comp3sel_clocks_comp3_with_the_lsi() {
    let mut b = chip();
    b.put(RCC_CSR, 1).put(RCC_CCIPR, 1 << 10).put(COMP3 + reg::FR, 3 << 16 | FLTEN);
    b.volts("PB1", 1.0).volts("PA5", 2.0).put(COMP3, ON_PB1 | EN);
    let before = lsi_edge(100, 20);
    b.at(before + 1);
    b.volts("PB1", 3.0);
    let expected = lsi_edge(100, 25);
    b.at(expected - 1);
    assert!(!b.out(COMP3));
    b.at(expected);
    assert!(b.out(COMP3));
}

/// RM section 13.2.6: line 20 is on COMP3's output.
#[test]
fn comp3s_output_raises_exti_line_20() {
    let mut b = chip();
    b.volts("PB1", 1.0).volts("PA5", 2.0).put(COMP3, ON_PB1 | EN).wait(START);
    b.put(EXTI, 1 << 20).or(EXTI + 0x80, 1 << 20);
    assert_eq!(b.get(EXTI + 0x0C), 0);
    b.volts("PB1", 3.0).wait(4);
    assert_eq!(b.get(EXTI + 0x0C), 1 << 20);
    assert!(b.requests(IRQ));
}

/// RM section 8.5.12: COMP3RST, bit 22 of RCC_APBRSTR2.
#[test]
fn a_reset_of_comp3_leaves_the_others() {
    let mut b = chip();
    b.put(COMP3, ON_PB1).put(COMP2, 1 << 6).put(RCC_APBRSTR2, 1 << 22).put(RCC_APBRSTR2, 0);
    assert_eq!((b.get(COMP3), b.get(COMP2)), (0, 1 << 6));
}
