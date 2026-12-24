//! Tests of the PY32F040's comparators. What they share with the PY32F030's is
//! tested there.
//!
//! RM is the PY32F040 Reference Manual V0.2, DS the PY32F040 Datasheet V1.1.
//! The chip is on 3.2 V. PCLK runs at 8 MHz, so a cycle is 125 ns.

use super::*;
use crate::{Param, py32f040};

const VCC: f64 = 3.2;
/// The most that a comparator takes to start in medium speed mode, and the
/// divider: DS table 5-28.
const START: u64 = 120;
const DIVIDER_START: u64 = 1600;
/// INNSEL for the divider.
const DIVIDER: u32 = 0b1011 << 2;

/// The bench with the comparators' clocks on.
fn chip() -> Bench {
    chip_with(Config::new(py32f040::device()))
}

/// The same with `config`.
fn chip_with(config: Config) -> Bench {
    let mut chip = Chip::with(config, COMP1).enable(RCC_APBENR2, 0b11 << 20);
    chip.mcu.set_volts(VCC);
    chip.at(100);
    Bench { chip, sources: BTreeMap::new() }
}

/// The text of the fault that stops the chip within a microsecond.
#[track_caller]
fn fault(b: &mut Bench) -> String {
    let later = b.mcu.now() + Time::from_us(1);
    b.mcu.advance_to(later).unwrap_err().to_string()
}

/// RM section 16.4.1, INPSEL and INNSEL of COMP1, and section 16.4.3 of COMP2.
/// DS table 3-1 has the same pins.
#[test]
fn each_comparator_compares_the_pins_that_its_register_selects() {
    let plus = [
        [
            "PC0", "PC1", "PC2", "PC3", "PA0", "PA1", "PA2", "PA3", "PA4", "PA5", "PA6", "PA7",
            "PB4", "PB5", "PB6",
        ],
        [
            "PA0", "PA1", "PA2", "PA3", "PA4", "PA5", "PB1", "PB2", "PB10", "PB12", "PB13", "PB14",
            "PB4", "PB6", "PB7",
        ],
    ];
    let minus = [
        ["PA0", "PA1", "PA2", "PA3", "PA4", "PA5", "PA6", "PA7", "PC4", "PC5"],
        ["PC0", "PC1", "PC2", "PC3", "PA0", "PA1", "PB0", "PB1", "PB2", "PB3"],
    ];
    for (which, base) in [COMP1, COMP2].into_iter().enumerate() {
        let mut b = chip();
        for pin in plus[which].iter().chain(&minus[which]) {
            b.volts(pin, 1.0);
        }
        // Each positive input against the first pin that is another, and each
        // negative input the same way.
        let pairs =
            (0..15).map(|inpsel| (inpsel, usize::from(minus[which][0] == plus[which][inpsel])));
        let others =
            (0..10).map(|innsel| (usize::from(plus[which][0] == minus[which][innsel]), innsel));
        for (inpsel, innsel) in pairs.chain(others) {
            let (high, low) = (plus[which][inpsel], minus[which][innsel]);
            b.put(base, 0).put(base, (inpsel << 6 | innsel << 2) as u32 | EN);
            b.volts(low, 1.5).wait(START);
            assert!(!b.out(base), "{high} below {low}");
            b.volts(high, 2.0).wait(3);
            assert!(b.out(base), "{high} above {low}");
            b.volts(low, 2.5).wait(3);
            assert!(!b.out(base), "{high} below {low} again");
            b.volts(high, 1.0).volts(low, 1.0);
        }
    }
}

/// RM section 16.4.1, COMP_VCDIV: "00_0000: 1/64 Vref" to "11_1111: Vref",
/// where COMP_VCSEL at 0 makes VCC Vref. Figure 16-1 has the divider at both
/// comparators.
#[test]
fn the_divider_gives_a_number_of_64ths_of_vcc_to_both_comparators() {
    for (base, inpsel, pin) in [(COMP1, 4 << 6, "PA0"), (COMP2, 0, "PA0")] {
        let mut b = chip();
        b.put(COMP1, VCDIV_EN).wait(DIVIDER_START);
        for part in [0, 1, 2, 31, 62, 63] {
            let expected = VCC * f64::from(part + 1) / 64.0;
            let divider = VCDIV_EN | part << 20;
            b.volts(pin, expected - 0.001);
            b.put(base, if base == COMP1 { divider } else { 0 }).put(COMP1, divider);
            let shared = if base == COMP1 { divider } else { 0 };
            b.put(base, shared | inpsel | DIVIDER | EN).wait(START);
            assert!(!b.out(base), "below part {part}");
            b.volts(pin, expected + 0.001).wait(3);
            assert!(b.out(base), "above part {part}");
        }
        assert_eq!(b.kinds(), []);
    }
}

/// The divider is of the supply, so it moves with it.
#[test]
fn the_divider_follows_the_supply() {
    let mut b = chip();
    b.volts("PA0", 1.7).put(COMP1, VCDIV_EN | 31 << 20).put(COMP2, DIVIDER | EN);
    b.wait(DIVIDER_START);
    assert!(b.out(COMP2), "1.6 V");
    for (vcc, high) in [(3.5, false), (3.3, true), (3.41, false)] {
        b.mcu.set_volts(vcc);
        b.wait(3);
        assert_eq!(b.out(COMP2), high, "half of {vcc} V");
    }
}

/// RM section 16.3.4: "By enabling the WINMODE bit, the non-inverting (+ input)
/// of the two comparators can be connected together". Figure 16-1 has a switch
/// from each comparator to the other's input, where section 16.4.3 calls it
/// "COMP2_INP signal of COMP2" for COMP2.
#[test]
fn a_window_comparator_compares_one_pin_with_two_thresholds() {
    // COMP1's INPSEL has PA2 as 6, and COMP2's has PB1 as 6.
    for (first, second, pin) in [(WINMODE, 0, "PB1"), (0, WINMODE, "PA2")] {
        let mut b = chip();
        b.volts("PC4", 2.0).volts("PC0", 1.0).volts("PA2", 0.0).volts("PB1", 0.0);
        b.put(COMP1, 6 << 6 | 8 << 2 | first | EN).put(COMP2, 6 << 6 | second | EN).wait(START);
        for (volts, expected) in [(0.5, (false, false)), (1.5, (false, true)), (2.5, (true, true))]
        {
            b.volts(pin, volts).wait(3);
            assert_eq!((b.out(COMP1), b.out(COMP2)), expected, "{pin} at {volts} V");
        }
    }
    let mut b = chip();
    b.put(COMP1, WINMODE | EN).put(COMP2, WINMODE | EN);
    assert!(fault(&mut b).contains("WINMODE set in both comparators"));
}

/// RM section 16.3.5: the comparators "have separate hysteresis enable signals
/// COMP1_HYST, COMP2_HYST". Sections 16.4.1 and 16.4.3: "approx. 20mV". Where
/// they lie around the threshold is not said: the model has them half above it.
#[test]
fn each_comparator_has_a_hysteresis_of_its_own() {
    // PA0 against PC4 on COMP1, and PA0 against PC0 on COMP2.
    let selects = [4 << 6 | 8 << 2, 0];
    for (hyst1, hyst2) in [(HYST, 0), (0, F040_COMP2_HYST)] {
        let mut b = chip();
        b.volts("PC4", 1.0).volts("PC0", 1.0).volts("PA0", 0.5);
        b.put(COMP1, selects[0] | hyst1 | EN).put(COMP2, selects[1] | hyst2 | EN).wait(START);
        for (volts, with, without) in [
            (1.009, false, true),
            (0.999, false, false),
            (1.011, true, true),
            (0.991, true, false),
            (0.989, false, false),
        ] {
            b.volts("PA0", volts).wait(3);
            let expected = if hyst1 != 0 { (with, without) } else { (without, with) };
            assert_eq!((b.out(COMP1), b.out(COMP2)), expected, "{volts} V");
        }
    }
}

/// DS table 5-28: tD is 50 ns typical and 150 ns at most in high speed mode,
/// and 1500 ns and 2800 ns in medium speed mode, for 0 and 12 cycles.
#[test]
fn an_output_follows_after_the_propagation_delay_of_its_mode() {
    let cases = [
        (0, Param::Typical, 1),
        (0, Param::Maximum, 2),
        (MEDIUM_SPEED, Param::Typical, 12),
        (MEDIUM_SPEED, Param::Maximum, 23),
    ];
    for (mode, param, cycles) in cases {
        let config = Config::new(py32f040::device());
        let config = config.param("tD(HS)", param).unwrap().param("tD(MS)", param).unwrap();
        let mut b = chip_with(config);
        b.volts("PA0", 1.0).volts("PC4", 2.0);
        b.put(COMP1, 4 << 6 | 8 << 2 | mode | EN).wait(START).volts("PA0", 3.0);
        assert_eq!(b.changes_after(40), Some(cycles), "{mode:#X} {param:?}");
    }
}

/// DS table 5-28: a comparator starts in up to 5 µs, and the scaler in 100 µs
/// typical and 200 µs at most.
#[test]
fn a_comparator_on_the_divider_starts_with_it() {
    let mut b = chip();
    b.mcu.sim.allow(FindingKind::Busy);
    b.volts("PA0", 3.0).put(COMP1, VCDIV_EN).put(COMP2, DIVIDER | EN).wait(790);
    assert!(!b.out(COMP2));
    assert_eq!(b.kinds(), [FindingKind::Busy]);
    b.wait(20);
    assert!(b.out(COMP2));
    b.wait(DIVIDER_START);
    let findings = b.kinds().len();
    assert!(b.out(COMP2));
    assert_eq!(b.kinds().len(), findings);
}

/// RM section 16.4.1, INNSEL: the inputs of which the model has no voltage, and
/// the reserved ones. Section 16.4.3 has the same for COMP2.
#[test]
fn inputs_that_are_not_modelled_are_refused() {
    let cases = [
        (0b1010 << 2, "the reserved input 1010"),
        (DIVIDER, "without COMP1_CSR's COMP_VCDIV_EN"),
        (0b1100 << 2, "the temperature sensor"),
        (0b1101 << 2, "VREF1P2"),
        (0b1110 << 2, "VREFBUF"),
        (0b1111 << 2, "an operational amplifier"),
        (0b1111 << 6, "the reserved input 1111"),
        (0b10 << 18, "a reserved value of COMPx_CSR's PWRMODE"),
        (0b11 << 18, "a reserved value of COMPx_CSR's PWRMODE"),
    ];
    for base in [COMP1, COMP2] {
        for (csr, what) in cases {
            let mut b = chip();
            b.put(base, csr | EN);
            let text = fault(&mut b);
            assert!(text.contains(what), "{what}: {text}");
        }
    }
    let mut b = chip();
    b.put(COMP1, VCDIV_EN | VCSEL).put(COMP2, DIVIDER | EN);
    assert!(fault(&mut b).contains("a part of VREFBUF"));
}

/// RM sections 16.4.1 and 16.4.3. There is no LOCK.
#[test]
fn the_registers_have_only_the_bits_of_the_manual() {
    for (base, bits) in [(COMP1, 0x0FFD_8BFD), (COMP2, 0x000C_8BFF)] {
        let mut b = chip();
        assert_eq!((b.get(base), b.get(base + reg::FR)), (0, 0));
        b.put(base, bits & !EN);
        assert_eq!(b.get(base) & !COMP_OUT, bits & !EN);
        for bit in (0..32).filter(|&bit| bit != 30 && bits >> bit & 1 == 0) {
            let text = b.mcu.write(base, Size::Word, 1 << bit).unwrap_err().to_string();
            assert!(text.contains("a reserved bit of COMPx_CSR"), "bit {bit}: {text}");
        }
    }
}

/// RM section 16.3.7: "the response time is (FLTCNT+1)T".
#[test]
fn the_filter_passes_what_holds_for_fltcnt_plus_1_periods() {
    let mut b = chip();
    b.volts("PA0", 1.0).volts("PC4", 2.0).put(COMP1 + reg::FR, 9 << 16 | FLTEN);
    b.put(COMP1, 4 << 6 | 8 << 2 | EN).wait(START).volts("PA0", 3.0);
    assert_eq!(b.changes_after(40), Some(1 + 10));
}

/// RM section 16.3.8: "Each comparator has a separate EXTI line (17 and 18)".
#[test]
fn each_output_raises_its_exti_line() {
    for (line, base, csr) in [(17, COMP1, 4 << 6 | 8 << 2), (18, COMP2, 9 << 2)] {
        let mut b = chip();
        b.volts("PA0", 1.0).volts("PC4", 2.0).volts("PB3", 2.0).put(base, csr | EN).wait(START);
        b.put(EXTI, 1 << line).or(EXTI + 0x80, 1 << line);
        assert_eq!(b.get(EXTI + 0x0C), 0);
        b.volts("PA0", 3.0).wait(4);
        assert_eq!(b.get(EXTI + 0x0C), 1 << line);
        assert!(b.requests(IRQ));
    }
}
