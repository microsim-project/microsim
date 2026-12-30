//! Tests of the PY32F032's comparators against its Reference Manual (Chinese)
//! V0.3 ("RM") and its Datasheet V0.11 ("DS"), for what differs from the
//! PY32F031's.
//!
//! The chip is on 3.2 V. PCLK runs at 8 MHz, so a cycle is 125 ns.

use super::f040::{START, VCC, fault};
use super::*;
use crate::py32f032;

const ADC_CCR: u32 = 0x4001_2708;
const VREFBUF_CR: u32 = 0x4001_0800;
const COMP_CCSR: u32 = COMP1 + reg::CCSR;
const EXTI_IMR: u32 = EXTI + 0x18;
const TIM1: u32 = 0x4001_2C00;
const TIM3: u32 = 0x4000_0400;
/// PA1 as COMP1's INPSEL, and PA3 as COMP2's. RM sections 15.5.1 and 15.5.4.
const PA1: u32 = 2 << 5;
const PA3: u32 = 2 << 5;
/// INMSEL of VREFCMP, the temperature sensor, VREFINT and VREFBUF, for COMP1
/// and COMP2.
const DIVIDER: [u32; 2] = [3 << 2, 3 << 1];
const SENSOR: [u32; 2] = [4 << 2, 4 << 1];
const VREFINT: [u32; 2] = [5 << 2, 5 << 1];
const VREFBUF: [u32; 2] = [6 << 2, 6 << 1];
/// The cycles within which VREFBUF starts, 450 µs by DS table 5-34.
const VREFBUF_START: u64 = 3600;

/// The bench with the clocks of the comparators, the ADC, VREFBUF, SYSCFG and
/// TIM1 on.
fn chip() -> Bench {
    let config = Config::new(py32f032::device()).temperature(30.0);
    let clocks = 1 << 26 | 0b111 << 20 | 1 << 11 | 1;
    let mut chip = Chip::with(config, COMP1).enable(RCC_APBENR2, clocks);
    chip.mcu.volts_set(VCC);
    chip.at(100);
    Bench { chip, sources: BTreeMap::new() }
}

/// Whether the signal `name` is high.
fn is_high(b: &Bench, name: &str) -> bool {
    b.mcu.nets().level(b.mcu.nets().find(name).unwrap()) == Level::High
}

/// The outputs for the pin, for EXTI and for the timers of COMP1.
fn outputs(b: &Bench) -> [bool; 3] {
    ["COMP1_OUT", "COMP1_INT", "COMP1_TIM"].map(|name| is_high(b, name))
}

/// RM sections 15.5.1 and 15.5.4, INPSEL and INMSEL.
#[test]
fn each_comparator_compares_the_pins_that_its_register_selects() {
    let plus = [&["PB8", "PB2", "PA1"][..], &["PB4", "PB6", "PA3", "PF3"]];
    let minus = [&["PB1", "PA0"][..], &["PA2", "PB7", "PB3"]];
    for (which, (base, field)) in [(COMP1, 2), (COMP2, 1)].into_iter().enumerate() {
        for (inpsel, high) in (0..).zip(plus[which]) {
            for (inmsel, low) in (0..).zip(minus[which]) {
                let mut b = chip();
                b.volts(high, 1.0).volts(low, 1.5);
                b.put(base, inpsel << 5 | inmsel << field | EN).wait(START);
                assert!(!b.out(base), "{high} below {low}");
                b.volts(high, 2.0).wait(3);
                assert!(b.out(base), "{high} above {low}");
                b.volts(low, 2.5).wait(3);
                assert!(!b.out(base), "{high} below {low} again");
                assert_eq!(b.kinds(), []);
            }
        }
    }
}

/// RM section 15.3.2: a pin has to be in analog mode. It asks for a bit in
/// SYSCFG.P*_ANA2EN too, but by section 10.1.8 the inputs have none.
#[test]
fn an_input_needs_analog_mode() {
    let mut b = chip();
    // RCC_IOPENR, and PA1 as an input in GPIOA_MODER.
    b.or(0x4002_1034, 1);
    let moder = b.get(0x5000_0000);
    b.put(0x5000_0000, moder & !(0b11 << 2)).put(COMP1, PA1 | EN);
    assert!(fault(&mut b).contains("not in analog mode"));
}

/// RM section 15.5.3: VCDIV has 1 to 64 parts in 64 of VCC with SSEL set, and
/// of VREFBUF without it, for both comparators. Section 31.1.1: VREFBUF is
/// 1.024 V, 1.5 V or 2.048 V.
#[test]
fn vrefcmp_is_a_part_of_vcc_or_of_vrefbuf() {
    for (ssel, select, full) in [(SSEL, 0, VCC), (0, 0, 1.024), (0, 1, 1.5), (0, 2, 2.048)] {
        for part in [0, 31, 63] {
            let volts = full * f64::from(part + 1) / 64.0;
            if volts + 0.001 > VCC {
                continue;
            }
            for (which, (base, input, pin)) in
                [(COMP1, PA1, "PA1"), (COMP2, PA3, "PA3")].into_iter().enumerate()
            {
                let mut b = chip();
                b.put(VREFBUF_CR, 1 << 3 | select).volts(pin, volts - 0.001);
                let ccsr = VREFCMP_EN | ssel | part << 1;
                b.put(COMP_CCSR, ccsr).put(base, input | DIVIDER[which] | EN);
                assert_eq!(b.get(COMP_CCSR), ccsr);
                b.wait(VREFBUF_START);
                assert!(!b.out(base), "below {volts} V");
                b.volts(pin, volts + 0.001).wait(3);
                assert!(b.out(base), "above {volts} V");
                assert_eq!(b.kinds(), []);
            }
        }
    }
}

/// COMP_CCSR is a register of COMP1, and its other bits are reserved: RM
/// section 15.5.3.
#[test]
fn comp_ccsr_is_in_comp1_alone() {
    let mut b = chip();
    assert!(b.refused(reg::CCSR, 1 << 8).contains("a reserved bit of COMP_CCSR"));
    assert!(b.mcu.read(COMP2 + reg::CCSR, Size::Word).is_err());
    assert!(b.mcu.write(COMP2 + reg::CCSR, Size::Word, 1).is_err());
}

/// RM sections 15.5.1 and 15.5.4: the temperature sensor needs TS_EN in
/// ADC_CCR, VREFINT VREFINT_EN and VREFBUF VREFBUF_EN. DS tables 5-32 to 5-34:
/// 0.76 V at 30 °C, 1.2 V and 1.5 V.
#[test]
fn the_references_are_negative_inputs_once_they_are_on() {
    let references = [
        (SENSOR, ADC_CCR, 1 << 23, 0.76, "the temperature sensor, which the ADC has off"),
        (VREFINT, ADC_CCR, 1 << 22, 1.2, "with VREFINT_EN in ADC_CCR clear"),
        (VREFBUF, VREFBUF_CR, 1 << 3 | 1, 1.5, "with VREFBUF_EN in VREFBUF_CR clear"),
    ];
    for (inmsel, register, enable, volts, what) in references {
        for (which, (base, input, pin)) in
            [(COMP1, PA1, "PA1"), (COMP2, PA3, "PA3")].into_iter().enumerate()
        {
            let mut b = chip();
            b.volts(pin, volts - 0.001).put(register, enable);
            b.put(base, input | inmsel[which] | EN).wait(VREFBUF_START);
            assert!(!b.out(base), "below {volts} V");
            b.volts(pin, volts + 0.001).wait(3);
            assert!(b.out(base), "above {volts} V");
            assert_eq!(b.kinds(), []);
            let mut b = chip();
            b.volts(pin, 1.0).put(base, input | inmsel[which] | EN);
            assert!(fault(&mut b).contains(what), "{what}");
        }
    }
    for (ccsr, what) in [(0, "without COMP_CCSR's VREFCMP_EN"), (VREFCMP_EN, "VREFBUF_EN")] {
        let mut b = chip();
        b.volts("PA1", 1.0).put(COMP_CCSR, ccsr).put(COMP1, PA1 | DIVIDER[0] | EN);
        assert!(fault(&mut b).contains(what), "{what}");
    }
}

/// RM section 15.3.6: with WINMODE in COMP2 its positive input is COMP1's, and
/// the reverse. Not both.
#[test]
fn a_window_comparator_compares_one_pin_with_two_thresholds() {
    // COMP2's INPSEL 011 is PF3.
    for (first, second, pin) in [(WINMODE, 0, "PF3"), (0, WINMODE, "PA1")] {
        let mut b = chip();
        b.volts("PB1", 2.0).volts("PA2", 1.0).volts("PF3", 0.0).volts("PA1", 0.0);
        b.put(COMP1, PA1 | first | EN).put(COMP2, 3 << 5 | second | EN).wait(START);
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

/// RM section 15.3.7: HYST of each comparator is its own. DS table 5-30: 20 mV.
#[test]
fn each_comparator_has_a_hysteresis_of_its_own() {
    for (base, plus, minus, other) in [(COMP1, "PA1", "PB1", COMP2), (COMP2, "PA3", "PA2", COMP1)] {
        for (hyst, moved) in [(HYST, true), (0, false)] {
            let mut b = chip();
            b.volts(plus, 0.5).volts(minus, 1.0).put(other, HYST ^ hyst);
            b.put(base, 2 << 5 | hyst | EN).wait(START);
            for (volts, high) in [(1.009, !moved), (1.011, true), (0.991, moved), (0.989, false)] {
                b.volts(plus, volts).wait(3);
                assert_eq!(b.out(base), high, "{volts} V, HYST {moved}");
            }
        }
    }
}

/// DS table 5-30, tD: 50 ns in high speed mode and 1.5 µs in medium speed mode,
/// typical. RM section 15.5.1: PWRMODE is one bit.
#[test]
fn an_output_follows_after_the_propagation_delay_of_its_mode() {
    for (mode, cycles) in [(0, 1), (1 << 18, 12)] {
        let mut b = chip();
        b.volts("PA1", 1.0).volts("PB1", 2.0).put(COMP1, PA1 | mode | EN).wait(3 * START);
        b.volts("PA1", 3.0);
        assert_eq!(b.changes_after(40), Some(cycles));
    }
}

/// RM section 15.5.1: COMP_OUT "reflects the output level of COMP1 after the
/// polarity selection". Figure 15-1 has POLARITY before all the outputs.
#[test]
fn polarity_reverses_every_output() {
    for (polarity, reversed) in [(0, false), (POLARITY, true)] {
        let mut b = chip();
        b.volts("PA1", 1.0).volts("PB1", 2.0).put(COMP1, PA1 | polarity | EN).wait(START);
        assert_eq!((b.out(COMP1), outputs(&b)), (reversed, [reversed; 3]));
        b.volts("PA1", 3.0).wait(3);
        assert_eq!((b.out(COMP1), outputs(&b)), (!reversed, [!reversed; 3]));
    }
}

/// RM section 15.5.1, INT_OUT_SEL: 0 has the output inside the chip come from
/// the comparison "without filtering or digital synchronisation", and 1 has it
/// the same as the one outside. Section 15.3.9: the filter takes FLTCNT + 1
/// periods. Figure 15-1 has the pin behind INT_OUT_SEL too.
#[test]
fn int_out_sel_has_exti_and_the_timers_wait_for_the_filter() {
    for (select, waits) in [(0, false), (INT_OUT_SEL, true)] {
        let mut b = chip();
        b.volts("PA1", 1.0).volts("PB1", 2.0).put(COMP1 + reg::FR, 9 << 16 | FLTEN);
        b.put(COMP1, PA1 | select | EN).wait(START);
        b.volts("PA1", 3.0).wait(3);
        assert_eq!(outputs(&b), [false, !waits, !waits]);
        b.wait(12);
        assert_eq!(outputs(&b), [true; 3]);
        // A pulse shorter than the filter's time.
        b.volts("PA1", 1.0).wait(3);
        assert_eq!(outputs(&b), [true, waits, waits]);
        b.volts("PA1", 3.0).wait(20);
        assert_eq!(outputs(&b), [true; 3]);
    }
}

/// RM section 15.5.1, BLANKSEL: TIM1_OC4, TIM1_OC5 and TIM3_OC3. Section
/// 15.3.4: the comparator's output is ANDed with the reverse of the blanking
/// signal. Figure 15-1 has that for the timers alone.
#[test]
fn a_timers_output_blanks_the_comparator_for_the_timers() {
    // TIMx_CCMR2 and CCMR3 with PWM mode 1, TIMx_CCER, and the duty of 5 in 10.
    let timers = [
        (1, TIM1, 0x1C, 0b110 << 12, 1 << 12, 0x40),
        (2, TIM1, 0x50, 0b110 << 4, 1 << 16, 0x48),
        (3, TIM3, 0x1C, 0b110 << 4, 1 << 8, 0x3C),
    ];
    for (blanksel, timer, ccmr, mode, ccer, ccr) in timers {
        for polarity in [0, POLARITY] {
            let mut b = chip();
            b.or(0x4002_103C, 1 << 1); // TIM3EN in RCC_APBENR1
            b.put(timer + 0x2C, 9).put(timer + ccr, 5).put(timer + ccmr, mode);
            b.put(timer + 0x20, ccer);
            if timer == TIM1 {
                b.put(timer + 0x44, 1 << 15); // MOE
            }
            let (above, below) = if polarity == 0 { (3.0, 1.0) } else { (1.0, 3.0) };
            b.volts("PA1", above).volts("PB1", 2.0);
            b.put(COMP1, PA1 | blanksel << 12 | polarity | EN).wait(START);
            b.put(timer, 1);
            let signal = ["TIM1_CH4", "TIM1_OC5", "TIM3_CH3"][blanksel as usize - 1];
            let mut seen = [0, 0];
            for _ in 0..40 {
                b.wait(1);
                let blank = is_high(&b, signal);
                seen[usize::from(blank)] += 1;
                assert_eq!(outputs(&b), [true, true, !blank], "BLANKSEL {blanksel}");
            }
            assert!(seen.iter().all(|&cycles| cycles >= 15), "{seen:?}");
            b.volts("PA1", below).wait(3);
            assert_eq!(outputs(&b), [false; 3]);
        }
    }
    let mut b = chip();
    for blanksel in 4..8 {
        assert!(b.refused(reg::CSR, blanksel << 12).contains("BLANKSEL"));
    }
}

/// RM section 15.4: the outputs are EXTI's lines 17 and 18. DS table 3-1: PA0
/// has COMP1_OUT as AF7 and PA2 COMP2_OUT.
#[test]
fn each_output_goes_to_exti_and_to_a_pin() {
    for (base, plus, minus, line, pad) in
        [(COMP1, "PA1", "PB1", 17, "PA0"), (COMP2, "PA3", "PB7", 18, "PA2")]
    {
        let mut b = chip();
        b.or(0x4002_1034, 1); // GPIOAEN in RCC_IOPENR
        let pin = pad[2..].parse::<u32>().unwrap();
        let moder = b.get(0x5000_0000) & !(0b11 << (2 * pin)) | 0b10 << (2 * pin);
        b.put(0x5000_0020, 7 << (4 * pin)).put(0x5000_0000, moder);
        let inmsel = if base == COMP1 { 0 } else { 1 << 1 };
        b.volts(plus, 1.0).volts(minus, 2.0).put(base, 2 << 5 | inmsel | EN).wait(START);
        b.or(EXTI, 1 << line).or(EXTI_IMR, 1 << line);
        let level = |b: &Bench| b.mcu.nets().level(b.mcu.pad(pad).unwrap());
        assert_eq!((level(&b), b.get(EXTI + 0x0C)), (Level::Low, 0));
        b.volts(plus, 3.0).wait(4);
        assert_eq!((level(&b), b.get(EXTI + 0x0C)), (Level::High, 1 << line));
        // RM table 12-1: position 12.
        assert!(b.requests(12));
    }
}

/// RM sections 15.5.1, 15.5.2, 15.5.4 and 15.5.5: the bits of each register,
/// and their reserved values.
#[test]
fn the_registers_have_only_the_bits_of_the_manual() {
    let mut b = chip();
    for (base, inmsel) in [(COMP1, 0b111 << 2), (COMP2, 0b1111 << 1)] {
        let bits = 0b111 << 5 | WINMODE | 3 << 12 | POLARITY | HYST | 1 << 18 | INT_OUT_SEL;
        b.put(base, bits | inmsel);
        assert_eq!(b.get(base) & !COMP_OUT, bits | inmsel);
        for bit in (0..32)
            .map(|bit| 1 << bit)
            .filter(|bit| (bits | inmsel | BLANKSEL | EN | COMP_OUT | LOCK) & bit == 0)
        {
            assert!(b.mcu.write(base, Size::Word, bit).is_err(), "{bit:#x}");
        }
        b.put(base, 0).put(base + 4, 0xFFFF_0001);
        assert_eq!(b.get(base + 4), 0xFFFF_0001);
        assert!(b.mcu.write(base + 4, Size::Word, 2).is_err());
    }
    for (base, csr, what) in [
        (COMP1, 5 << 5, "a reserved input of COMPx_CSR's INPSEL"),
        (COMP2, 6 << 5, "a reserved input of COMPx_CSR's INPSEL"),
        (COMP2, 9 << 1, "a reserved input of COMPx_CSR's INMSEL"),
    ] {
        let mut b = chip();
        b.put(base, csr | EN);
        assert!(fault(&mut b).contains(what), "{csr:#x}");
    }
}

/// RM sections 15.3.5 and 15.5.1: LOCK makes "the whole register read-only"
/// until the chip is reset.
#[test]
fn a_locked_register_keeps_all_its_bits_until_the_chip_is_reset() {
    let mut b = chip();
    b.put(COMP1, PA1 | LOCK).put(COMP1, 0).put(COMP1, 1 << 18 | EN);
    assert_eq!(b.get(COMP1), PA1 | LOCK);
    // COMP_CCSR is another register.
    b.put(COMP_CCSR, SSEL);
    assert_eq!(b.get(COMP_CCSR), SSEL);
    b.system_reset();
    b.or(RCC_APBENR2, 1 << 21);
    assert_eq!((b.get(COMP1), b.get(COMP_CCSR)), (0, 0));
}
