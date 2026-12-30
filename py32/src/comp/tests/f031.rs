//! Tests of the PY32F031's comparators against its Reference Manual V0.6 ("RM")
//! and its Datasheet V1.1 ("DS"), for what differs from the PY32F030's.
//!
//! The chip is on 3.2 V. PCLK runs at 8 MHz, so a cycle is 125 ns.

use microsim_loader::Segment;

use super::f040::{START, VCC, fault};
use super::*;
use crate::py32f031;

const PA_ANA2EN: u32 = 0x4001_0020;
const PB_ANA2EN: u32 = 0x4001_0024;
const PF_ANA2EN: u32 = 0x4001_0028;
const ADC_CR: u32 = 0x4001_2408;
const ADC_CCR: u32 = 0x4001_2708;
const OPA_CR: u32 = 0x4001_0334;
/// VREFCMP as INMSEL of COMP1 and of COMP2.
const DIVIDER: [u32; 2] = [6 << 5, 4 << 5];
/// PA1 as COMP1's INPSEL, and PA5 as COMP2's.
const PA1: u32 = 2 << 8;
const PA5: u32 = 2 << 8;

/// The bench with the clocks of the comparators, the ADC, SYSCFG and the
/// operational amplifiers on, and no pin connected.
fn unconnected() -> Bench {
    let config = Config::new(py32f031::device()).temperature(30.0);
    let mut chip = Chip::with(config, COMP1).enable(RCC_APBENR2, 0b111 << 20 | 1);
    chip.or(RCC_APBENR1, 1 << 30);
    chip.mcu.volts_set(VCC);
    chip.at(100);
    Bench { chip, sources: BTreeMap::new() }
}

/// The same with every pin connected.
fn chip() -> Bench {
    let mut b = unconnected();
    b.put(PA_ANA2EN, 0xFFFF).put(PB_ANA2EN, 0xFFFF).put(PF_ANA2EN, 0xFFF);
    b
}

/// RM sections 15.4.1 and 15.4.3, INPSEL and INMSEL.
#[test]
fn each_comparator_compares_the_pins_that_its_register_selects() {
    let plus = [&["PB8", "PB2", "PA1"][..], &["PB6", "PB4", "PA5", "PA4", "PA3", "PF3"]];
    let minus = [&[(0, "PB1"), (2, "PA0")][..], &[(0, "PB7"), (1, "PB3"), (2, "PA2")]];
    for (which, base) in [COMP1, COMP2].into_iter().enumerate() {
        for (inpsel, high) in (0..).zip(plus[which]) {
            for &(inmsel, low) in minus[which] {
                let mut b = chip();
                b.volts(high, 1.0).volts(low, 1.5);
                b.put(base, inpsel << 8 | inmsel << 5 | EN).wait(START);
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

/// RM section 15.3.2: "I/O used as input to the comparator must be configured
/// in analog mode in the GPIO register and the corresponding PAD in the
/// SYSCFG.P*_ANA2EN register needs to be enabled."
#[test]
fn an_input_needs_its_bit_in_syscfg_and_analog_mode() {
    let connect = |pa, pb| {
        let mut b = unconnected();
        b.volts("PA1", 2.0).volts("PB1", 1.0).put(PA_ANA2EN, pa).put(PB_ANA2EN, pb);
        b.put(COMP1, PA1 | EN);
        b
    };
    let mut b = connect(1 << 1, 1 << 1);
    b.wait(START);
    assert!(b.out(COMP1));
    // Disconnected while it is on.
    b.put(PA_ANA2EN, 0);
    assert!(fault(&mut b).contains("Px_ANA2EN is clear"));
    for (pa, pb) in [(0, 1 << 1), (1 << 1, 0), (!(1 << 1) & 0xFFFF, 0xFFFF)] {
        assert!(fault(&mut connect(pa, pb)).contains("Px_ANA2EN is clear"));
    }
    let mut b = chip();
    // RCC_IOPENR, and PA1 as an input in GPIOA_MODER.
    b.or(0x4002_1034, 1);
    let moder = b.get(0x5000_0000);
    b.put(0x5000_0000, moder & !(0b11 << 2)).put(COMP1, PA1 | EN);
    assert!(fault(&mut b).contains("not in analog mode"));
}

/// RM section 15.4.1: VCDIV has 1 to 64 parts in 64 of VCC with VCSEL set, and
/// of VREFBUF without it. DS table 5-35: VREFBUF is 1.024 V to 2.5 V by RM
/// section 14.11.3's VREFBUF_SEL. Both comparators have it as an input.
#[test]
fn vrefcmp_is_a_part_of_vcc_or_of_vrefbuf() {
    let references = [(VCSEL, 0, VCC), (0, 0, 1.024), (0, 1, 1.5), (0, 2, 2.048), (0, 3, 2.5)];
    for (vcsel, sel, full) in references {
        for part in [0, 31, 62] {
            let volts = full * f64::from(part + 1) / 64.0;
            let common = VCDIV_EN | vcsel | part << 20;
            for (base, inpsel, pin) in [(COMP1, PA1, "PA1"), (COMP2, PA5, "PA5")] {
                let mut b = chip();
                b.put(ADC_CR, sel << 6 | 1 << 5).volts(pin, volts - 0.001);
                let which = usize::from(base == COMP2);
                b.put(COMP1, common);
                b.put(base, if which == 0 { common } else { 0 } | inpsel | DIVIDER[which] | EN);
                b.wait(START);
                assert!(!b.out(base), "below {volts} V");
                b.volts(pin, volts + 0.001).wait(3);
                assert!(b.out(base), "above {volts} V");
                assert_eq!(b.kinds(), []);
            }
        }
    }
}

/// RM section 15.4.1, VCSEL: "When configuring VREFBUF, you need to configure
/// ADC_CR.VREFBUF_EN = 1 first".
#[test]
fn what_vrefcmp_needs_is_a_fault_without_it() {
    for (csr, what) in [(0, "without COMP1_CSR's VCDIV_EN"), (VCDIV_EN, "which the ADC has off")] {
        let mut b = chip();
        b.volts("PA1", 1.0).put(COMP1, csr | PA1 | DIVIDER[0] | EN);
        let text = fault(&mut b);
        assert!(text.contains(what), "{what}: {text}");
    }
}

/// RM sections 15.4.1 and 15.4.3: TS_VOUT is INMSEL 100 of COMP1 and 011 of
/// COMP2. RM section 14.11.14: TSVREFINTEN switches it on. DS table 5-32: 0.76
/// V at 30 °C, and it starts in 120 µs.
#[test]
fn the_temperature_sensor_is_a_negative_input() {
    for (base, csr, pin) in [(COMP1, PA1 | 4 << 5, "PA1"), (COMP2, PA5 | 3 << 5, "PA5")] {
        let mut b = chip();
        b.volts(pin, 0.759).put(ADC_CCR, 1 << 23).put(base, csr | EN).wait(960);
        assert!(!b.out(base));
        b.volts(pin, 0.761).wait(3);
        assert!(b.out(base));
        let mut b = chip();
        b.volts(pin, 1.0).put(base, csr | EN);
        assert!(fault(&mut b).contains("which the ADC has off"));
    }
}

/// RM sections 15.4.1 and 15.4.3: OPA1's output is INPSEL 11 of COMP1, and
/// OPA2's 110 of COMP2. With both inputs at a fixed voltage it is 0.2 V or VCC
/// - 0.2 V (DS table 5-31).
#[test]
fn an_operational_amplifier_is_a_positive_input() {
    let cases = [
        (COMP1, 3 << 8, "PB1", 1 << 5, ["PA9", "PA10"]),
        (COMP2, 6 << 8, "PB7", 1 << 6, ["PB3", "PA15"]),
    ];
    for (base, csr, against, enable, [plus, minus]) in cases {
        let mut b = chip();
        b.put(OPA_CR, enable);
        b.volts(against, 1.5).volts(plus, 1.1).volts(minus, 1.0).wait(200);
        b.put(base, csr | EN).wait(START);
        assert!(b.out(base), "3 V against 1.5 V");
        b.volts(plus, 0.9).wait(20);
        assert!(!b.out(base), "0.2 V against 1.5 V");
    }
}

/// RM section 15.4.1, WINMODE: "COMP2_INP signal of COMP2", and the reverse in
/// section 15.4.3. "The WINMODE mode of both COMPs cannot be enabled
/// simultaneously."
#[test]
fn a_window_comparator_compares_one_pin_with_two_thresholds() {
    // COMP2's INPSEL 101 is PF3, and COMP1's 10 PA1.
    for (first, second, pin) in [(WINMODE, 0, "PF3"), (0, WINMODE, "PA1")] {
        let mut b = chip();
        b.volts("PB1", 2.0).volts("PB7", 1.0).volts("PF3", 0.0).volts("PA1", 0.0);
        b.put(COMP1, PA1 | first | EN).put(COMP2, 5 << 8 | second | EN).wait(START);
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

/// RM sections 15.4.1 and 15.4.3, COMP_OUT: "the output before the polarity
/// selector". What EXTI has is after it.
#[test]
fn comp_out_is_the_output_before_polarity() {
    let mut b = chip();
    b.volts("PA1", 1.0).volts("PB1", 2.0).put(COMP1, PA1 | POLARITY | EN).wait(START);
    assert!(!b.out(COMP1));
    b.or(EXTI + 0x04, 1 << 17).or(EXTI + 0x80, 1 << 17);
    b.volts("PA1", 3.0).wait(4);
    assert!(b.out(COMP1));
    assert_eq!(b.get(EXTI + 0x0C), 1 << 17, "the line fell");
}

/// RM sections 15.4.1 and 15.4.3, PWRMODE: 01 is medium speed, and the others
/// high speed. DS table 5-30, tD: 0.9 µs and 40 ns, typical.
#[test]
fn pwrmode_has_three_values_for_high_speed() {
    for (mode, cycles) in [(0b00, 1), (0b01, 8), (0b10, 1), (0b11, 1)] {
        let mut b = chip();
        b.volts("PA1", 1.0).volts("PB1", 2.0).put(COMP1, PA1 | mode << 18 | EN).wait(START);
        b.volts("PA1", 3.0);
        assert_eq!(b.changes_after(40), Some(cycles), "PWRMODE {mode:#b}");
    }
}

/// RM sections 15.4.1 and 15.4.3. No document gives the hysteresis.
#[test]
fn reserved_inputs_and_the_hysteresis_are_refused() {
    let cases = [
        (COMP1, 1 << 5, "a reserved input of COMPx_CSR's INMSEL"),
        (COMP1, 7 << 5, "a reserved input of COMPx_CSR's INMSEL"),
        (COMP2, 5 << 5, "a reserved input of COMPx_CSR's INMSEL"),
        (COMP2, 7 << 8, "the reserved input 111"),
        (COMP1, HYST, "HYST"),
        (COMP2, HYST, "HYST"),
    ];
    for (base, csr, what) in cases {
        let mut b = chip();
        b.volts("PB8", 1.0).volts("PB6", 1.0).put(base, csr | EN);
        let text = fault(&mut b);
        assert!(text.contains(what), "{what}: {text}");
    }
}

/// RM sections 15.4.1 and 15.4.3, but for COMP_OUT.
#[test]
fn the_registers_have_only_the_bits_of_the_manual() {
    for (base, bits) in [(COMP1, 0x8FFD_8BE1_u32), (COMP2, 0x800D_8FE1)] {
        for bit in (0..32).filter(|&bit| bit != 30) {
            let mut b = chip();
            let accepted = b.mcu.write(base, Size::Word, (1 << bit) & !EN).is_ok();
            assert_eq!(accepted, bits >> bit & 1 != 0 || bit == 0, "bit {bit}");
        }
    }
}

/// RM section 15.3.4: LOCK makes the register read-only until a reset, and by
/// section 15.4.1 not PWRMODE.
#[test]
fn lock_keeps_all_but_pwrmode() {
    let mut b = chip();
    b.put(COMP1, PA1 | LOCK).put(COMP1, 1 << 18);
    assert_eq!(b.get(COMP1) & !COMP_OUT, PA1 | LOCK | 1 << 18);
}

/// RM section 15.3.7: Stop mode with LPR at 01 needs "COMP at Medium speed
/// (PWRMODE = 01). And the COMP1_CSR.VCSEL register cannot be configured to 0
/// (select VREFBUF)".
#[test]
fn stop_mode_on_the_low_power_regulator_needs_medium_speed_and_vcc() {
    let medium = 0b01 << 18;
    let divider = VCDIV_EN | DIVIDER[0];
    let cases = [
        (1, medium, None),
        (1, 0, Some("a comparator in high speed mode")),
        (1, 0b10 << 18, Some("a comparator in high speed mode")),
        (1, medium | divider | VCSEL, None),
        (1, medium | divider, Some("a comparator on a part of VREFBUF")),
        (0, divider, None),
    ];
    for (lpr, csr, refused) in cases {
        let mut b = chip();
        // Sets SLEEPDEEP in the SCR and sleeps: `ldr r0, =0xE000ED10`,
        // `movs r1, #4`, `str r1, [r0]`, `wfi`, `b .`.
        let words =
            [0x2000_1000_u32, 0x0800_0009, 0x2104_4802, 0xBF30_6001, 0xBF00_E7FE, 0xE000_ED10];
        let data = words.iter().flat_map(|word| word.to_le_bytes()).collect();
        b.mcu.load(&[Segment { addr: 0x0800_0000, data }]).unwrap();
        b.or(RCC_APBENR2, 0b111 << 20 | 1).or(RCC_APBENR1, 1 << 28);
        b.put(PA_ANA2EN, 0xFFFF).put(PB_ANA2EN, 0xFFFF);
        // LSION, COMP1SEL and LPR in PWR_CR1.
        b.or(RCC_CSR, 1).or(RCC_CCIPR, 1 << 8).or(0x4000_7000, lpr << 14);
        b.volts("PA1", 1.0).volts("PB1", 2.0).put(ADC_CR, 1 << 5);
        b.wait(0);
        let result = b.mcu.write(COMP1, Size::Word, csr | PA1 | EN);
        result.unwrap();
        let end = b.mcu.now() + Time::from_us(50);
        let result = b.mcu.advance_to(end).map_err(|fault| fault.to_string());
        match refused {
            None => assert!(result.is_ok(), "{csr:#x}: {result:?}"),
            Some(what) => {
                let text = result.unwrap_err();
                assert!(text.contains(what), "{what}: {text}");
            }
        }
    }
}
