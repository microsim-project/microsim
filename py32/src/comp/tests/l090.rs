//! Tests of the PY32L090's comparators against its Reference Manual (Chinese)
//! V0.2 ("RM") and its Datasheet V1.4 ("DS"), for what differs from the
//! PY32F032's.
//!
//! The chip is on 3.2 V. PCLK runs at 8 MHz, so a cycle is 125 ns.

use microsim_core::sim::net::Element;
use microsim_core::units::Resistance;

use super::f040::{START, VCC, fault};
use super::*;
use crate::pwr::l090::testing::{Asleep, EXTI, RCC_BDCR, bench as asleep};
use crate::timer::tests::f040::alternate;
use crate::vrefbuf::L090_VOLTAGES;
use crate::{dac, py32l090};

const ADC_CCR: u32 = 0x4001_2708;
const VREFBUF_CR: u32 = 0x4001_0800;
const DAC: u32 = 0x4000_7400;
const OPA: u32 = 0x4001_0300;
const COMP_CCSR: u32 = COMP1 + reg::CCSR;
/// SYSCFG_PA_ANA2EN to SYSCFG_PD_ANA2EN with every input's bit, RM section
/// 8.1: those of the comparators and of the amplifier.
const ANA2EN: [(u32, u32); 4] = [
    (0x4001_0040, 1 << 1 | 1 << 13),
    (0x4001_0044, 0b11 << 14),
    (0x4001_0048, 1 << 15 | 0b11_1001 | 0b110),
    (0x4001_004C, 0b11 | 0b1_1100),
];
/// The pins by INPSEL and INMSEL, each with its field: RM sections 14.5.1 and
/// 14.5.4.
const PLUS: [[(u32, &str); 3]; 2] =
    [[(2, "PC15"), (3, "PD0"), (4, "PD1")], [(2, "PB14"), (3, "PC3"), (4, "PC4")]];
const MINUS: [[(u32, &str); 3]; 2] =
    [[(0, "PC5"), (1, "PA1"), (7, "PA13")], [(0, "PA13"), (1, "PB15"), (7, "PC0")]];
/// INPSEL of the amplifier and of the DAC.
const AMPLIFIER: [u32; 2] = [0, 1 << 5];
const DAC_PLUS: [u32; 2] = [1 << 5, 0];
/// INPSEL of PC15 and PB14, and INMSEL of PA1 and PB15.
const PIN: u32 = 2 << 5;
const OTHER: u32 = 1 << 2;
const PINS: [(u32, &str, &str); 2] = [(COMP1, "PC15", "PA1"), (COMP2, "PB14", "PB15")];
const DAC_MINUS: u32 = 2 << 2;
const DIVIDER: u32 = 3 << 2;
const SENSOR: u32 = 4 << 2;
const VREFINT: u32 = 5 << 2;
const VREFBUF: u32 = 6 << 2;
/// The cycles of tstart_VREFBUF, 450 µs by DS table 5-44.
const VREFBUF_START: u64 = 3600;

/// The bench of an LQFP64 with the clocks of SYSCFG, TIM1, TIM15, the ADC, the
/// comparators and VREFBUF on, and every input connected.
fn chip() -> Bench {
    let config = Config::new(py32l090::device()).temperature(30.0);
    let clocks = 1 << 26 | 0b111 << 20 | 1 << 16 | 1 << 11 | 1;
    let mut chip = Chip::with(config, COMP1).enable(RCC_APBENR2, clocks);
    chip.mcu.volts_set(VCC);
    chip.mcu.sim.allow(FindingKind::LoadCapacitor);
    chip.or(0x4002_1034, 0xF);
    chip.at(100);
    let mut b = Bench { chip, sources: BTreeMap::new() };
    for (address, bits) in ANA2EN {
        b.put(address, bits);
    }
    // PA13 is SWDIO after reset.
    let moder = b.get(0x5000_0000);
    b.put(0x5000_0000, moder | 0b11 << 26);
    b
}

/// Whether the signal `name` is high.
fn is_high(b: &Bench, name: &str) -> bool {
    b.mcu.nets().level(b.mcu.nets().find(name).unwrap()) == Level::High
}

/// RM sections 14.5.1 and 14.5.4, INPSEL and INMSEL. Section 14.1: a pin needs
/// its bit in SYSCFG.P*_ANA2EN and analog mode.
#[test]
fn each_comparator_compares_the_pins_that_its_register_selects() {
    for (which, base) in [COMP1, COMP2].into_iter().enumerate() {
        for (inpsel, high) in PLUS[which] {
            for (inmsel, low) in MINUS[which] {
                let csr = inpsel << 5 | inmsel << 2 | EN;
                let mut b = chip();
                b.volts(high, 1.0).volts(low, 1.5).put(base, csr).wait(START);
                assert!(!b.out(base), "{high} below {low}");
                b.volts(high, 2.0).wait(3);
                assert!(b.out(base), "{high} above {low}");
                b.volts(low, 2.5).wait(3);
                assert!(!b.out(base), "{high} below {low} again");
                assert_eq!(b.kinds(), []);
            }
        }
        for (pin, csr) in PLUS[which]
            .map(|(inpsel, pin)| (pin, inpsel << 5 | OTHER))
            .into_iter()
            .chain(MINUS[which].map(|(inmsel, pin)| (pin, PIN | inmsel << 2)))
        {
            let port = usize::from(pin.as_bytes()[1] - b'A');
            let number: u32 = pin[2..].parse().unwrap();
            let (address, bits) = ANA2EN[port];
            let mut b = chip();
            b.put(address, bits & !(1 << number)).put(base, csr | EN);
            assert!(fault(&mut b).contains("Px_ANA2EN is clear"), "{pin}");
            let mut b = chip();
            let moder = 0x5000_0000 + 0x400 * port as u32;
            let modes = b.get(moder) & !(0b11 << (2 * number));
            b.put(moder, modes).put(base, csr | EN);
            assert!(fault(&mut b).contains("not in analog mode"), "{pin}");
        }
    }
}

/// RM sections 14.5.1 and 14.5.4: the amplifier is a positive input of each
/// comparator, and the DAC an input on either side.
#[test]
fn the_amplifier_and_the_dac_are_inputs_of_both() {
    for (which, (base, plus, minus)) in PINS.into_iter().enumerate() {
        let mut b = chip();
        b.or(0x4002_103C, 1 << 23); // OPAEN in RCC_APBENR1
        let ends = [b.mcu.pad("PD2").unwrap(), b.mcu.pad("PD4").unwrap()];
        let mut wire = b.mcu.sim.component_build("R1", None);
        wire.element_add(Element::Resistor { ends, resistance: Resistance::from_ohms(1_000) });
        b.volts("PD3", 1.0).volts(minus, 1.5);
        b.put(OPA + 0x30, 1).put(OPA + 0x34, 1 << 5).wait(4 * START);
        b.put(base, AMPLIFIER[which] | OTHER | EN).wait(START);
        assert!(!b.out(base));
        b.volts("PD3", 2.0).wait(40);
        assert!(b.out(base));

        let mut b = chip();
        b.or(0x4002_103C, 1 << 29); // DACEN in RCC_APBENR1
        let (vrefp, gnd) = (b.mcu.nets().find("VREFP").unwrap(), b.mcu.rails.gnd);
        b.mcu.sim.source_add(vrefp, gnd, VCC);
        // Half of VREFP, without the buffer, inside the chip alone.
        b.put(DAC + 0x04, 1 << 2).put(DAC + 0x08, 2048).put(DAC, dac::BOFF | 1).wait(4 * START);
        for (csr, pin, high_above) in
            [(DAC_PLUS[which] | OTHER, minus, false), (PIN | DAC_MINUS, plus, true)]
        {
            b.volts(pin, 1.5).put(base, csr | EN).wait(START);
            assert_eq!(b.out(base), !high_above, "{csr:#x}");
            b.volts(pin, 1.7).wait(3);
            assert_eq!(b.out(base), high_above, "{csr:#x}");
            b.put(base, 0);
        }
    }
}

/// RM section 14.5.3: VCDIV has 1 to 64 parts in 64 of VCC with SSEL set, and
/// of VREFBUF without it, for both comparators. Section 34.2.1: VREFBUF is
/// 1.024 V, 1.5 V, 2.048 V, 2.5 V or 0.6 V.
#[test]
fn vrefcmp_is_a_part_of_vcc_or_of_vrefbuf() {
    let volts = [1.024, 1.5, 2.048, 2.5, 0.6];
    assert_eq!(volts.len(), L090_VOLTAGES.len());
    let buffered = (0..).zip(volts).map(|(select, full)| (0, select, full));
    for (ssel, select, full) in buffered.chain([(SSEL, 0, VCC)]) {
        for (base, pin, _) in PINS {
            let volts = full / 2.0;
            let mut b = chip();
            b.put(VREFBUF_CR, 1 << 3 | select).volts(pin, volts - 0.001);
            b.put(COMP_CCSR, VREFCMP_EN | ssel | 31 << 1).put(base, PIN | DIVIDER | EN);
            b.wait(VREFBUF_START);
            assert!(!b.out(base), "below {volts} V");
            b.volts(pin, volts + 0.001).wait(3);
            assert!(b.out(base), "above {volts} V");
            assert!(b.mcu.read(COMP2 + reg::CCSR, Size::Word).is_err());
        }
    }
}

/// RM sections 14.5.1 and 14.5.4: the temperature sensor needs TS_EN in
/// ADC_CCR, VREFINT VREFINT_EN and VREFBUF VREFBUF_EN. DS tables 5-43 to 5-45:
/// 0.76 V at 30 °C, 1.2 V and 2.5 V.
#[test]
fn the_references_are_negative_inputs_once_they_are_on() {
    for (inmsel, register, enable, volts, what) in [
        (SENSOR, ADC_CCR, 1 << 23, 0.76, "the temperature sensor, which the ADC has off"),
        (VREFINT, ADC_CCR, 1 << 22, 1.2, "with VREFINT_EN in ADC_CCR clear"),
        (VREFBUF, VREFBUF_CR, 1 << 3 | 3, 2.5, "with VREFBUF_EN in VREFBUF_CR clear"),
    ] {
        for (base, pin, _) in PINS {
            let mut b = chip();
            b.volts(pin, volts - 0.001).put(register, enable);
            b.put(base, PIN | inmsel | EN).wait(VREFBUF_START);
            assert!(!b.out(base), "below {volts} V");
            b.volts(pin, volts + 0.001).wait(3);
            assert!(b.out(base), "above {volts} V");
            let mut b = chip();
            b.volts(pin, 1.0).put(base, PIN | inmsel | EN);
            assert!(fault(&mut b).contains(what), "{what}");
        }
    }
}

/// RM section 14.3.6: with WINMODE in COMP2 its positive input is COMP1's, and
/// the reverse.
#[test]
fn a_window_comparator_compares_one_pin_with_two_thresholds() {
    for (first, second, pin) in [(WINMODE, 0, "PC4"), (0, WINMODE, "PC15")] {
        let mut b = chip();
        b.volts("PA1", 2.0).volts("PB15", 1.0).volts("PC4", 0.0).volts("PC15", 0.0);
        b.put(COMP1, PIN | OTHER | first | EN).put(COMP2, 4 << 5 | OTHER | second | EN);
        b.wait(START);
        for (volts, expected) in [(0.5, (false, false)), (1.5, (false, true)), (2.5, (true, true))]
        {
            b.volts(pin, volts).wait(3);
            assert_eq!((b.out(COMP1), b.out(COMP2)), expected, "{pin} at {volts} V");
        }
    }
}

/// DS table 5-41, tD: 50 ns in high speed mode and 1.5 µs in medium speed mode,
/// typical. Vhys: 20 mV.
#[test]
fn an_output_follows_after_the_delay_of_its_mode_and_with_hysteresis() {
    for (mode, cycles) in [(0, 1), (1 << 18, 12)] {
        let mut b = chip();
        b.volts("PC15", 1.0).volts("PA1", 2.0).put(COMP1, PIN | OTHER | mode | EN);
        b.wait(3 * START).volts("PC15", 3.0);
        assert_eq!(b.changes_after(40), Some(cycles));
    }
    for (base, plus, minus) in PINS {
        for (hyst, moved) in [(HYST, true), (0, false)] {
            let mut b = chip();
            b.volts(plus, 0.5).volts(minus, 1.0).put(base, PIN | OTHER | hyst | EN).wait(START);
            for (volts, high) in [(1.009, !moved), (1.011, true), (0.991, moved), (0.989, false)] {
                b.volts(plus, volts).wait(3);
                assert_eq!(b.out(base), high, "{volts} V, HYST {moved}");
            }
        }
    }
}

/// RM sections 14.5.1 and 14.5.4, BLANKSEL: TIM1_OC4, TIM2_OC3, TIM3_OC3,
/// TIM15_OC2 and PWM_OC3. Section 14.3.4: the output is ANDed with the reverse
/// of the blanking signal.
#[test]
fn a_timers_output_blanks_the_comparator_for_the_timers() {
    // The compare mode's and the output's register, and TIMx_CCRx.
    for (blanksel, signal, timer, mode, ccer, ccr) in [
        (1, "TIM1_CH4", 0x4001_2C00, (0x1C, 0b110 << 12), 1 << 12, 0x40),
        (2, "TIM2_CH3", 0x4000_0000, (0x1C, 0b110 << 4), 1 << 8, 0x3C),
        (3, "TIM3_CH3", 0x4000_0400, (0x1C, 0b110 << 4), 1 << 8, 0x3C),
        (4, "TIM15_CH2", 0x4001_4000, (0x18, 0b110 << 12), 1 << 4, 0x38),
        (5, "PWM_CH3", 0x4001_4C00, (0x18, 0b10 << 4), 1 << 8, 0x3C),
    ] {
        for (base, plus, minus) in PINS {
            let mut b = chip();
            b.or(0x4002_103C, 1 << 6 | 0b11); // PWM, TIM2 and TIM3 in RCC_APBENR1
            b.put(timer + 0x2C, 9).put(timer + ccr, 5).put(timer + mode.0, mode.1);
            b.put(timer + 0x20, ccer);
            if ![2, 3].contains(&blanksel) {
                b.put(timer + 0x44, 1 << 15); // MOE
            }
            b.volts(plus, 3.0).volts(minus, 2.0);
            b.put(base, PIN | OTHER | blanksel << 12 | EN).wait(START).put(timer, 1);
            let which = usize::from(base == COMP2);
            let mut seen = [0, 0];
            for _ in 0..40 {
                b.wait(1);
                let blank = is_high(&b, signal);
                seen[usize::from(blank)] += 1;
                assert!(b.out(base) && is_high(&b, interrupt_of(which)));
                assert_eq!(is_high(&b, timer_input_of(which)), !blank, "{signal}");
            }
            assert!(seen.iter().all(|&cycles| cycles >= 15), "{signal}: {seen:?}");
        }
    }
    let mut b = chip();
    for blanksel in [6, 7] {
        assert!(b.refused(reg::CSR, blanksel << 12).contains("BLANKSEL"));
    }
}

/// RM section 14.4: the outputs are EXTI's lines 17 and 18. DS tables 3-3 to
/// 3-6: PB9 as AF9 and PD12 as AF12 are COMP1_OUT, and PA0 as AF12 and PA14 as
/// AF9 COMP2_OUT. RM section 10.1.3 has the interrupt at 12.
#[test]
fn each_output_goes_to_exti_and_to_its_pins() {
    for (which, pad, af) in [(0, "PB9", 9), (0, "PD12", 12), (1, "PA0", 12), (1, "PA14", 9)] {
        let (base, plus, minus) = PINS[which];
        let line = 17 + which;
        let mut b = chip();
        alternate(&mut b, pad, af);
        b.volts(plus, 1.0).volts(minus, 2.0).put(base, PIN | OTHER | EN).wait(START);
        b.or(EXTI, 1 << line).or(EXTI + 0x18, 1 << line);
        let level = |b: &Bench| b.mcu.nets().level(b.mcu.pad(pad).unwrap());
        assert_eq!((level(&b), b.get(EXTI + 0x0C)), (Level::Low, 0), "{pad}");
        b.volts(plus, 3.0).wait(4);
        assert_eq!((level(&b), b.get(EXTI + 0x0C)), (Level::High, 1 << line), "{pad}");
        assert!(b.requests(12));
    }
}

/// RM sections 14.5.1 to 14.5.5.
#[test]
fn the_registers_have_only_the_bits_of_the_manual() {
    let mut b = chip();
    let bits = 0xFC | WINMODE | 5 << 12 | POLARITY | HYST | 1 << 18 | INT_OUT_SEL;
    for base in [COMP1, COMP2] {
        b.put(base, bits);
        assert_eq!(b.get(base) & !COMP_OUT, bits);
        for bit in (0..32).map(|bit| 1 << bit) {
            if (bits | BLANKSEL | EN | COMP_OUT | LOCK) & bit == 0 {
                assert!(b.mcu.write(base, Size::Word, bit).is_err(), "{bit:#x}");
            }
        }
        b.put(base, 0);
    }
    for inpsel in 5..8 {
        for base in [COMP1, COMP2] {
            let mut b = chip();
            b.put(base, inpsel << 5 | EN);
            assert!(fault(&mut b).contains("a reserved input of COMPx_CSR's INPSEL"));
        }
    }
}

/// RM section 14.3.5: LOCK makes the whole register read-only. Section 14.5.4
/// has that PWRMODE of COMP2 "is not controlled by the LOCK function", which
/// section 14.5.1 does not say of COMP1's.
#[test]
fn lock_leaves_only_pwrmode_of_comp2_writable() {
    for (base, kept) in [(COMP1, 0), (COMP2, 1 << 18)] {
        let mut b = chip();
        b.put(base, PIN | LOCK).put(base, 1 << 18 | EN);
        assert_eq!(b.get(base), PIN | LOCK | kept);
        b.put(base, 0);
        assert_eq!(b.get(base), PIN | LOCK);
        b.system_reset();
        b.or(RCC_APBENR2, 0b11 << 21);
        assert_eq!(b.get(base), 0);
    }
}

/// A comparator of a chip in deep sleep, clocked by the LSI, with an input at
/// 1 V against 2 V and its line of EXTI enabled.
fn watching(which: usize) -> (Asleep, SourceId) {
    let (base, plus, minus) = PINS[which];
    let mut b = asleep();
    b.modify(RCC_APBENR2, 0, 1 | 0b11 << 21).cr1(0, 1 << 8);
    b.modify(RCC_BDCR, 0, 1 << 26).after(Time::from_ms(1)).modify(RCC_CCIPR, 0, 0b11 << 8);
    for (address, bits) in ANA2EN {
        b.set(address, bits);
    }
    let gnd = b.mcu.rails.gnd;
    let mut source = |pad, volts| {
        let net = b.mcu.pad(pad).unwrap();
        b.mcu.sim.source_add(net, gnd, volts)
    };
    let input = source(plus, 1.0);
    // PA1 is an input of the bench's own.
    let minus = if minus == "PA1" { (0, "PC5") } else { (1, minus) };
    source(minus.1, 2.0);
    b.set(base, PIN | minus.0 << 2 | EN).after(Time::from_us(100));
    let line = 1 << (17 + which);
    b.modify(EXTI, 0, line).modify(EXTI + 0x18, 0, line).set(EXTI + 0x0C, line);
    (b, input)
}

/// RM section 14.3.8: the comparators work in every Stop mode, and their
/// interrupts wake the chip. Section 14.3.3: with the LSI or the LSE as the
/// clock, not PCLK.
#[test]
fn both_comparators_wake_the_chip_from_every_stop_mode() {
    for which in [0, 1] {
        for mode in 1..=4 {
            let (mut b, input) = watching(which);
            b.cr1(0, 1 << 8 | mode).sleep().after(Time::from_ms(1));
            assert_eq!(b.level("PB5"), Level::Low, "Stop {}", mode - 1);
            let now = b.mcu.now();
            b.mcu.nets_mut().source_set(input, 3.0, now);
            b.after(Time::from_us(300));
            assert_eq!(b.level("PB5"), Level::High, "Stop {}", mode - 1);
        }
    }
    let (mut b, _) = watching(0);
    b.set(COMP1, 0).modify(RCC_CCIPR, 0b11 << 8, 0).set(COMP1, PIN | EN).cr1(0, 1);
    assert!(b.refused().contains("PCLK, which stops"));
}
