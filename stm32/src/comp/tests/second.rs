//! Tests of COMP2 and the window comparator on the STM32U585: RM0456 rev 7
//! chapter 37 and DS13086 rev 10.

use super::*;
use crate::adc::u5::tests::what;
use crate::rcc::u5::tests::of;
use crate::stm32u585;

/// COMP2_CSR.
const SECOND: u32 = COMP + 4;
/// INPSEL and INMSEL for PB6 and PB7, which are COMP2_INP2 and COMP2_INM1.
const PB6: u32 = 0b01 << 8;
const PB7: u32 = 0b0110 << 4;
const APB2ENR: u32 = 0x4602_0CA4;

fn bench() -> Bench {
    let config = Config::new(stm32u585::device()).params(Param::Typical).skip_start_up();
    let mut b = bench_of(of(config));
    // PB3 and PB4 are not in analog mode after a reset.
    b.set(AHB2ENR1, 0b11).put(GPIOB, !0);
    b
}

impl Bench {
    /// What a write is refused with.
    #[track_caller]
    fn refusal(&mut self, address: u32, value: u32) -> &'static str {
        what(self.mcu.write(address, Size::Word, value).unwrap_err())
    }

    /// VALUE of COMP1 and COMP2.
    fn values(&mut self) -> [bool; 2] {
        [COMP, SECOND].map(|csr| self.get(csr) & VALUE != 0)
    }

    /// The outputs of COMP1 and COMP2, whether they are high.
    fn outputs(&self) -> [bool; 2] {
        [COMP1, COMP2].map(|name| {
            let nets = self.mcu.nets();
            nets.level(nets.find(name).unwrap()) == Level::High
        })
    }
}

/// Tables 356 and 357, and DS13086 rev 10 table 27: the pins of COMP2.
#[test]
fn comp2_compares_its_own_pins() {
    for (plus, positive) in [(0, "PB4"), (1, "PB6")] {
        for (minus, negative) in [(6, "PB7"), (7, "PB3")] {
            let mut b = bench();
            for pin in ["PB3", "PB4", "PB6", "PB7"] {
                b.volts(pin, if [positive, negative].contains(&pin) { 1.0 } else { 2.0 });
            }
            b.volts(positive, 0.9);
            b.put(SECOND, plus << 8 | minus << 4 | EN).after(Time::from_us(10));
            assert_eq!(b.values(), [false, false]);
            b.volts(positive, 1.1).after(Time::from_us(1));
            assert_eq!(b.values(), [false, true], "{positive} {negative}");
            assert_eq!(b.outputs(), [false, true]);
            assert_eq!(b.kinds(), []);
        }
    }
}

/// Table 357: INMSEL 0000 to 0011 are parts of VREFINT, 1.215 V typical
/// (DS13086 rev 10 table 38).
#[test]
fn comp2_compares_with_a_part_of_vrefint() {
    for (select, volts) in [(0, 0.303_75), (1, 0.6075), (2, 0.911_25), (3, 1.215)] {
        let mut b = bench();
        b.volts("PB6", volts - 0.002).put(SECOND, PB6 | select << 4 | EN);
        b.after(Time::from_us(221));
        assert!(!b.values()[1], "{select}");
        b.volts("PB6", volts + 0.002).after(Time::from_us(1));
        assert!(b.values()[1], "{select}");
    }
}

/// Section 37.4.8: one scaler gives both comparators their parts of VREFINT. It
/// runs already as the second starts.
#[test]
fn the_comparators_share_the_scaler() {
    let mut b = bench();
    b.volts("PB2", 1.5).on(PB2 | VREFINT);
    b.volts("PB6", 1.5).put(SECOND, PB6 | VREFINT | EN).after(Time::from_us(6));
    assert_eq!(b.values(), [true, true]);
    assert_eq!(b.kinds(), []);
}

/// Table 359: BLANKSEL bit 0 is TIM3's OC4, bit 1 TIM8's OC5 and bit 2 TIM15's
/// OC1. The others are reserved.
#[test]
fn a_timers_output_blanks_comp2() {
    // The timer, its enable in RCC, and the registers and bits of the channel.
    for (bit, name, base, enable, [mode, ccr, ccer], has_moe) in [
        (0, "TIM3_CH4", 0x4000_0400, (0x4602_0C9C, 1 << 1), [0x1C, 0x40, 1 << 12], false),
        (1, "TIM8_OC5", 0x4001_3400, (APB2ENR, 1 << 13), [0x50, 0x48, 1 << 16], true),
        (2, "TIM15_CH1", 0x4001_4000, (APB2ENR, 1 << 16), [0x18, 0x34, 1 << 0], true),
    ] {
        let mut b = bench();
        b.volts("PB7", 1.0).volts("PB6", 1.5);
        b.put(SECOND, PB6 | PB7 | 1 << (20 + bit) | EN).after(Time::from_us(10));
        assert!(b.values()[1], "{name}: nothing blanks it yet");
        b.set(enable.0, enable.1);
        // PWM mode 1, high for 3 of 8 cycles.
        let shift = if bit == 0 { 12 } else { 4 };
        b.put(base + mode, 0b110 << shift).put(base + ccr, 3).put(base + 0x2C, 7);
        b.put(base + 0x20, ccer);
        if has_moe {
            b.put(base + 0x44, 1 << 15);
        }
        b.put(base, 1).after(Time::from_us(10));
        let changes = |b: &Bench, name| {
            let nets = b.mcu.nets();
            nets.history(nets.find(name).unwrap()).len()
        };
        assert!(changes(&b, name) > 8, "{name}");
        assert!(changes(&b, COMP2) > 8, "{name}");
    }
    let blank = "a reserved blanking source of a comparator's BLANKSEL (COMPx_CSR)";
    for bit in [23, 24] {
        assert_eq!(bench().refusal(SECOND, 1 << bit), blank);
    }
}

/// Section 37.4.4 and figure 319: with WINMODE in COMP2_CSR, one pin is
/// compared with two thresholds, and with WINOUT in COMP1_CSR its output is
/// high while the voltage is between them.
#[test]
fn the_two_make_a_window_comparator() {
    let mut b = bench();
    b.volts("PB1", 1.0).volts("PB7", 2.0).volts("PB2", 0.5);
    b.put(COMP, PINS | WINOUT | EN).put(SECOND, PB7 | WINMODE | EN).after(Time::from_us(10));
    for (volts, values, is_within) in
        [(0.5, [false, false], false), (1.5, [true, false], true), (2.5, [true, true], false)]
    {
        b.volts("PB2", volts).after(Time::from_us(1));
        // Sections 37.7.1 and 37.7.2: VALUE is as it is without WINOUT.
        assert_eq!(b.values(), values, "{volts}");
        assert_eq!(b.outputs(), [is_within, values[1]], "{volts}");
    }
    assert_eq!(b.kinds(), []);
}

/// The same the other way round: WINMODE in COMP1_CSR has the pin that INPSEL
/// of COMP2 selects, and WINOUT in COMP2_CSR both VALUEs.
#[test]
fn comp1_may_have_the_input_of_comp2() {
    let mut b = bench();
    b.volts("PB1", 1.0).volts("PB7", 2.0).volts("PB6", 1.5);
    b.put(COMP, PB1 | WINMODE | EN).put(SECOND, PB6 | PB7 | WINOUT | EN).after(Time::from_us(10));
    assert_eq!(b.values(), [true, false]);
    assert_eq!(b.outputs(), [true, true]);
    b.volts("PB6", 2.5).after(Time::from_us(1));
    assert_eq!(b.outputs(), [true, false]);
}

/// Of which nothing says what comes then.
#[test]
fn winmode_in_both_is_refused() {
    let mut b = bench();
    b.put(COMP, WINMODE);
    let what = "WINMODE of both comparators, each of which then has the input of the other";
    assert_eq!(b.refusal(SECOND, WINMODE), what);
}

/// Section 37.4.3: LOCK is of a comparator's own register.
#[test]
fn each_comparator_is_locked_by_itself() {
    let mut b = bench();
    b.put(SECOND, PB6 | LOCK).put(SECOND, 0).put(COMP, PB2);
    assert_eq!([b.get(COMP), b.get(SECOND)], [PB2, PB6 | LOCK]);
    b.put(COMP, 0);
    assert_eq!(b.get(COMP), 0);
}

/// Table 353: on the STM32U575 and STM32U585, INPSEL of COMP1 has three pins,
/// and 011 and above are reserved. Table 356: 1x is reserved for COMP2.
#[test]
fn the_reserved_inputs_are_refused() {
    let mut b = bench();
    for (pin, select) in [("PC5", 0), ("PB2", 1), ("PA2", 2)] {
        b.volts("PB1", 1.0).volts(pin, 1.5);
        b.put(COMP, select << 8 | PB1 | EN).after(Time::from_us(10));
        assert!(b.values()[0], "{pin}");
    }
    let reserved = "a reserved input of a comparator's INPSEL (COMPx_CSR)";
    let missing = "an input of a comparator that the package has no pin for";
    for (csr, value, what) in [
        (COMP, 3 << 8 | PB1, missing),
        (COMP, 6 << 8 | PB1, reserved),
        (SECOND, 2 << 8 | PB7, reserved),
        (SECOND, 3 << 8 | PB7, reserved),
    ] {
        assert_eq!(b.refusal(csr, value | EN), what, "{value:#x}");
    }
}

/// DS13086 rev 10 table 28: AF12 of PB5 and PB11 is COMP2_OUT.
#[test]
fn the_output_of_comp2_goes_to_its_pins() {
    let mut b = bench();
    b.put(GPIOB + 0x20, 12 << 20).put(GPIOB + 0x24, 12 << 12);
    b.put(GPIOB, !(0b01 << 10 | 0b01 << 22));
    b.volts("PB7", 1.0).volts("PB6", 0.5).put(SECOND, PB6 | PB7 | EN).after(Time::from_us(10));
    for (volts, level) in [(1.5, Level::High), (0.5, Level::Low)] {
        b.volts("PB6", volts).after(Time::from_us(1));
        for pin in ["PB5", "PB11"] {
            assert_eq!(b.mcu.nets().level(b.mcu.pad(pin).unwrap()), level, "{pin}");
        }
    }
}

/// The STM32U545 has no COMP2 (table 353).
#[test]
fn the_registers_of_a_chip_with_one_comparator_end_before_comp2() {
    assert!(super::bench().mcu.read(SECOND, Size::Word).is_err());
    assert_eq!(bench().get(SECOND), 0);
}

/// RM0456 rev 7 table 132: the switches need VDD or the booster with VDDA below
/// 2.4 V. ES0499 rev 12 and ES0553 rev 6 do not have the erratum of ES0587 rev
/// 6 section 2.8.1.
#[test]
fn the_analog_switches_need_a_supply_at_a_low_vdda_only() {
    for device in [stm32u585::device(), crate::stm32u595::device()] {
        for (vdda, cfgr1, is_finding) in
            [(3.3, 0, false), (2.0, 0, true), (2.0, ON_VDD, false), (2.0, BOOSTER, false)]
        {
            let config = Config::new(device).params(Param::Typical).skip_start_up();
            let mut b = bench_of(of(config));
            b.set(AHB2ENR1, 0b11).put(GPIOB, !0);
            b.mcu.sim.allow(FindingKind::SetupTime);
            let others = b.get(SYSCFG_CFGR1) & !ON_VDD;
            b.mcu.volts_set(vdda);
            b.volts("PB4", 1.0).volts("PB7", 0.5).put(SYSCFG_CFGR1, others | cfgr1);
            b.put(SECOND, PB7 | EN).after(Time::from_us(10));
            let found = b.mcu.sim.findings().iter().any(|finding| finding.by.contains("2.4 V"));
            assert_eq!(found, is_finding, "{vdda} V {cfgr1:#x}: {:?}", b.kinds());
        }
    }
}
