//! Tests of the PY32F032's amplifiers against its Reference Manual (Chinese)
//! V0.3 ("RM") chapter 16 and its Datasheet V0.11 ("DS") table 5-31.

use super::*;
use crate::py32f032;

/// RM section 8.7.14: OPA1EN and OPA2EN in RCC_APBENR1.
const CLOCKS: u32 = 0b11 << 23;
const RCC_APBENR2: u32 = 0x4002_1040;
const PA_ANA2EN: u32 = 0x4001_0020;
/// OPAx_OCR of each amplifier, which OPAx_CR follows. RM sections 16.4.1 and
/// 16.4.3.
const OCR: [u32; 2] = [0x30, 0x38];
/// The pins of each: RM figure 16-1.
const AT: [[&str; 3]; 2] = [["PA9", "PA10", "PA8"], ["PB3", "PA15", "PB4"]];
/// Cycles of tSU, 6 µs.
const START: u64 = 48;

fn device_b() -> Config {
    Config::new(Box::leak(Box::new(py32f032::part("PY32F032K28T7-B").unwrap())))
}

/// The bench with the pins of OPA1 in SYSCFG's PA_ANA2EN.
fn chip_of(config: Config) -> Bench {
    let mut b = Bench::with(config, OPA).enable(RCC_APBENR1, CLOCKS).enable(RCC_APBENR2, 1);
    b.mcu.volts_set(VCC);
    b.mcu.write(PA_ANA2EN, Size::Word, 0b11 << 9).unwrap();
    b.at(100);
    b
}

fn chip() -> Bench {
    chip_of(Config::new(py32f032::device()))
}

impl Bench {
    /// Switch amplifier `which` on with OPAx_OCR at `ocr`.
    #[track_caller]
    fn own_enable(&mut self, which: usize, ocr: u32) -> &mut Self {
        self.set(OCR[which], ocr).set(OCR[which] + 4, OWN_EN)
    }
}

/// RM section 16.3, "Standalone", and figure 16-1. DS: VOUT is 0.2 V to VCC -
/// 0.2 V.
#[test]
fn each_amplifier_works_with_feedback_outside_the_chip() {
    for (which, [plus, minus, out]) in AT.into_iter().enumerate() {
        let mut b = chip();
        let ends = [b.net(minus), b.net(out)];
        let source = b.source(plus, 1.0);
        b.resistor("R1", ends, 1_000).own_enable(which, EXTOEN);
        assert_eq!((b.read(OCR[which]), b.read(OCR[which] + 4)), (EXTOEN, OWN_EN));
        assert_eq!((b.read(OCR[1 - which]), b.read(OCR[1 - which] + 4)), (0, 0));
        b.later(START + SETTLED).assert_volts(out, 1.0);
        for (volts, expected) in [(2.5, 2.5), (0.0, 0.2), (3.3, 3.1)] {
            b.turn(source, volts).later(SETTLED).assert_volts(out, expected);
        }
        assert_eq!(b.seen(), []);
    }
}

/// RM sections 16.3 and 16.4.1: in PGA mode the output is 2 to 64 times the
/// positive input. Note 1: 32 and 64 are "in version B alone". Puya's example
/// OPA_PGA: "PA9 inputs 0.5V/1V/1.5V, PA8 can output 1V/2V/3V".
#[test]
fn an_amplifier_has_the_gain_of_pga_gain_inside_the_chip() {
    for (which, [plus, _, out]) in AT.into_iter().enumerate() {
        for select in 0..6 {
            let ocr = select << 8 | VMSEL_PGA | EXTOEN;
            let gain = f64::from(2 << select);
            let mut b = chip_of(device_b());
            let source = b.source(plus, 0.5 / gain);
            b.own_enable(which, ocr).later(START + SETTLED).assert_volts(out, 0.5);
            for (volts, expected) in [(1.0, 1.0), (3.0, 3.0), (0.1, 0.2), (3.2, 3.1)] {
                b.turn(source, volts / gain).later(SETTLED).assert_volts(out, expected);
            }
            assert_eq!(b.seen(), []);
            let mut b = chip();
            b.set(OCR[which], ocr);
            let result = b.mcu.write(OPA + OCR[which] + 4, Size::Word, OWN_EN);
            assert_eq!(result.is_ok(), select < 4, "a gain of {gain} in version A");
        }
    }
    let mut b = chip();
    let source = b.source("PA9", 0.5);
    b.own_enable(0, VMSEL_PGA | EXTOEN).later(START + SETTLED).assert_volts("PA8", 1.0);
    for volts in [1.0, 1.5] {
        b.turn(source, volts).later(SETTLED).assert_volts("PA8", 2.0 * volts);
    }
}

/// A new gain moves the output, and so does the way back to the pins.
#[test]
fn an_amplifier_that_is_on_takes_another_gain() {
    let mut b = chip();
    let ends = [b.net("PA10"), b.net("PA8")];
    b.source("PA9", 0.3);
    b.resistor("R1", ends, 1_000).own_enable(0, VMSEL_PGA | EXTOEN);
    b.later(START + SETTLED).assert_volts("PA8", 0.6);
    b.set(OCR[0], 2 << 8 | VMSEL_PGA | EXTOEN).later(SETTLED).assert_volts("PA8", 2.4);
    b.set(OCR[0], EXTOEN).later(SETTLED).assert_volts("PA8", 0.3);
}

/// RM section 16.3: without EXTOEN the output is inside the chip alone,
/// "high-z" outside. Section 14.4.9: channel 13 of the ADC is OPA1 and 14 OPA2.
#[test]
fn the_adc_converts_the_output_without_extoen() {
    const ADC: u32 = 0x4001_2400;
    for (which, [plus, _, out]) in AT.into_iter().enumerate() {
        let mut b = chip();
        b.source(plus, 0.5);
        b.own_enable(which, 1 << 8 | VMSEL_PGA).later(START + SETTLED);
        assert_eq!(b.volts_of(b.net(out)), None);
        b.or(RCC_APBENR2, 1 << 20);
        let mut put = |offset, value| b.mcu.write(ADC + offset, Size::Word, value).unwrap();
        use crate::adc::f032::reg;
        put(reg::CCR, 0b11 << 16);
        put(reg::SMPR[1], 0b111 << 9 | 0b111 << 12);
        put(reg::SQR[0], (13 + which as u32) << 6);
        put(reg::CR, 1);
        b.later(24).mcu.write(ADC + reg::CR, Size::Word, 1 << 2).unwrap();
        b.later(700);
        let code = b.mcu.read(ADC + reg::DR, Size::Word).unwrap();
        assert_eq!(code, (2.0 / VCC * 4095.0_f64).round() as u32);
        assert_eq!(b.seen(), []);
    }
}

/// RM sections 15.5.1 and 15.5.4: the outputs are inputs of both comparators,
/// on either side.
#[test]
fn the_comparators_have_the_outputs_as_inputs() {
    // The amplifiers as INPSEL and INMSEL of COMP1 and of COMP2, whose field is
    // a bit lower, and a pin for the other side: PA1 and PB1, PA3 and PA2.
    let comparators =
        [(0x200, [3, 4], [2, 7], 2, ["PA1", "PB1"]), (0x210, [4, 5], [7, 8], 1, ["PA3", "PA2"])];
    for (comparator, inpsel, inmsel, field, [plus, minus]) in comparators {
        for which in [0, 1] {
            let mut b = chip();
            b.or(RCC_APBENR2, 0b11 << 21);
            let input = b.source(AT[which][0], 1.0);
            b.source(plus, 1.0);
            b.source(minus, 1.0);
            b.own_enable(which, VMSEL_PGA).later(START + SETTLED);
            let address = 0x4001_0000 + comparator;
            // 2 V of the amplifier against 1 V, and then 0.4 V.
            for (csr, expected) in
                [(inpsel[which] << 5, true), (2 << 5 | inmsel[which] << field, false)]
            {
                b.turn(input, 1.0).later(SETTLED);
                b.mcu.write(address, Size::Word, csr | 1).unwrap();
                b.later(60);
                let out = |b: &mut Bench| b.mcu.read(address, Size::Word).unwrap() >> 30 & 1 != 0;
                assert_eq!(out(&mut b), expected);
                b.turn(input, 0.2).later(SETTLED);
                assert_eq!(out(&mut b), !expected);
                b.mcu.write(address, Size::Word, 0).unwrap();
            }
        }
    }
}

/// DS: tSU is 6 µs at most.
#[test]
fn an_output_is_unknown_until_every_amplifier_would_have_started() {
    let mut b = chip();
    b.source("PA9", 1.0);
    b.own_enable(0, VMSEL_PGA);
    let inside = b.mcu.nets().find("OPA1_VIN").unwrap();
    b.later(START - 1);
    assert_eq!(b.volts_of(inside), None);
    b.later(SETTLED);
    assert!((b.volts_of(inside).unwrap() - 2.0).abs() < 1e-4);
}

/// DS: SR is 8 V/µs. A step of 2 V takes two cycles.
#[test]
fn an_output_moves_at_8_volts_a_microsecond() {
    let mut b = chip();
    let source = b.source("PA9", 0.25);
    b.own_enable(0, VMSEL_PGA | EXTOEN).later(START + SETTLED).turn(source, 1.25);
    b.later(1).assert_volts("PA8", 0.5);
    b.later(1).assert_volts("PA8", 2.5);
}

/// DS: ILOAD is 1 mA, and ILOAD_PGA 0.5 mA.
#[test]
fn an_output_carries_1_ma_and_half_of_that_in_pga_mode() {
    let over = &[FindingKind::Overcurrent][..];
    for (ocr, ohms, expected) in [
        (EXTOEN, 2_100, &[][..]),
        (EXTOEN, 1_900, over),
        (VMSEL_PGA | EXTOEN, 4_100, &[]),
        (VMSEL_PGA | EXTOEN, 3_900, over),
    ] {
        let mut b = chip();
        b.mcu.sim.allow(FindingKind::Overcurrent);
        let (follow, load) = ([b.net("PA10"), b.net("PA8")], [b.net("PA8"), b.mcu.rails.gnd]);
        b.source("PA9", if ocr == EXTOEN { 2.0 } else { 1.0 });
        b.resistor("R1", follow, 1_000).resistor("R2", load, ohms);
        b.own_enable(0, ocr).later(START + SETTLED);
        // The resistors of the PGA mode do not see what the output's impedance
        // drops.
        let volts = b.volts_of(b.net("PA8")).unwrap();
        assert!((volts - 2.0).abs() < 1e-3, "{volts} V with {ohms} ohms");
        assert_eq!(b.seen(), expected, "{ohms} ohms");
    }
}

/// RM section 16.1: the pins have to be in analog mode, and PA9 and PA10 need
/// their bits in SYSCFG's P*_ANA2EN.
#[test]
fn the_pins_need_analog_mode_and_their_bits_in_syscfg() {
    for (ocr, ana2en, is_fine) in [
        (EXTOEN, 0b11 << 9, true),
        (EXTOEN, 1 << 9, false),
        (EXTOEN, 1 << 10, false),
        (VMSEL_PGA | EXTOEN, 1 << 9, true),
        (VMSEL_PGA | EXTOEN, 1 << 10, false),
    ] {
        let mut b = chip();
        b.source("PA9", 1.0);
        b.source("PA10", 1.0);
        b.mcu.write(PA_ANA2EN, Size::Word, ana2en).unwrap();
        b.own_enable(0, ocr);
        if is_fine {
            b.later(100);
        } else {
            assert!(b.stops(10).contains("PA_ANA2EN"));
        }
    }
    let mut b = chip();
    b.source("PB3", 1.0);
    b.or(0x4002_1034, 1 << 1); // GPIOBEN in RCC_IOPENR
    let moder = b.mcu.read(0x5000_0400, Size::Word).unwrap();
    b.mcu.write(0x5000_0400, Size::Word, moder & !(0b11 << 6)).unwrap();
    b.own_enable(1, VMSEL_PGA);
    assert!(b.stops(10).contains("not in analog mode"));
}

/// DS: VCC is 2.5 V at least.
#[test]
fn an_amplifier_below_2_5_v_is_refused() {
    let mut b = chip();
    b.source("PA9", 1.0);
    b.mcu.volts_set(2.4);
    b.own_enable(0, VMSEL_PGA);
    assert!(b.stops(100).contains("VCC below 2.5 V"));
}

/// RM sections 16.4.1 to 16.4.4: the reserved bits and values, and VBIAS in
/// OPA1 alone. The differential mode, VBSEL with 1000 to 1101 of PGA_GAIN, has
/// no formula.
#[test]
fn what_the_manual_leaves_out_is_refused() {
    for which in [0, 1] {
        let mut b = chip();
        let vbias = b.mcu.write(OPA + OCR[which], Size::Word, VBIAS);
        assert_eq!(vbias.is_ok(), which == 0);
        for bit in [1, 2, 12, 31] {
            assert!(b.refused(OCR[which], 1 << bit).contains("a reserved bit of OPAx_OCR"));
        }
        assert!(b.refused(OCR[which] + 4, 1 << 4).contains("a reserved bit of OPAx_CR"));
        for (ocr, what) in [
            (8 << 8 | VMSEL_PGA | VBSEL, "differential mode"),
            (8 << 8 | VMSEL_PGA, "differential mode"),
            (6 << 8 | VMSEL_PGA, "differential mode"),
            (VBSEL, "differential mode"),
            (0b10 << 5, "OPA_VMSEL"),
            (0b11 << 5, "OPA_VMSEL"),
        ] {
            let mut b = chip();
            b.set(OCR[which], ocr);
            assert!(b.refused(OCR[which] + 4, OWN_EN).contains(what), "{ocr:#x}");
            // Nor does one that is on go there.
            b.set(OCR[which], 0).set(OCR[which] + 4, OWN_EN);
            assert!(b.refused(OCR[which], ocr).contains(what), "{ocr:#x}");
        }
    }
}

/// RM sections 8.7.11 and 8.7.14: each amplifier has its reset and its clock.
#[test]
fn rcc_gates_and_resets_each_amplifier_alone() {
    let mut b = chip();
    b.source("PA9", 1.0);
    b.own_enable(0, VMSEL_PGA).later(100);
    b.mcu.write(RCC_APBENR1, Size::Word, 1 << 23).unwrap();
    assert!(b.unreadable(OCR[1]).contains("clock disabled"));
    let off = b.mcu.write(RCC_APBENR1, Size::Word, 1 << 24);
    assert!(off.unwrap_err().to_string().contains("stopping the clock"));
    b.mcu.write(RCC_APBENR1, Size::Word, CLOCKS).unwrap();
    b.set(OCR[1], EXTOEN);
    b.mcu.write(RCC_APBRSTR1, Size::Word, 1 << 23).unwrap();
    b.mcu.write(RCC_APBRSTR1, Size::Word, 0).unwrap();
    assert_eq!((b.read(OCR[0]), b.read(OCR[0] + 4), b.read(OCR[1])), (0, 0, EXTOEN));
}
