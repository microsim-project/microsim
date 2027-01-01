//! Tests of the PY32L090's amplifier against its Reference Manual (Chinese)
//! V0.2 ("RM") chapter 15 and its Datasheet V1.4 ("DS") table 5-42. What it
//! shares with the other chips' is tested there.

use super::*;
use crate::py32l090;

/// RM section 6.4.11: OPAEN in RCC_APBENR1.
const CLOCK: u32 = 1 << 23;
const OCR: u32 = reg::CR0;
const CR: u32 = reg::CR0 + reg::OWN_CR;
const PC_ANA2EN: u32 = 0x4001_0048;
const PD_ANA2EN: u32 = 0x4001_004C;
/// The pins by VINPSEL, VINMSEL and EXTOSEL: RM sections 15.3.1 and 15.3.2.
const PLUS: [&str; 2] = ["PD3", "PC2"];
const MINUS: [&str; 2] = ["PD2", "PC1"];
const OUT: [&str; 4] = ["PD4", "PD1", "PC8", "PC9"];

/// The bench of an LQFP64 with every pin of the amplifier in SYSCFG's
/// Px_ANA2EN.
fn chip() -> Bench {
    let mut b = Bench::with(Config::new(py32l090::device()), OPA).enable(RCC_APBENR1, CLOCK);
    b.or(RCC_APBENR2, 1);
    b.mcu.volts_set(VCC);
    b.poke(PC_ANA2EN, 0b11 << 8 | 0b11 << 1).poke(PD_ANA2EN, 0b1_1110);
    b.at(100);
    b
}

/// The values of OPA_OCR and OPA_CR that switch it on, on the pins `plus`,
/// `minus` and `out`.
fn settings(plus: usize, minus: usize, out: usize) -> (u32, u32) {
    ((out as u32) << 1 | EXTOEN, OWN_EN | (minus as u32) << 2 | plus as u32)
}

impl Bench {
    #[track_caller]
    fn poke(&mut self, address: u32, value: u32) -> &mut Self {
        self.mcu.write(address, Size::Word, value).unwrap();
        self
    }

    #[track_caller]
    fn switched_on(&mut self, (ocr, cr): (u32, u32)) -> &mut Self {
        self.set(OCR, ocr).set(CR, cr)
    }

    /// The voltage of the output inside the chip.
    fn inside(&self) -> Option<f64> {
        self.volts_of(self.mcu.nets().find("OPA1_VIN").unwrap())
    }
}

/// RM sections 15.3.1 and 15.3.2. DS: VOUT is 0.2 V to VCC - 0.2 V.
#[test]
fn it_works_on_every_pin_that_its_registers_select() {
    for (plus, high) in PLUS.into_iter().enumerate() {
        for (minus, low) in MINUS.into_iter().enumerate() {
            for (out, pin) in OUT.into_iter().enumerate() {
                let mut b = chip();
                let ends = [b.net(low), b.net(pin)];
                let source = b.source(high, 1.0);
                let (ocr, cr) = settings(plus, minus, out);
                b.resistor("R1", ends, 1_000).switched_on((ocr, cr));
                assert_eq!((b.read(OCR), b.read(CR)), (ocr, cr));
                b.later(START + SETTLED).assert_volts(pin, 1.0);
                for (volts, expected) in [(2.5, 2.5), (0.0, 0.2), (3.3, 3.1)] {
                    b.turn(source, volts).later(SETTLED).assert_volts(pin, expected);
                }
                for other in OUT.into_iter().filter(|&other| other != pin) {
                    assert_eq!(b.volts_of(b.net(other)), None, "{other}");
                }
                assert_eq!(b.seen(), []);
            }
        }
    }
}

/// The same with an amplifier that is on.
#[test]
fn it_moves_to_other_pins_while_it_is_on() {
    let mut b = chip();
    let feedback = [[b.net("PD2"), b.net("PD4")], [b.net("PC1"), b.net("PC8")]];
    b.source("PD3", 1.0);
    b.source("PC2", 2.0);
    b.resistor("R1", feedback[0], 1_000).resistor("R2", feedback[1], 1_000);
    b.switched_on(settings(0, 0, 0)).later(START + SETTLED).assert_volts("PD4", 1.0);
    b.set(CR, settings(1, 0, 0).1).later(SETTLED).assert_volts("PD4", 2.0);
    b.set(CR, settings(1, 1, 0).1).set(OCR, settings(1, 1, 2).0);
    b.later(SETTLED).assert_volts("PC8", 2.0);
    assert_eq!(b.volts_of(b.net("PD4")), None);
    // A reset lets go of a pin that is not the first.
    b.poke(RCC_APBRSTR1, CLOCK).poke(RCC_APBRSTR1, 0);
    assert_eq!((b.read(OCR), b.read(CR), b.volts_of(b.net("PC8"))), (0, 0, None));
}

/// RM section 15.3.1, OPA_EXTOEN: at 0 the output is neither inside nor
/// outside, and at 1 it is both.
#[test]
fn without_extoen_the_output_is_not_inside_the_chip_either() {
    let mut b = chip();
    let ends = [b.net("PD2"), b.net("PD4")];
    b.source("PD3", 1.0);
    b.resistor("R1", ends, 1_000).switched_on((0, OWN_EN)).later(START + SETTLED);
    assert_eq!((b.inside(), b.volts_of(b.net("PD4"))), (None, None));
    b.set(OCR, EXTOEN).later(SETTLED).assert_volts("PD4", 1.0);
    assert!((b.inside().unwrap() - 1.0).abs() < 1e-4);
    b.set(OCR, 0);
    assert_eq!((b.inside(), b.volts_of(b.net("PD4"))), (None, None));
}

/// RM section 12.5.9: channel 31 of the ADC is the output.
#[test]
fn the_adc_converts_the_output() {
    use crate::adc::f032::reg;
    const ADC: u32 = 0x4001_2400;
    let mut b = chip();
    let (vrefp, gnd) = (b.mcu.nets().find("VREFP").unwrap(), b.mcu.rails.gnd);
    b.mcu.sim.source_add(vrefp, gnd, VCC);
    let ends = [b.net("PD2"), b.net("PD4")];
    b.source("PD3", 1.0);
    b.resistor("R1", ends, 1_000).switched_on(settings(0, 0, 0)).later(START + SETTLED);
    b.or(RCC_APBENR2, 1 << 20);
    b.poke(ADC + reg::CCR, 0b11 << 16).poke(ADC + reg::SMPR[3], 0b110 << 3);
    b.poke(ADC + reg::SQR[0], 31 << 6).poke(ADC + reg::CR, 1);
    b.later(24).poke(ADC + reg::CR, 1 << 2).later(700);
    let code = b.mcu.read(ADC + reg::DR, Size::Word).unwrap();
    assert_eq!(code, (1.0 / VCC * 4095.0_f64).round() as u32);
    assert_eq!(b.seen(), []);
}

/// DS: tstart is 20 µs at most, SR 8 V/µs and ILOAD 1 mA.
#[test]
fn it_starts_moves_and_carries_what_the_datasheet_says() {
    let mut b = chip();
    let ends = [b.net("PD2"), b.net("PD4")];
    let source = b.source("PD3", 0.5);
    b.resistor("R1", ends, 1_000).switched_on(settings(0, 0, 0)).later(START - 1);
    assert_eq!(b.inside(), None);
    b.later(SETTLED).assert_volts("PD4", 0.5);
    b.turn(source, 2.5).later(1).assert_volts("PD4", 0.5);
    b.later(1).assert_volts("PD4", 2.5);
    for (ohms, expected) in [(2_100, &[][..]), (1_900, &[FindingKind::Overcurrent][..])] {
        let mut b = chip();
        b.mcu.sim.allow(FindingKind::Overcurrent);
        let (follow, load) = ([b.net("PD2"), b.net("PD4")], [b.net("PD4"), b.mcu.rails.gnd]);
        b.source("PD3", 2.0);
        b.resistor("R1", follow, 1_000).resistor("R2", load, ohms);
        b.switched_on(settings(0, 0, 0)).later(START + SETTLED).assert_volts("PD4", 2.0);
        assert_eq!(b.seen(), expected, "{ohms} ohms");
    }
}

/// RM section 15.1: the pins have to be in analog mode and "the bits of the
/// pads in SYSCFG.P*_ANA2EN" set. Section 15.3.1 has that for the outputs too.
#[test]
fn every_pin_needs_analog_mode_and_its_bit_in_syscfg() {
    for (bit, extoen, is_fine) in
        [(0, true, true), (3, true, false), (2, true, false), (4, true, false), (4, false, true)]
    {
        let mut b = chip();
        b.source("PD3", 1.0);
        b.source("PD2", 1.0);
        b.poke(PD_ANA2EN, 0b1_1110 & !(1 << bit));
        b.switched_on((u32::from(extoen), OWN_EN));
        if is_fine {
            b.later(100);
        } else {
            assert!(b.stops(10).contains("Px_ANA2EN"), "PD{bit}");
        }
    }
    // PC2, but not PD3, as an input in GPIOC_MODER.
    let mut b = chip();
    b.source("PC2", 1.0);
    b.source("PD3", 1.0);
    b.source("PD2", 1.0);
    b.or(0x4002_1034, 1 << 2);
    let moder = b.mcu.read(0x5000_0800, Size::Word).unwrap();
    b.poke(0x5000_0800, moder & !(0b11 << 4)).switched_on((0, OWN_EN)).later(100);
    b.set(CR, OWN_EN | VINPSEL);
    assert!(b.stops(10).contains("not in analog mode"));
}

/// DS: VCC is 2.5 V at least. RM section 15.3 has the other bits reserved, and
/// its table of the low-power modes has the amplifier off in Stop mode.
#[test]
fn what_the_documents_leave_out_is_refused() {
    let mut b = chip();
    b.source("PD3", 1.0);
    b.mcu.volts_set(2.4);
    b.switched_on((0, OWN_EN));
    assert!(b.stops(START + 10).contains("VCC below 2.5 V"));
    let mut b = chip();
    for bit in 3..32 {
        assert!(b.refused(OCR, 1 << bit).contains("reserved bit"), "OCR {bit}");
    }
    for bit in (0..32).filter(|bit| ![0, 2, 5].contains(bit)) {
        assert!(b.refused(CR, 1 << bit).contains("reserved bit"), "CR {bit}");
    }
    for offset in [0, 0x2C, 0x38, 0x3C] {
        b.unreadable(offset);
    }
}
