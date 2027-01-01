//! Tests of MDF1: what it has beside the blocks that it shares with the ADF,
//! which are for motors and sensors.
//!
//! The chip is a STM32U545VET, as the one with 64 pins has no SDI1. CCK0 is on
//! PB8 with AF5, and CCK1 on PC2, SDI0 on PB1, CKI0 on PB2, SDI1 on
//! PB12 and CKI1 on PB13 with AF6 (DS14216 rev 5 tables 28 and 29).

use super::*;
use crate::adc::u5::tests::with_vref;
use crate::rcc::u5::tests::of;
use crate::stm32u545::Config;
use crate::timer::{BK2E, BK2P, BKE, BKP, MOE, OSSI, OSSR, reg as tim};

const MDF1: u32 = 0x4002_5000;
const TIM1: u32 = 0x4001_2C00;
const TIM8: u32 = 0x4001_3400;
const TIM6: u32 = 0x4000_1000;
/// MDF1EN in RCC_AHB1ENR (RM0456 rev 7 section 11.8.29).
const MDF1EN: u32 = 1 << 3;
/// The registers of filter 1.
pub const ONE: u32 = reg::FILTER;
/// SITF1 takes CCK0 by default, like SITF0.
const ACQMOD_TRIGGERED: u32 = 2 << 4;
const SNAPSHOT: u32 = 5 << 4;
/// A Sinc1 that decimates by 10, and a Sinc2 by 16.
pub const SINC1: u32 = 9 << 8 | 1 << 4;
const SINC2: u32 = 15 << 8 | 2 << 4;
const SOUND: &str = "the sound detector";

/// The chip with MDF1 on its pins, and on MSIK at 4 MHz.
pub fn mdf() -> Bench {
    mdf_of(with_vref())
}

/// The same for the chip of `config`.
fn mdf_of(config: Config) -> Bench {
    let mut b = bench_of(of(config), MSIK);
    write(&mut b.mcu, rcc::CCIPR2, 0b100).unwrap();
    let ahb1enr = read(&mut b.mcu, rcc::AHB1ENR);
    write(&mut b.mcu, rcc::AHB1ENR, ahb1enr | MDF1EN).unwrap();
    for (port, pin, af) in
        [(GPIOB, 8, 5), (GPIOC, 2, 6), (GPIOB, 1, 6), (GPIOB, 2, 6), (GPIOB, 12, 6), (GPIOB, 13, 6)]
    {
        b.alternate(port, pin, af);
    }
    b.base = MDF1;
    b
}

impl Bench {
    /// Give the pin `pin` of `port` the alternate function `af`.
    fn alternate(&mut self, port: u32, pin: u32, af: u32) {
        let (afr, shift) = (port + 0x20 + pin / 8 * 4, pin % 8 * 4);
        let value = self.peek(afr) & !(0xF << shift) | af << shift;
        self.poke(afr, value);
        let value = self.peek(port) & !(0b11 << (2 * pin)) | 0b10 << (2 * pin);
        self.poke(port, value);
    }
}

/// The same with a modulator on SDI0 for the rising edges of CCK0 at 2 MHz, and
/// SITF0 on that. From about now on it sends `bits`, and bits that alternate
/// until then.
fn sensing(bits: impl Fn(u32) -> bool + Send + 'static) -> Bench {
    let mut b = mdf();
    b.sender(["PB8", "PB1"], move |n| [n.checked_sub(40).map_or(n % 2 == 0, &bits), false]);
    b.start(HALF, LF);
    b
}

/// The bits of the value `numerator` / 16, in every 16 of them.
fn sixteenths(numerator: i32, n: u32) -> bool {
    (n % 16) as i32 * 2 < numerator + 16
}

// ---- the registers ----

/// RM0456 rev 7 section 39.8: the bits that are not read-only.
#[test]
fn the_registers_keep_what_they_get() {
    let mut b = mdf();
    for path in [0, ONE] {
        for (offset, value) in [
            (reg::SITFCR, 0x1036),
            (reg::BSMXCR, 0x1F),
            (reg::DFLTCR, 0xFF1_F176),
            (reg::DFLTCICR, 0x0181_FF73),
            (reg::DFLTRSFR, 0x391),
            (reg::DFLTINTR, 0x7F3),
            (reg::OLDCR, 0x3E_30F2),
            (reg::OLDTHLR, 0x3FF_FFFF),
            (reg::OLDTHHR, 0x3FF_FFFF),
            (reg::SCDCR, 0xF_F0F0),
            (reg::DFLTIER, 0xF97),
            (reg::OECCR, 0x3FF_FFFF),
        ] {
            b.set(path + offset, value);
            assert_eq!(b.get(path + offset), value, "{offset:#x}");
            let other = if offset == reg::SITFCR { 0x1F00 } else { 0 };
            assert_eq!(b.get((path ^ ONE) + offset), other, "{offset:#x}");
            b.set(path + offset, 0);
        }
        b.set(path + reg::SITFCR, 0x1F00);
    }
    b.set(reg::GCR, 1 << 4);
    assert_eq!(b.get(reg::GCR), 1 << 4);
    let fault = b.write(reg::GCR, 2 << 4).unwrap_err();
    assert_eq!(what(fault), "more interleaved filters than an MDF has (MDF_GCR ILVNB)");
}

#[test]
fn reserved_bits_are_refused() {
    for (offset, value) in [
        (reg::GCR, 1 << 8),
        (reg::DFLTINTR, 1 << 2),
        (reg::OLDCR, 1 << 2),
        (reg::OLDTHLR, 1 << 26),
        (reg::OLDTHHR, 1 << 26),
        (reg::SCDCR, 1 << 1),
        (reg::DFLTIER, 1 << 5),
        (reg::DFLTIER, 1 << 12),
        (reg::OECCR, 1 << 26),
    ] {
        assert_eq!(mdf().refused(offset, value), RESERVED, "{offset:#x}");
    }
    // The ADF has neither ILVNB nor the snapshot mode.
    assert_eq!(bench().refused(reg::GCR, 1 << 4), RESERVED);
    assert_eq!(bench().refused(reg::DFLTCR, 1 << 16), RESERVED);
}

/// The registers that only one of the two has, and those of the filters 2 to 5,
/// which the STM32U545 lacks (RM0456 rev 7 table 367).
#[test]
fn registers_that_the_chip_lacks_are_refused() {
    for offset in [reg::SADCR, reg::SADANLVR, 2 * reg::FILTER + reg::SITFCR, 0x370, 0x7C, 0xFC] {
        let mut b = mdf();
        assert!(b.write(offset, 0).is_err(), "{offset:#x}, which is {SOUND} or a filter's");
        assert!(b.mcu.read(MDF1 + offset, Size::Word).is_err(), "{offset:#x}");
    }
    for offset in [reg::DFLTINTR, reg::OLDCR, reg::SCDCR, reg::OECCR, reg::SNPSDR, 0x100] {
        assert!(bench().write(offset, 0).is_err(), "{offset:#x}");
    }
}

/// RM0456 rev 7 table 381.
#[test]
fn an_active_block_keeps_its_protected_fields() {
    let mut b = sensing(|_| true);
    b.set(reg::OLDCR, 1).set(reg::SCDCR, 1).pass(2);
    b.set(reg::BSMXCR, 1).set(reg::OLDCR, 0x3E_30F3).set(reg::SCDCR, 0xF_F0F1);
    b.set(reg::OLDTHLR, 5).set(reg::OLDTHHR, 5);
    assert_eq!(b.get(reg::BSMXCR), ACTIVE);
    assert_eq!((b.get(reg::OLDCR), b.get(reg::SCDCR)), (ACTIVE | 1, ACTIVE | 1));
    assert_eq!((b.get(reg::OLDTHLR), b.get(reg::OLDTHHR)), (0, 0));
    // Either of the detectors keeps BSMXACTIVE.
    b.set(reg::OLDCR, 0).pass(2);
    assert_eq!((b.get(reg::OLDCR), b.get(reg::BSMXCR)), (0, ACTIVE));
    b.set(reg::SCDCR, 0).pass(2);
    assert_eq!((b.get(reg::SCDCR), b.get(reg::BSMXCR)), (0, 0));
    b.set(reg::DFLTCICR, SINC1).set(reg::DFLTCR, 1).pass(2);
    b.set(reg::DFLTINTR, 0x7F3).set(reg::GCR, 1 << 4);
    assert_eq!((b.get(reg::DFLTINTR), b.get(reg::GCR)), (0, 0));
}

// ---- the filters ----

/// RM0456 rev 7 section 39.8.6: CICMOD selects FastSinc, Sinc1 to Sinc4, and
/// for others Sinc5. Table 375 has the size of their samples.
#[test]
fn cicmod_selects_the_filter() {
    for (cicmod, expected) in
        [(0, 2 * 64), (1, 8), (2, 64), (3, 512), (4, 4_096), (5, FULL), (6, FULL), (7, FULL)]
    {
        let mut b = sensing(|_| true);
        b.filter(7 << 8 | cicmod << 4, BARE, 6 << 20);
        assert_eq!(b.samples(2), [expected; 2], "{cicmod}");
    }
}

/// RM0456 rev 7 section 39.4.6: FastSinc is a Sinc2 times 1 + z^(-2 x FOSR).
#[test]
fn fastsinc_adds_the_sample_before_the_last() {
    for (place, expected) in [(0, [2, 0, 2, 0, 0]), (1, [1, 1, 1, 1, 0])] {
        let mut cic = chain::Cic::new(0, 2);
        let samples = (0..10).filter_map(|n| cic.push(i32::from(n == place)));
        assert_eq!(samples.collect::<Vec<_>>(), expected);
    }
}

/// RM0456 rev 7 section 39.8.4: BSSEL selects the stream of either interface
/// and of either edge, and beyond those "the valid stream bsx_f having the
/// higher index number".
#[test]
fn bssel_selects_the_stream() {
    for (bssel, tenths) in [(0, 2), (1, 4), (2, 6), (3, 8), (4, 8), (30, 8), (31, 8)] {
        for path in [0, ONE] {
            let mut b = mdf();
            b.sender(["PB8", "PB1"], |n| [n % 10 < 6, n % 10 < 7]);
            b.sender(["PB8", "PB12"], |n| [n % 10 < 8, n % 10 < 9]);
            b.start(HALF, LF).set(ONE + reg::SITFCR, LF);
            b.set(path + reg::BSMXCR, bssel);
            b.set(path + reg::DFLTCICR, SINC1).set(path + reg::DFLTRSFR, BARE);
            b.set(path + reg::DFLTCR, 1 | 1 << 20).pass(12);
            let sample = b.get(path + reg::DFLTDR) as i32 >> 8;
            assert_eq!(sample, tenths, "{bssel}");
        }
    }
}

/// RM0456 rev 7 section 39.8.3: SCKSRC at 1x is CKIx, which every interface
/// has of its own, and which is "not allowed in LF_MASTER SPI mode".
#[test]
fn an_interface_has_a_clock_input_of_its_own() {
    for (path, pads) in [(0, ["PB2", "PB1"]), (ONE, ["PB13", "PB12"])] {
        for scksrc in [0b10, 0b11] {
            let mut b = mdf();
            let clock = b.driver(pads[0]);
            b.mcu.drive(clock, Drive::Low);
            b.sender(pads, |n| [n % 10 < 7, false]);
            b.set(reg::CKGCR, CKGDEN).pass(2);
            b.set(path + reg::BSMXCR, path / ONE * 2);
            b.set(path + reg::SITFCR, SPI | scksrc << 1).pass(2);
            b.set(path + reg::DFLTCICR, SINC1).set(path + reg::DFLTRSFR, BARE);
            b.set(path + reg::DFLTCR, 1).pass(2);
            for _ in 0..10 {
                b.mcu.drive(clock, Drive::High);
                b.pass(1).mcu.drive(clock, Drive::Low);
                b.pass(1);
            }
            assert_eq!(b.get(path + reg::DFLTDR) as i32 >> 8, 4);
        }
    }
    let fault = "a reserved clock of a serial interface (SITFxCR SCKSRC)";
    for sitfcr in [LF | 0b10 << 1, LF | 0b11 << 1] {
        let mut b = mdf();
        assert_eq!(b.set(reg::CKGCR, HALF).refused(reg::SITFCR, sitfcr), fault);
    }
}

/// DS14216 rev 5 table 121: tSUCKI is 1.5 ns and tHDCKI 2.5 ns, and tSUCCKO
/// 3.5 ns and tHDCCKO 3 ns. DS13086 rev 10 has 0 ns for tHDCKI and 0.5 ns for
/// tHDCCKI, of which the model takes the latter, and so has DS13633 rev 3 table
/// 111.
#[test]
fn sdi_has_setup_and_hold_times() {
    // SDI changes at `offset` picoseconds from a rising edge of CKI0.
    let found = |line: Line, offset: i64| {
        let mut b = match line {
            Line::U545 => mdf(),
            Line::U585 => mdf_of(u585()),
            Line::U595 => mdf_of(u595()),
        };
        let (clock, data) = (b.driver("PB2"), b.driver("PB1"));
        b.mcu.drive(clock, Drive::Low);
        b.mcu.drive(data, Drive::Low);
        b.set(reg::CKGCR, CKGDEN).pass(2);
        b.set(reg::SITFCR, SPI | 0b10 << 1).pass(2);
        b.set(reg::DFLTCICR, SINC1).set(reg::DFLTCR, 1).pass(2);
        let edge = b.mcu.now() + Time::from_us(2);
        let change = Time::from_ps((edge.as_ps() as i64 + offset) as u64);
        b.mcu.sim.driver_schedule(clock, Drive::High, edge);
        b.mcu.sim.driver_schedule(data, Drive::High, change);
        b.mcu.sim.driver_schedule(clock, Drive::Low, edge + Time::from_us(1));
        b.mcu.sim.driver_schedule(clock, Drive::High, edge + Time::from_us(2));
        let until = edge + Time::from_us(3);
        b.mcu.advance_to(until).err().map(|fault| finding(fault).0)
    };
    for (line, hold) in [(Line::U545, 2_500), (Line::U585, 500), (Line::U595, 500)] {
        assert_eq!(found(line, -1_500), None);
        assert!(matches!(found(line, -1_499), Some(FindingKind::SetupTime)));
        assert!(matches!(found(line, hold - 1), Some(FindingKind::HoldTime)));
        assert_eq!(found(line, hold), None);
    }
}

/// RM0456 rev 7 section 39.4.8: OFFSET is subtracted before SCALE. "If the
/// application attempts to write a new offset value while the previous one is
/// not yet applied, this new offset value is ignored."
#[test]
fn an_offset_is_subtracted_before_the_gain() {
    let discarded = 2 << 20;
    for (offset, scale, expected) in
        [(0, 0, 256), (56, 0, 200), (56, 2, 400), (0x3FF_FFFF, 0, 257), (1 << 25, 0, chain::MAX)]
    {
        let mut b = sensing(|_| true);
        b.set(reg::OECCR, offset).filter(SINC2 | scale << 20, BARE, discarded);
        assert_eq!(b.sample(), expected, "{offset:#x}");
    }
    let mut b = sensing(|_| true);
    b.filter(SINC2, BARE, discarded).sample();
    b.set(reg::OECCR, 1).set(reg::OECCR, 2);
    assert_eq!(b.get(reg::OECCR), 0);
    b.pass(3);
    assert_eq!(b.get(reg::OECCR), 1);
    assert_eq!(b.samples(2)[1], 255);
}

/// RM0456 rev 7 section 39.8.8: INTVAL is one less than the samples of a sum,
/// and INTDIV divides it by 128, 32, 4 or 1, but for an INTVAL of 0, the
/// "bypass mode".
#[test]
fn the_integrator_sums_samples() {
    for (intval, intdiv, expected) in [
        (0, 0, 256),
        (1, 3, 512),
        (1, 2, 128),
        (2, 3, 768),
        (2, 1, 24),
        (2, 0, 6),
        (127, 0, 256),
        (127, 3, 128 * 256),
    ] {
        let mut b = sensing(|_| true);
        b.set(reg::DFLTINTR, intval << 4 | intdiv).filter(SINC2, BARE, 2 << 20);
        assert_eq!(b.samples(2), [expected; 2], "{intval} {intdiv}");
    }
}

/// RM0456 rev 7 figure 349: three discarded samples, and then sums of three.
/// They come from before the integrator.
#[test]
fn samples_are_discarded_before_the_integrator() {
    let bits = |n: u32| n.wrapping_mul(0x9E37_79B9) >> 31 != 0;
    let mut b = sensing(bits);
    let mut all = Vec::new();
    b.filter(SINC1, BARE, 0);
    for _ in 0..9 {
        all.push(b.sample());
    }
    let mut b = sensing(bits);
    b.set(reg::DFLTINTR, 2 << 4 | 3).filter(SINC1, BARE, 3 << 20);
    let sums = b.samples(2);
    assert_eq!(sums, [all[3..6].iter().sum::<i32>(), all[6..9].iter().sum()]);
}

/// RM0456 rev 7 section 39.8.8 has INTDIV to "keep the data width lower than 24
/// bits". What a wider sum gives is not documented.
#[test]
fn a_sum_beyond_24_bits_is_a_fault() {
    let mut b = sensing(|_| true);
    b.set(reg::DFLTINTR, 1 << 4 | 3).filter(SINC2 | 0x0F << 20, BARE, 2 << 20).pass(5);
    b.set(reg::DFLTCR, 0).pass(3);
    b.set(reg::DFLTCICR, 7 << 8 | 5 << 4 | 0x0F << 20).set(reg::DFLTCR, 1 | 4 << 20);
    let until = b.mcu.now() + Time::from_us(100);
    let fault = what(b.mcu.advance_to(until).unwrap_err());
    assert_eq!(
        fault,
        "a sum of an integrator of the MDF that 24 bits do not hold (MDF_DFLTxINTR INTDIV)"
    );
}

/// RM0456 rev 7 table 367: ADC1 is on ADCITF1, and ADCITF2 on nothing.
#[test]
fn adcitf2_has_no_source() {
    let mut b = sensing(|_| true);
    b.set(reg::DFLTCICR, SINC1 | 0b11);
    let fault = "ADCITF2 as the source of a filter of the MDF, which the chip does not connect";
    assert_eq!(b.refused(reg::DFLTCR, 1), fault);
    let mut b = sensing(|_| true);
    assert_eq!(b.set(reg::DFLTCICR, SINC1 | 0b11).refused(reg::OLDCR, 1), fault);
}

// ---- the short-circuit detector ----

/// The level of a break signal.
fn is_broken(b: &Bench, index: usize) -> bool {
    b.mcu.nets().level(b.mcu.nets().find(BREAKS[index]).unwrap()) == Level::High
}

/// RM0456 rev 7 section 39.8.13: SCDT is one less than the equal bits that
/// make an event, and two are the least. Figure 334 has the event with as many
/// as SCDT, which is 6 there.
#[test]
fn a_short_circuit_has_as_many_equal_bits_as_scdt_says() {
    for (scdt, bits) in [(0, 2), (1, 2), (2, 3), (6, 7), (255, 256)] {
        for is_high in [true, false] {
            for (count, is_event) in [(bits - 1, false), (bits, true)] {
                // A run of `count` from 20 on, in bits that alternate.
                let mut b = sensing(move |n| {
                    let run = 20..20 + count;
                    let distance = if n < 20 { 20 - n } else { (n + 1).saturating_sub(run.end) };
                    distance.is_multiple_of(2) == is_high
                });
                b.set(reg::SCDCR, scdt << 12 | 1).pass(200);
                let has_flag = b.flags() & filter::SCDF != 0;
                assert_eq!(has_flag, is_event, "{scdt} {count} {is_high}");
            }
        }
    }
}

/// RM0456 rev 7 figure 334: "The break signal remains high as long as the short
/// circuit condition is present", and SCDF is set again after it is cleared
/// then. The filter need not be enabled.
#[test]
fn a_short_circuit_breaks_while_it_lasts() {
    // High from 40 to 80, and alternating otherwise: 20 to 40 us.
    let mut b = sensing(|n| (40..80).contains(&n) || n % 2 == 0);
    b.set(reg::SCDCR, 9 << 12 | 0b0101 << 4 | 1).set(reg::DFLTIER, filter::SCDF);
    let mut broken = Vec::new();
    for _ in 0..60 {
        b.pass(1);
        broken.push([0, 1, 2, 3].map(|index| is_broken(&b, index)));
        if broken.len() == 20 {
            b.set(reg::DFLTISR, filter::SCDF);
        }
    }
    let count = broken.iter().filter(|broken| broken[0]).count();
    assert!((14..=16).contains(&count), "{count}");
    assert!(broken.iter().all(|&[a, b, c, d]| a == c && !b && !d));
    assert_eq!(b.flags(), filter::SCDF);
    b.set(reg::DFLTISR, filter::SCDF);
    assert_eq!(b.flags(), 0);
    // The stream is constant at the end for a second detector.
    let mut b = sensing(|_| true);
    b.set(reg::SCDCR, 3 << 12 | 1 << 4 | 1).pass(10);
    b.set(reg::DFLTISR, filter::SCDF).pass(2);
    assert_eq!((b.flags(), is_broken(&b, 0)), (filter::SCDF, true));
    b.set(reg::SCDCR, 3 << 12 | 1 << 4).pass(2);
    assert!(!is_broken(&b, 0));
}

// ---- the out-of-limit detector ----

/// ACICN and ACICD, from the order of the filter and its decimation.
const fn acic(order: u32, decimation: u32) -> u32 {
    (decimation - 1) << 17 | order << 12
}

/// RM0456 rev 7 section 39.8.9: with THINB clear "if the signal is lower than
/// OLDTHL or higher than OLDTHH", and otherwise "lower than OLDTHH and higher
/// than OLDTHL". THHF and THLF tell of which. The filter need not be enabled.
#[test]
fn the_old_compares_with_its_thresholds() {
    let (out, above, below) =
        (filter::OLDF, filter::OLDF | filter::THHF, filter::OLDF | filter::THLF);
    // Sinc1 by 16 of 4 / 16 is 4.
    for (low, high, thinb, expected) in [
        (-1, 4, false, 0),
        (-1, 3, false, above),
        (4, 10, false, 0),
        (5, 10, false, below),
        (-1, 5, true, out),
        (-1, 4, true, 0),
        (4, 10, true, 0),
        (3, 5, true, out),
    ] {
        let mut b = sensing(|n| sixteenths(4, n));
        b.set(reg::OLDTHLR, low as u32 & 0x3FF_FFFF).set(reg::OLDTHHR, high);
        b.set(reg::DFLTCICR, 1 << 4).set(reg::OLDCR, acic(1, 16) | u32::from(thinb) << 1 | 1);
        b.pass(40);
        assert_eq!(b.flags(), expected, "{low} {high} {thinb}");
    }
}

/// RM0456 rev 7 section 39.8.9: ACICN selects FastSinc and Sinc1 to Sinc3, and
/// ACICD is one less than the decimation.
#[test]
fn the_old_has_a_filter_of_its_own() {
    for (order, decimation, gain) in
        [(0, 4, 32), (1, 1, 1), (1, 32, 32), (2, 8, 64), (3, 4, 64), (3, 32, 32_768)]
    {
        for (high, expected) in [(gain, 0), (gain - 1, filter::OLDF | filter::THHF)] {
            let mut b = sensing(|_| true);
            b.set(reg::OLDTHHR, high).set(reg::OLDCR, acic(order, decimation) | 1).pass(150);
            assert_eq!(b.flags(), expected, "{order} {decimation}");
        }
    }
}

/// RM0456 rev 7 figure 339: the flags are set again while the signal is
/// outside, and the break signal is high for as long. Clearing OLDF clears THHF
/// and THLF too, which are read-only themselves.
#[test]
fn the_old_breaks_while_the_signal_is_outside() {
    // 1 from 20 to 40 us, and then -1 from 60 us on.
    let mut b = sensing(|n| match n {
        40..80 => true,
        120.. => false,
        _ => n % 2 == 0,
    });
    b.set(reg::OLDTHHR, 3).set(reg::OLDTHLR, -3i32 as u32 & 0x3FF_FFFF);
    b.set(reg::OLDCR, acic(1, 4) | 0b1010 << 4 | 1).set(reg::DFLTIER, filter::OLDF);
    let (above, below) = (filter::OLDF | filter::THHF, filter::OLDF | filter::THLF);
    let state = |b: &mut Bench| (b.flags(), is_broken(b, 1), is_broken(b, 3));
    b.pass(10);
    assert_eq!(state(&mut b), (0, false, false));
    b.pass(13);
    assert_eq!(state(&mut b), (above, true, true));
    assert!(!is_broken(&b, 0) && !is_broken(&b, 2));
    b.set(reg::DFLTISR, filter::THHF | filter::THLF);
    assert_eq!(b.flags(), above);
    b.set(reg::DFLTISR, filter::OLDF);
    assert_eq!(b.flags(), 0);
    b.pass(3);
    assert_eq!(state(&mut b), (above, true, true));
    b.pass(20);
    assert_eq!(state(&mut b), (above, false, false));
    b.pass(25);
    assert_eq!(state(&mut b), (above | below, true, true));
    b.set(reg::DFLTISR, filter::OLDF).pass(3);
    assert_eq!(b.flags(), below);
    b.set(reg::OLDCR, acic(1, 4)).pass(2).set(reg::DFLTISR, filter::OLDF).pass(5);
    assert_eq!(state(&mut b), (0, false, false));
}

/// RM0456 rev 7 figure 335 has DLY before the filters of both the DFLT and the
/// OLD, and the SCD before it.
#[test]
fn skipped_bits_reach_the_short_circuit_detector_alone() {
    let mut b = sensing(|_| true);
    b.set(reg::OLDCR, acic(1, 4) | 1).set(reg::SCDCR, 1).filter(SINC1, BARE, 0).pass(10);
    b.set(reg::DLYCR, 100).pass(5);
    b.set(reg::DFLTISR, filter::OLDF | filter::SCDF).pass(20);
    assert_eq!(b.flags() & (filter::OLDF | filter::SCDF), filter::SCDF);
    b.pass(40);
    assert_eq!(b.flags() & (filter::OLDF | filter::SCDF), filter::OLDF | filter::SCDF);
}

/// "The OLD can be used only if the CIC filter is configured in motor and
/// sensing mode (CICMOD[2:0] = 0xx)" (RM0456 rev 7 section 39.4.9).
#[test]
fn the_old_needs_a_split_filter() {
    let fault = "the out-of-limit detector of the MDF without CICMOD at 0xx (MDF_OLDxCR OLDEN)";
    let mut b = sensing(|_| true);
    assert_eq!(b.set(reg::DFLTCICR, SINC4).refused(reg::OLDCR, 1), fault);
    let mut b = sensing(|_| true);
    assert_eq!(b.set(reg::OLDCR, 1).pass(2).refused(reg::DFLTCICR, SINC5), fault);
}

#[test]
fn the_detectors_need_the_clock_generator() {
    let fault = "enabling a block of an MDF or ADF without its processing clock (CKGDEN)";
    for register in [reg::OLDCR, reg::SCDCR] {
        assert_eq!(mdf().refused(register, 1), fault);
        let mut b = sensing(|_| true);
        b.set(reg::SITFCR, 0).set(ONE + register, 1).pass(3);
        let used = "clearing CKGDEN of an MDF or ADF with an interface, a filter, a detector or its \
                    SAD enabled";
        assert_eq!(b.refused(reg::CKGCR, 0), used);
    }
}

/// RM0456 rev 7 tables 541 and 542: mdf1_break0 to mdf1_break3 are the seventh
/// source of TIM1's break and break 2 and of TIM8's.
#[test]
fn a_break_signal_disables_the_outputs_of_a_timer() {
    for (signal, timer, af, bdtr) in [
        (0, TIM1, tim::AF1, BKE | BKP),
        (1, TIM1, tim::AF2, BK2E | BK2P | OSSI | OSSR),
        (2, TIM8, tim::AF1, BKE | BKP),
        (3, TIM8, tim::AF2, BK2E | BK2P | OSSI | OSSR),
    ] {
        for (source, is_broken) in [(signal, true), ((signal + 1) % 4, false)] {
            let mut b = sensing(|n| n % 2 == 0 || n > 40);
            let apb2enr = read(&mut b.mcu, rcc::APB2ENR);
            write(&mut b.mcu, rcc::APB2ENR, apb2enr | 1 << 11 | 1 << 13).unwrap();
            b.poke(timer + af, 1 << 7).poke(timer + tim::BDTR, bdtr);
            b.pass(1).poke(timer + tim::BDTR, bdtr | MOE);
            b.set(reg::SCDCR, 7 << 12 | 1 << (4 + source) | 1).pass(15);
            assert_eq!(b.peek(timer + tim::BDTR) & MOE, MOE);
            b.pass(15);
            assert_eq!(b.peek(timer + tim::BDTR) & MOE == 0, is_broken, "{signal} {source}");
        }
    }
}

// ---- the triggers and the snapshot mode ----

/// RM0456 rev 7 table 370, with the numbers of TRGSRC, which are two more.
#[test]
fn the_triggers_are_those_of_the_manual() {
    let manual = [
        "TIM1_TRGO",
        "TIM1_TRGO2",
        "TIM8_TRGO",
        "TIM8_TRGO2",
        "TIM3_TRGO",
        "TIM4_TRGO",
        // tim16_oc1
        "TIM16_CH1",
        "TIM6_TRGO",
        "TIM7_TRGO",
        "ADF1_SAD_DET",
        "exti11",
        "exti15",
        "LPTIM1_CH1",
        "ADF1_TRGO",
    ];
    for (number, source) in manual.into_iter().enumerate() {
        let input = MDF_TRIGGERS.iter().find(|(trgsrc, _)| *trgsrc as usize == number + 2);
        match input.unwrap().1 {
            Input::Signal(signal) => assert_eq!(signal, source),
            Input::Exti(line) => assert_eq!(format!("exti{line}"), source),
        }
    }
    let mcu = mdf().mcu;
    for source in manual.iter().filter(|source| !source.starts_with("exti")) {
        assert!(mcu.nets().find(source).is_some(), "{source}");
    }
}

/// TIM6's TRGO starts a filter at its TRGSRC of 9, and the ADF's, which has a
/// falling edge, at 15.
#[test]
fn a_signal_of_another_peripheral_starts_a_filter() {
    let mut b = sensing(|_| true);
    write(&mut b.mcu, rcc::APB1ENR1, 1 << 4).unwrap();
    b.filter(SINC1, BARE, ACQMOD_TRIGGERED | 9 << 12).pass(5);
    assert!(!b.is_running());
    // UG, with MMS at 000.
    b.poke(TIM6 + tim::EGR, 1).pass(2);
    assert!(b.is_running());

    let mut b = sensing(|_| true);
    b.filter(SINC1, BARE, ACQMOD_TRIGGERED | 15 << 12 | TRGSENS).pass(5);
    b.base = ADF1;
    b.set(reg::CKGCR, CKGDEN).pass(3).set(reg::GCR, 1);
    b.base = MDF1;
    assert!(!b.is_running());
    b.pass(5);
    assert!(b.is_running());
}

/// TRGSRC at 1 is the event of the filter's own OLD, whatever TRGSENS says.
#[test]
fn the_old_starts_its_filter() {
    for trgsens in [0, TRGSENS] {
        let mut b = sensing(|n| n % 2 == 0 || n > 60);
        b.set(reg::OLDTHHR, 3).set(reg::OLDCR, acic(1, 4) | 1);
        b.filter(SINC1, BARE, ACQMOD_TRIGGERED | 1 << 12 | trgsens).pass(20);
        assert!(!b.is_running());
        b.pass(20);
        assert!(b.is_running());
        assert_eq!(b.sample(), 10);
    }
    let fault = "the out-of-limit detector as the trigger of a window (MDF_DFLTxCR TRGSRC)";
    let mut b = sensing(|_| true);
    assert_eq!(b.set(reg::DFLTCICR, SINC1).refused(reg::DFLTCR, 4 << 4 | 1 << 12 | 1), fault);
}

/// RM0456 rev 7 figure 346: a trigger has the last sample kept, with how far
/// the decimation and, with SNPSFMT, the integrator are towards the next. None
/// of the samples goes to the FIFO.
#[test]
fn a_snapshot_has_the_last_sample_and_its_age() {
    // A bit in 0.5 us, and a sample in 8 us.
    let snapshot = |cr: u32, intr: u32, wait: u64| {
        let mut b = sensing(|n| sixteenths(8, n));
        b.set(reg::DFLTINTR, intr).filter(SINC2 | 0x10 << 20, BARE, SNAPSHOT | cr);
        b.pass(wait).set(reg::GCR, 1).pass(3);
        assert_eq!(b.flags(), filter::SSDRF);
        assert!(b.is_running());
        b.get(reg::SNPSDR)
    };
    // 128 with a gain of 256.
    let sample = 0x8000;
    let first = snapshot(0, 0, 40);
    assert_eq!(first >> 9, (sample & 0xFF_FFFF) >> 1);
    let ages: Vec<_> = (40..48).map(|wait| snapshot(0, 0, wait) & 0x1FF).collect();
    for (one, next) in ages.iter().zip(&ages[1..]) {
        assert_eq!((one + 2 - 1) % 16 + 1, *next, "{ages:?}");
    }
    assert!(ages.iter().all(|age| (1..=16).contains(age)));
    // Sums of four, which come every 32 us.
    let counts: Vec<_> =
        (0..4).map(|n| snapshot(filter::SNPSFMT, 3 << 4 | 3, 68 + 8 * n) >> 9 & 0x7F).collect();
    assert!(counts.iter().zip(&counts[1..]).all(|(one, next)| one % 4 + 1 == *next), "{counts:?}");
    let value = snapshot(filter::SNPSFMT, 3 << 4 | 3, 110);
    assert_eq!(value >> 16, (4 * sample) >> 8);
}

/// "the new trigger event is not taken into account" (RM0456 rev 7 section
/// 39.4.10) while SSDRF is set, and sets SSOVRF.
#[test]
fn a_snapshot_waits_to_be_read() {
    let mut b = sensing(|n| n > 200);
    b.filter(SINC2, BARE, SNAPSHOT).pass(50).set(reg::DFLTIER, filter::SSDRF);
    b.set(reg::GCR, 1).pass(3);
    let first = b.get(reg::SNPSDR);
    assert_eq!(first as i32 >> 17, -1);
    b.pass(100).set(reg::GCR, 1).pass(3);
    assert_eq!((b.flags(), b.get(reg::SNPSDR)), (filter::SSDRF | filter::SSOVRF, first));
    b.set(reg::DFLTISR, filter::SSDRF | filter::SSOVRF).set(reg::GCR, 1).pass(3);
    assert_eq!(b.flags(), filter::SSDRF);
    assert_eq!(b.get(reg::SNPSDR) >> 9, 256 >> 1);
}

/// RM0456 rev 7 table 186: each filter has an interrupt of its own, 102 and
/// 103.
#[test]
fn each_filter_has_its_interrupt() {
    for (path, irq) in [(0, 102), (ONE, 103)] {
        for (flag, cr) in [(filter::SCDF, reg::SCDCR), (filter::OLDF, reg::OLDCR)] {
            let mut b = sensing(|_| true);
            b.set(path + reg::BSMXCR, 0).set(path + reg::DFLTIER, flag).pass(3);
            let lines = |b: &mut Bench| {
                let cycle = b.mcu.cycles();
                [102, 103].map(|irq| b.mcu.chip.io.interrupts(cycle).contains(irq))
            };
            assert_eq!(lines(&mut b), [false; 2]);
            b.set(path + cr, 1).pass(10);
            assert_eq!(lines(&mut b), [102, 103].map(|line| line == irq));
        }
    }
}

/// DS13086 rev 10 tables 28 and 29: the STM32U585 has SDI0 to SDI5 as AF6, and
/// RM0456 rev 7 table 186 the filters 2 to 5 at 104, 105, 121 and 122. Each
/// takes the stream of its own interface here.
#[test]
fn six_interfaces_feed_six_filters() {
    const IRQS: [u32; 6] = [102, 103, 104, 105, 121, 122];
    let pads = ["PB1", "PB12", "PB14", "PC7", "PC0", "PB6"];
    let mut b = mdf_of(u585());
    for (port, pin) in [(GPIOB, 14), (GPIOC, 7), (GPIOC, 0), (GPIOB, 6)] {
        b.alternate(port, pin, 6);
    }
    for (pad, tenths) in pads.into_iter().zip(1..) {
        b.sender(["PB8", pad], move |n| [n % 10 < tenths, false]);
    }
    b.start(HALF, LF);
    let lines = |b: &mut Bench| {
        let cycle = b.mcu.cycles();
        IRQS.map(|irq| b.mcu.chip.io.interrupts(cycle).contains(irq))
    };
    for index in 1..6 {
        b.set(index * ONE + reg::SITFCR, LF);
    }
    for index in 0..6 {
        let path = index * ONE;
        // BSSEL has two streams for each interface.
        b.set(path + reg::BSMXCR, 2 * index).set(path + reg::DFLTIER, filter::FTHF);
        b.set(path + reg::DFLTCICR, SINC1).set(path + reg::DFLTRSFR, BARE);
        b.set(path + reg::DFLTCR, 1 | 1 << 20).pass(12);
        assert_eq!(lines(&mut b), IRQS.map(|irq| irq == IRQS[index as usize]));
        let sample = b.get(path + reg::DFLTDR) as i32 >> 8;
        // A bit counts as 1 or -1.
        assert_eq!(sample, 2 * (index as i32 + 1) - 10, "filter {index}");
        b.set(path + reg::DFLTCR, 0).pass(12);
        b.set(path + reg::DFLTIER, 0);
    }
}

/// A floating SDI0 is a finding only while something takes its bits: the SCD,
/// and the filter that runs and the OLD if they are not on the ADC.
#[test]
fn a_floating_sdi_matters_to_what_takes_its_bits() {
    const ADC: u32 = 2;
    for (cicr, dfltcr, oldcr, scdcr, is_found) in [
        (SINC1, 0, 0, 0, false),
        (SINC1, 1, 0, 0, true),
        (SINC1, ACQMOD_TRIGGERED | 1, 0, 0, false),
        (SINC1 | ADC, 1, 0, 0, false),
        (SINC1, 0, 1, 0, true),
        (SINC1 | ADC, 0, 1, 0, false),
        (SINC1, 0, 0, 1, true),
        (SINC1 | ADC, 0, 0, 1, true),
    ] {
        let mut b = mdf();
        b.start(HALF, LF).set(reg::DFLTCICR, cicr).set(reg::DFLTRSFR, BARE);
        b.set(reg::DFLTCR, dfltcr).set(reg::OLDCR, oldcr).set(reg::SCDCR, scdcr);
        let case = format!("{cicr:#x} {dfltcr:#x} {oldcr} {scdcr}");
        if is_found {
            assert_eq!(b.stops(10), (FindingKind::FloatingInput, BY.into()), "{case}");
        } else {
            b.pass(10);
        }
    }
}

/// The event of the OLD is one of the sources of TRGSRC, and matters to the
/// modes with a trigger.
#[test]
fn the_old_starts_no_other_filter() {
    const SINGLE: u32 = 1 << 4;
    for (dfltcr, samples) in [(ACQMOD_TRIGGERED, 0), (SINGLE | 1 << 12, 1)] {
        let mut b = sensing(|n| n % 2 == 0 || n > 60);
        b.set(reg::OLDTHHR, 3).set(reg::OLDCR, acic(1, 4) | 1);
        b.filter(SINC1, BARE, dfltcr).pass(20);
        for _ in 0..samples {
            b.sample();
        }
        b.pass(30);
        assert_ne!(b.flags() & filter::OLDF, 0);
        assert!(!b.is_running());
        assert_eq!(b.flags() & filter::RXNEF, 0);
    }
}

/// A half-word leaves the flags and the bits in the other half alone.
#[test]
fn a_half_word_leaves_the_other_half() {
    let mut b = sensing(|_| true);
    b.set(reg::DFLTIER, 2).filter(SINC1, BARE, 0).set(reg::GCR, 1 << 4).pass(100);
    assert_ne!(b.flags() & filter::DOVRF, 0);
    for register in [reg::GCR, reg::DFLTISR, reg::DFLTIER] {
        b.mcu.write(MDF1 + register + 2, Size::Half, 0).unwrap();
    }
    assert_eq!((b.get(reg::GCR), b.get(reg::DFLTIER)), (1 << 4, 2));
    assert_ne!(b.flags() & filter::DOVRF, 0);
}

/// RM0456 rev 7 sections 39.8.10, 39.8.11 and 39.8.18: bits 31 to 26 are
/// reserved. ST's HAL writes an `int32_t`.
#[test]
fn negative_offsets_and_thresholds_may_have_their_sign_in_the_reserved_bits() {
    for offset in [reg::OECCR, reg::OLDTHLR, reg::OLDTHHR] {
        for value in [1 << 26, 0xFDFF_FFFF, 0x0600_0000, 0xFC00_0000] {
            assert_eq!(mdf().refused(offset, value), RESERVED, "{offset:#x} {value:#x}");
        }
        for (value, read) in [(-32_768i32 as u32, 0x03FF_8000), (0xFE00_0000, 0x0200_0000)] {
            let mut b = mdf();
            b.set(offset, value);
            assert_eq!(b.get(offset), read, "{offset:#x} {value:#x}");
        }
    }
}
