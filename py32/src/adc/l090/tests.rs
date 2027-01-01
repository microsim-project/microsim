//! Tests of the PY32L090's ADC against the PY32L090 Reference Manual (Chinese)
//! V0.2 ("RM"), whose chapter 12 is quoted from chapter 13 of the PY32T090
//! Reference Manual V0.3, and the PY32L090 Datasheet V1.4 ("DS"). What it
//! shares with the PY32F032's is tested there.
//!
//! The chip is on 3.3 V, with HCLK, PCLK and the ADC's clock at 8 MHz. A
//! conversion of 12 bits with the shortest sampling of 6.5 cycles takes 19, and
//! begins three after its start.

use microsim_core::FindingKind;
use microsim_core::peripheral::Size;

use super::super::f032::*;
use super::{FACTORY, PINS, REGISTERS};
use crate::py32l090::{Config, device, part};
use crate::testing::Bench;

const ADC: u32 = 0x4001_2400;
const RCC_APBENR1: u32 = 0x4002_103C;
const RCC_APBENR2: u32 = 0x4002_1040;
const RCC_CFGR: u32 = 0x4002_1008;
const VREFBUF_CR: u32 = 0x4001_0800;
const TIM1: u32 = 0x4001_2C00;
/// In RCC_APBENR2: SYSCFG, TIM1, TIM15, the ADC and VREFBUF. RM section 6.4.18.
const CLOCKS: u32 = 1 << 0 | 1 << 11 | 1 << 16 | 1 << 20 | 1 << 26;
/// VCC, in volts.
const VCC: f64 = 3.3;
/// SMPx for 247.5 cycles. RM section 12.5.6.
const LONG: u32 = 0b110;
/// Cycles from a start to the end of a conversion sampled for 6.5.
const FIRST: u64 = 3 + 19;
/// Every SMPx at 6.5 cycles, 001.
const ALL_SHORT: u32 = 0o11_1111_1111;

struct Adc(Bench);

/// The code of `volts` with a full scale of `full`.
fn scaled(volts: f64, full: f64) -> u32 {
    (volts / full * 4095.0).round() as u32
}

/// ADC_JSQR for `channels`, with JEXTEN at `edges`.
fn jsqr(channels: &[u32]) -> u32 {
    (0u32..)
        .zip(channels)
        .fold(channels.len() as u32 - 1, |bits, (place, channel)| bits | channel << (8 + 6 * place))
}

/// The bench with the ADC clocked by PCLK, every channel at 6.5 cycles and
/// VREFP at VCC.
fn bench_with(config: Config) -> Adc {
    let mut b = bench_without_vrefp(config);
    b.vrefp(VCC);
    b
}

/// The same on a board that gives VREFP no voltage.
fn bench_without_vrefp(config: Config) -> Adc {
    let mut b = Bench::with(config, ADC).enable(RCC_APBENR2, CLOCKS);
    b.or(RCC_APBENR1, 0b11); // TIM2 and TIM3
    b.mcu.volts_set(VCC);
    b.at(100).set(reg::CCR, CKMODE_PCLK);
    for offset in &reg::SMPR[..3] {
        b.set(*offset, ALL_SHORT);
    }
    b.set(reg::SMPR[3], 0o11);
    Adc(b)
}

/// The same with a source at each of `pads`.
fn bench(pads: &[(&str, f64)]) -> Adc {
    let mut b = bench_with(Config::new(device()));
    for &(pad, volts) in pads {
        b.source(pad, volts);
    }
    b
}

/// One volt on channel 2, whose code is 1241.
fn one_volt() -> Adc {
    bench(&[("PA2", 1.0)])
}

const ONE_VOLT: u32 = 1241;

impl Adc {
    fn vrefp(&mut self, volts: f64) {
        let (net, gnd) = (self.0.mcu.nets().find("VREFP").unwrap(), self.0.mcu.rails.gnd);
        self.0.mcu.sim.source_add(net, gnd, volts);
    }

    fn source(&mut self, pad: &str, volts: f64) {
        let (net, gnd) = (self.0.mcu.pad(pad).unwrap(), self.0.mcu.rails.gnd);
        self.0.mcu.sim.source_add(net, gnd, volts);
    }

    #[track_caller]
    fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.0.set(offset, value);
        self
    }

    #[track_caller]
    fn read(&mut self, offset: u32) -> u32 {
        self.0.read(offset)
    }

    #[track_caller]
    fn refused(&mut self, offset: u32, value: u32) -> String {
        self.0.refused(offset, value)
    }

    #[track_caller]
    fn put(&mut self, address: u32, value: u32) {
        self.0.mcu.write(address, Size::Word, value).unwrap();
    }

    fn cycle(&self) -> u64 {
        self.0.mcu.cycles()
    }

    #[track_caller]
    fn go_on(&mut self, cycles: u64) -> &mut Self {
        let later = self.cycle() + cycles;
        self.0.at(later);
        self
    }

    #[track_caller]
    fn enabled(&mut self) -> &mut Self {
        self.set(reg::CR, ADEN).go_on(24).set(reg::ISR, ADRDY)
    }

    /// Wait for `flag`. The first cycle that has it.
    #[track_caller]
    fn until_flag(&mut self, flag: u32) -> u64 {
        for _ in 0..100_000 {
            if self.read(reg::ISR) & flag != 0 {
                return self.cycle();
            }
            self.go_on(1);
        }
        panic!("ADC_ISR is {:#x}, without {flag:#x}", self.read(reg::ISR));
    }

    /// Start the regular group, and wait for a result.
    #[track_caller]
    fn data(&mut self) -> u32 {
        self.set(reg::CR, ADSTART);
        self.until_flag(EOC);
        self.read(reg::DR)
    }

    /// Convert `channel` alone, from ADEN on.
    #[track_caller]
    fn converted(&mut self, channel: u32) -> u32 {
        self.set(reg::SQR[0], channel << 6).enabled().data()
    }

    fn allowing(mut self, kinds: &[FindingKind]) -> Adc {
        for &kind in kinds {
            self.0.mcu.sim.allow(kind);
        }
        self
    }

    fn found(&self) -> Vec<FindingKind> {
        self.0.mcu.sim.findings().iter().map(|finding| finding.kind).collect()
    }

    #[track_caller]
    fn stops_within(&mut self, cycles: u64) -> String {
        let later = self.0.mcu.time_of_cycle(self.cycle() + cycles);
        self.0.mcu.advance_to(later).unwrap_err().to_string()
    }

    /// Have TRGO of TIM1 follow its CEN, MMS 001, which [`Adc::trgo`] moves.
    fn trgo_is_cen(&mut self) {
        self.put(TIM1 + 0x04, 0b001 << 4);
    }

    /// An edge of TRGO that rises.
    fn trgo(&mut self) -> u64 {
        self.put(TIM1, 0);
        self.go_on(2);
        self.put(TIM1, 1);
        self.cycle()
    }
}

// ---- registers and channels ----

/// RM sections 12.5.1 to 12.5.21.
#[test]
fn the_registers_have_their_reset_values() {
    let mut b = Bench::with(Config::new(device()), ADC).enable(RCC_APBENR2, CLOCKS);
    for register in REGISTERS {
        assert_eq!(Some(b.read(register.offset)), register.reset, "{}", register.name);
    }
}

/// The same.
#[test]
fn reserved_bits_and_values_are_refused() {
    let mut b = bench(&[]);
    for (offset, value) in [
        (reg::CFGR, 1 << 2),
        (reg::CFGR, 1 << 21),
        (reg::CFGR2, 1 << 11),
        (reg::CFGR2, 9 << 5),
        (reg::CFGR2, 6 << 28),
        (reg::SMPR[2], 1 << 30),
        (reg::SMPR[3], 1 << 6),
        (reg::TR, 1 << 12),
        (reg::SQR[0], 1 << 4),
        (reg::SQR[3], 1 << 12),
        (reg::OFR[0], 1 << 12),
        (reg::OFR[1], SATEN),
        (reg::OFR[3], OFFSETPOS),
        (reg::GCOMP, 1 << 14),
        (reg::CCR, 1 << 30),
    ] {
        let fault = b.refused(offset, value);
        assert!(fault.contains("reserved bit or value"), "{offset:#x}: {fault}");
    }
}

/// RM sections 12.5.4, 12.5.5 and 12.5.17: "software may only write these bits
/// with ADSTART=0", or with JADSTART=0 as well, and RES only with ADEN=0.
#[test]
fn the_start_bits_lock_the_corrections() {
    for (offset, change, locks) in [
        (reg::CFGR2, ROVSE, [true, true]),
        (reg::CFGR2, JOVSE, [true, true]),
        (reg::CFGR2, 1 << 2, [true, true]),
        (reg::CFGR2, 1 << 5, [true, true]),
        (reg::CFGR2, TROVS, [true, false]),
        (reg::CFGR2, ROVSM, [true, false]),
        (reg::CFGR2, GCOMP, [true, false]),
        (reg::OFR[0], 1, [true, true]),
        (reg::OFR[2], OFFSET_EN, [true, true]),
    ] {
        for (start, is_locked) in [ADSTART, JADSTART].into_iter().zip(locks) {
            let mut b = bench(&[]);
            b.set(reg::CFGR, EXTEN).set(reg::JSQR, JEXTEN).enabled().set(reg::CR, start);
            let result = b.0.mcu.write(ADC + offset, Size::Word, change);
            assert_eq!(result.is_err(), is_locked, "{offset:#x} {change:#x} {start:#x}");
        }
    }
    let mut b = bench(&[]);
    b.enabled();
    assert!(b.refused(reg::CFGR, 1 << 3).contains("RES"));
    b.set(reg::CFGR, CONT);
}

/// The PY32L090 in an LQFP48, which has PA11, or in a QFN32, which has PA12
/// too. Neither has VREFP.
fn small(name: &str) -> Adc {
    bench_without_vrefp(Config::new(Box::leak(Box::new(part(name).unwrap()))))
}

/// RM section 12.3.1, and DS table 3-1.
#[test]
fn channels_0_to_26_are_pins() {
    let mut pins = 0;
    for (channel, pin) in (0..).zip(PINS) {
        let Some((port, number)) = pin else {
            let mut b = bench(&[]);
            b.set(reg::SQR[0], channel << 6).enabled();
            assert!(b.refused(reg::CR, ADSTART).contains("reserved channel"), "{channel}");
            continue;
        };
        // The LQFP64 has neither PA11 nor PA12.
        let is_small = matches!((port, number), ('A', 11 | 12));
        let mut b = if is_small { small("PY32L090K1BU7") } else { bench(&[]) };
        b.source(&format!("P{port}{number}"), 1.2);
        assert_eq!(b.converted(channel), scaled(1.2, VCC), "channel {channel}");
        pins += 1;
    }
    assert_eq!(pins, 25);
    let mut b = bench(&[]);
    b.set(reg::SQR[0], 32 << 6).enabled();
    assert!(b.refused(reg::CR, ADSTART).contains("reserved channel"));
}

/// RM section 12.5.11: each place has a channel of six bits.
#[test]
fn the_sequence_goes_through_its_sixteen_places() {
    let mut b = bench(&[("PD12", 2.0), ("PA2", 1.0), ("PC11", 0.5)]);
    let places = [26, 2, 22, 2, 26, 22, 22, 26, 2, 2, 22, 26, 26, 2, 22, 26];
    let mut sqr = [15, 0, 0, 0];
    for (place, channel) in (1..).zip(places) {
        sqr[place / 5] |= channel << (6 * (place % 5));
    }
    for (offset, value) in reg::SQR.into_iter().zip(sqr) {
        b.set(offset, value);
    }
    b.enabled().set(reg::CR, ADSTART);
    for channel in places {
        b.until_flag(EOC);
        let volts = match channel {
            26 => 2.0,
            2 => 1.0,
            _ => 0.5,
        };
        assert_eq!(b.read(reg::DR), scaled(volts, VCC));
    }
    assert_ne!(b.read(reg::ISR) & EOS, 0);
}

/// RM section 12.5.11: channel 27 is the temperature sensor, 28 VREFINT and 29
/// a third of VCC. DS tables 5-43 and 5-45 have their voltages. Table 5-33:
/// they are sampled for 20 µs at least.
#[test]
fn channels_27_to_29_are_inside_the_chip() {
    let inside = || {
        let mut b = bench_with(Config::new(device()).temperature(85.0));
        b.set(reg::CCR, CKMODE_PCLK | TSEN | VREFINT_EN);
        b.set(reg::SMPR[2], LONG << 21 | LONG << 24 | LONG << 27).go_on(1000);
        b
    };
    for (channel, volts) in [(27, 0.8975), (28, 1.2), (29, 1.1)] {
        let mut b = inside();
        assert_eq!(b.converted(channel), scaled(volts, VCC), "channel {channel}");
        assert_eq!(b.found(), []);
        let mut b = inside().allowing(&[FindingKind::SetupTime]);
        b.set(reg::SMPR[2], ALL_SHORT);
        b.converted(channel);
        assert_eq!(b.found(), [FindingKind::SetupTime]);
    }
    for (channel, what) in [(27, "TSEN"), (28, "VREFINT_EN")] {
        let mut b = bench(&[]);
        b.set(reg::SQR[0], channel << 6).enabled();
        assert!(b.refused(reg::CR, ADSTART).contains(what));
    }
}

/// RM section 12.3.26, and 3.3 V by the driver. The PY32T090's manual and the
/// driver have TS_CAL2 at 105 °C, where RM has 85 °C.
#[test]
fn the_factorys_words_have_the_temperature_sensor() {
    let mut b = bench(&[]);
    for ((address, word), celsius) in FACTORY.into_iter().zip([30.0, 105.0]) {
        assert_eq!(b.0.mcu.read(address, Size::Word).unwrap(), word);
        assert_eq!(word, scaled(0.76 + (celsius - 30.0) * 0.0025, 3.3));
    }
}

/// RM section 12.5.6: SMPx has 6.5, 92.5, 247.5 and 640.5 cycles. The rest is
/// reserved.
#[test]
fn a_reserved_sampling_time_is_refused() {
    for (smp, halves) in [(1, 13), (5, 185), (6, 495), (7, 1281)] {
        let mut b = one_volt();
        b.set(reg::SMPR[0], smp << 6).set(reg::SQR[0], 2 << 6).enabled();
        b.set(reg::CR, ADSTART);
        let start = b.cycle();
        assert_eq!(b.until_flag(EOC), start + 3 + u64::midpoint(halves, 25));
    }
    for smp in [0, 2, 3, 4] {
        let mut b = one_volt();
        b.set(reg::SMPR[0], smp << 6).set(reg::SQR[0], 2 << 6).enabled();
        assert!(b.refused(reg::CR, ADSTART).contains("SMPx"), "{smp}");
    }
}

/// RM section 12.3.2: channels 0, 1 and 17 have a pair each. A difference of 0
/// is half of the full scale.
#[test]
fn diff_en_measures_three_channels_against_the_next_pin() {
    for (channel, pads) in [(0, ["PA0", "PA1"]), (1, ["PA1", "PA2"]), (17, ["PA11", "PA12"])] {
        for (positive, negative) in [(2.0, 1.0), (1.0, 2.0), (1.5, 1.5), (3.3, 0.0), (0.0, 3.3)] {
            let mut b = if channel == 17 { small("PY32L090K1BU7") } else { bench(&[]) };
            b.source(pads[0], positive);
            b.source(pads[1], negative);
            b.set(reg::CCR, CKMODE_PCLK | DIFF_EN);
            let expected = scaled((VCC + positive - negative) / 2.0, VCC);
            assert_eq!(b.converted(channel), expected, "{positive} V over {negative} V");
        }
    }
    let mut b = one_volt();
    b.set(reg::CCR, CKMODE_PCLK | DIFF_EN);
    assert_eq!(b.converted(2), ONE_VOLT);
}

// ---- the references and the clock ----

/// RM section 12.5.21: VREFSEL 0 is VREFP, and 1 VREFBUF, which has five
/// voltages. DS table 5-46: it takes up to 450 µs to start.
#[test]
fn vrefsel_measures_against_vrefbuf() {
    for (select, full) in [(0, 1.024), (1, 1.5), (2, 2.048), (3, 2.5), (4, 0.6)] {
        let kinds = [FindingKind::SetupTime, FindingKind::LoadCapacitor];
        let mut b = bench(&[("PA2", 0.5)]).allowing(&kinds);
        b.put(VREFBUF_CR, 1 << 3 | select);
        b.set(reg::CCR, CKMODE_PCLK | VREFSEL).go_on(3600);
        assert_eq!(b.converted(2), scaled(0.5, full), "{full} V");
        assert_eq!(b.found(), [FindingKind::LoadCapacitor]);
    }
}

/// DS table 5-33: VREFP is 1.8 V to VCC. Only the LQFP64 has a pin for it.
#[test]
fn vrefp_is_the_full_scale_on_a_package_that_has_it() {
    let on = |volts: Option<f64>| {
        let mut b = bench_without_vrefp(Config::new(device()));
        b.source("PA2", 1.0);
        if let Some(volts) = volts {
            b.vrefp(volts);
        }
        b.set(reg::SQR[0], 2 << 6).enabled();
        b
    };
    assert_eq!(on(Some(2.5)).data(), scaled(1.0, 2.5));
    assert_eq!(on(Some(VCC)).data(), ONE_VOLT);
    for (volts, what) in [(None, "no voltage known for VREFP"), (Some(1.7), "below 1.8 V")] {
        let mut b = on(volts);
        b.set(reg::CR, ADSTART);
        let fault = b.stops_within(100);
        assert!(fault.contains(what), "{fault}");
    }
    let mut b = small("PY32L090C2BT7");
    b.source("PA2", 1.0);
    assert!(b.0.mcu.nets().find("VREFP").is_none());
    assert_eq!(b.converted(2), ONE_VOLT);
}

/// DS table 5-33: 4 MHz to 8 MHz from 1.8 V, 16 MHz from 2.5 V and 32 MHz from
/// 2.7 V. RM section 12.3.7 has the clock no faster than PCLK.
#[test]
fn the_clock_has_its_range_by_vcc_and_by_pclk() {
    let runs = |ckmode: u32, vcc| {
        let mut b = bench(&[]).allowing(&[FindingKind::ClockFrequency]);
        b.0.mcu.volts_set(vcc);
        b.set(reg::CCR, ckmode).set(reg::CR, ADEN);
        b.found().len()
    };
    assert_eq!([runs(CKMODE_PCLK, 1.9), runs(CKMODE_PCLK_2, VCC)], [0, 0]);
    assert_eq!(runs(CKMODE_PCLK_4, VCC), 1);

    for (presc, is_allowed) in [(0, false), (1, true)] {
        let mut b = one_volt();
        b.put(RCC_CFGR, 0b100 << 12); // PPRE: half of HCLK
        b.go_on(4).set(reg::CCR, presc << 18).set(reg::SQR[0], 2 << 6);
        b.set(reg::CR, ADEN).go_on(24);
        let result = b.0.mcu.write(ADC + reg::CR, Size::Word, ADSTART);
        assert_eq!(result.is_ok(), is_allowed);
        if let Err(fault) = result {
            assert!(fault.to_string().contains("faster than PCLK"), "{fault}");
        }
    }
}

// ---- triggers ----

/// RM sections 12.5.4 and 12.5.16: TRGO of TIM1, TIM2, TIM3 and TIM15 are
/// triggers 0, 5, 8 and 9.
#[test]
fn trgo_of_four_timers_starts_either_group() {
    for (select, timer) in [(0, TIM1), (5, 0x4000_0000), (8, 0x4000_0400), (9, 0x4001_4000)] {
        let mut b = one_volt();
        b.put(timer + 0x04, 0b001 << 4); // MMS: CEN
        b.set(reg::SQR[0], 2 << 6).set(reg::CFGR, select << 5 | 0b01 << 10);
        b.set(reg::JSQR, jsqr(&[2]) | select << 2 | 0b01 << 6);
        b.enabled().set(reg::CR, ADSTART | JADSTART).go_on(100);
        assert_eq!(b.read(reg::ISR), 0);
        b.put(timer, 1);
        b.until_flag(JEOS);
        b.until_flag(EOS);
        assert_eq!((b.read(reg::JDR[0]), b.read(reg::DR)), (ONE_VOLT, ONE_VOLT));
    }
}

/// The same: the others are channels of timers, EXTI's lines or reserved.
#[test]
fn triggers_without_a_model_are_refused() {
    for (select, what) in [
        (1, "a timer's channel"),
        (7, "a timer's channel"),
        (12, "EXTI's line"),
        (13, "EXTI's line"),
        (10, "reserved"),
        (11, "reserved"),
        (14, "reserved"),
        (15, "reserved"),
    ] {
        let mut b = one_volt();
        b.set(reg::CFGR, select << 5 | 0b01 << 10).set(reg::SQR[0], 2 << 6).enabled();
        let fault = b.refused(reg::CR, ADSTART);
        assert!(fault.contains(what), "{select}: {fault}");
    }
}

// ---- offsets and the gain ----

/// RM section 12.3.22.2: "the conversion result is subtracted by the
/// user-defined offset …, and the result may be negative". The figures have the
/// sign extended, and a bit for it on the left.
#[test]
fn an_offset_is_taken_off_the_result_with_a_sign() {
    for (res, offset) in [(0u32, 1500), (1, 1500), (2, 0x5E0), (3, 0x5C0)] {
        let right = i32::from((ONE_VOLT >> (2 * res)) as u16) - (offset >> (2 * res));
        let left = right << [3, 5, 7, 1][res as usize];
        for (align, expected) in [(0, right), (ALIGN, left)] {
            let mut b = one_volt();
            b.set(reg::CFGR, res << 3 | align);
            b.set(reg::OFR[0], OFFSET_EN | 2 << 25 | offset as u32);
            assert_eq!(b.converted(2), u32::from(expected as u16), "RES {res}");
            assert!(right < 0);
        }
    }
}

/// RM section 12.5.17: each offset is for its channel, and of several for one
/// "only the one with the lowest" number counts.
#[test]
fn the_first_offset_of_a_channel_counts() {
    for (ofr, expected) in [
        ([0, 0, 0, 0], ONE_VOLT),
        ([2 << 25 | 100, 0, 0, 0], ONE_VOLT),
        ([OFFSET_EN | 3 << 25 | 100, 0, 0, 0], ONE_VOLT),
        ([0, 0, 0, OFFSET_EN | 2 << 25 | 7], ONE_VOLT - 7),
        ([0, OFFSET_EN | 2 << 25 | 5, OFFSET_EN | 2 << 25 | 7, 0], ONE_VOLT - 5),
    ] {
        let mut b = one_volt();
        for (offset, value) in reg::OFR.into_iter().zip(ofr) {
            b.set(offset, value);
        }
        assert_eq!(b.converted(2), expected, "{ofr:x?}");
    }
}

/// Table of RM section 12.3.22.2: "the user must configure OFFSET [1:0] = 00"
/// with 10 bits, and so on.
#[test]
fn an_offset_has_no_bits_below_the_resolution() {
    for (res, offset) in [(1, 0b10), (2, 0b1000), (3, 0b10_0000)] {
        let mut b = one_volt();
        b.set(reg::CFGR, res << 3).set(reg::OFR[0], OFFSET_EN | 2 << 25 | offset);
        b.set(reg::SQR[0], 2 << 6).enabled().set(reg::CR, ADSTART);
        assert!(b.stops_within(100).contains("bits below the resolution"));
    }
}

/// RM section 12.3.22.4: with SATEN "all offset data is saturated at 0x000 (at
/// 12-bit resolution). When the OFFSETPOS bit is set, the offset direction is
/// positive and the data is saturated at 0xFFF".
#[test]
fn saten_keeps_the_result_within_the_full_scale() {
    for (res, bits, offset, expected) in [
        (0, SATEN, 2000, 0),
        (0, SATEN, 1000, ONE_VOLT - 1000),
        (0, SATEN | OFFSETPOS, 3000, 0xFFF),
        (0, SATEN | OFFSETPOS, 1000, ONE_VOLT + 1000),
        (0, OFFSETPOS, 1000, ONE_VOLT + 1000),
        (2, SATEN | OFFSETPOS, 0xFF0, 0xFF),
    ] {
        let mut b = one_volt();
        // ADC_OFR1 has the bits for the others too.
        b.set(reg::CFGR, res << 3).set(reg::OFR[0], bits);
        b.set(reg::OFR[1], OFFSET_EN | 2 << 25 | offset);
        assert_eq!(b.converted(2), expected, "{offset}");
    }
    let mut b = one_volt();
    b.set(reg::OFR[0], OFFSETPOS | OFFSET_EN | 2 << 25 | 3000);
    b.set(reg::SQR[0], 2 << 6).enabled().set(reg::CR, ADSTART);
    assert!(b.stops_within(100).contains("OFFSETPOS but no SATEN"));
}

/// RM section 12.3.22.3: "DATA = DATA(adc result) x(GCOMPCOEFF)/4096", rounded.
#[test]
fn the_gain_multiplies_every_result() {
    for (gain, expected) in [
        (0x0800, 621), // 620.5
        (0x1000, 1241),
        (0x2000, 2482),
        (0x3FFF, 4964), // 4963.7
        (0, 0),
    ] {
        let mut b = one_volt();
        b.set(reg::GCOMP, gain);
        assert_eq!(b.converted(2), ONE_VOLT, "without GCOMP");
        b.set(reg::CFGR2, GCOMP);
        assert_eq!(b.data(), expected, "{gain:#x}");
    }
    // The offset comes first.
    let mut b = one_volt();
    b.set(reg::OFR[0], OFFSET_EN | 2 << 25 | 1000).set(reg::GCOMP, 0x2000);
    b.set(reg::CFGR2, GCOMP);
    assert_eq!(b.converted(2), 2 * (ONE_VOLT - 1000));
}

/// RM section 12.3.24.3: "the analog watchdog compares the threshold after data
/// compensation", and an overflow or underflow "may cause incorrect watchdog
/// results".
#[test]
fn the_watchdog_compares_the_corrected_result() {
    for (offset, is_outside) in [(0, true), (400, false), (800, true)] {
        let mut b = one_volt();
        b.set(reg::TR, 1000 << 16 | 500).set(reg::CFGR, AWDEN | AWDSGL | 2 << 26);
        b.set(reg::OFR[0], OFFSET_EN | 2 << 25 | offset);
        b.converted(2);
        assert_eq!(b.read(reg::ISR) & AWD != 0, is_outside, "{offset}");
    }
    let mut b = one_volt();
    b.set(reg::CFGR, AWDEN).set(reg::OFR[0], OFFSET_EN | 2 << 25 | 2000);
    b.set(reg::SQR[0], 2 << 6).enabled().set(reg::CR, ADSTART);
    assert!(b.stops_within(100).contains("watchdog"));
}

// ---- the oversampler ----

/// RM section 12.3.25: a result is the sum of 2 to 256 conversions, each as
/// long as without. Table 12-3 has it for codes of 0xFFF, shifted by 0 to 8
/// bits, rounded and cut to 16 bits.
#[test]
fn the_oversampler_adds_shifts_rounds_and_cuts() {
    const TABLE: [[u32; 9]; 8] = [
        [0x1FFE, 0x0FFF, 0x0800, 0x0400, 0x0200, 0x0100, 0x0080, 0x0040, 0x0020],
        [0x3FFC, 0x1FFE, 0x0FFF, 0x0800, 0x0400, 0x0200, 0x0100, 0x0080, 0x0040],
        [0x7FF8, 0x3FFC, 0x1FFE, 0x0FFF, 0x0800, 0x0400, 0x0200, 0x0100, 0x0080],
        [0xFFF0, 0x7FF8, 0x3FFC, 0x1FFE, 0x0FFF, 0x0800, 0x0400, 0x0200, 0x0100],
        [0xFFE0, 0xFFF0, 0x7FF8, 0x3FFC, 0x1FFE, 0x0FFF, 0x0800, 0x0400, 0x0200],
        [0xFFC0, 0xFFE0, 0xFFF0, 0x7FF8, 0x3FFC, 0x1FFE, 0x0FFF, 0x0800, 0x0400],
        [0xFF80, 0xFFC0, 0xFFE0, 0xFFF0, 0x7FF8, 0x3FFC, 0x1FFE, 0x0FFF, 0x0800],
        [0xFF00, 0xFF80, 0xFFC0, 0xFFE0, 0xFFF0, 0x7FF8, 0x3FFC, 0x1FFE, 0x0FFF],
    ];
    for (ovsr, row) in (0..).zip(TABLE) {
        let mut b = bench(&[("PA2", VCC)]);
        b.set(reg::SQR[0], 2 << 6).enabled();
        for (ovss, expected) in (0..).zip(row) {
            // ALIGN and the offsets do nothing here.
            b.set(reg::CFGR, ALIGN).set(reg::OFR[0], OFFSET_EN | 2 << 25 | 100);
            b.set(reg::CFGR2, ROVSE | ovsr << 2 | ovss << 5).set(reg::CR, ADSTART);
            let start = b.cycle();
            assert_eq!(b.until_flag(EOC), start + 3 + 19 * (2 << ovsr));
            assert_eq!(b.read(reg::DR), expected, "{ovsr} {ovss}");
        }
    }
}

/// RM section 12.3.25.5: EOSMP is set after each sampling, and EOC and EOS with
/// the result. The injected group has JOVSE of its own.
#[test]
fn either_group_is_oversampled() {
    let mut b = one_volt();
    b.set(reg::SQR[0], 2 << 6).set(reg::CFGR2, ROVSE | JOVSE | 1 << 2);
    b.set(reg::JSQR, jsqr(&[2, 2]) | 0b01 << 6).set(reg::CFGR, 1 << 3);
    b.trgo_is_cen();
    b.enabled().set(reg::CR, ADSTART);
    b.until_flag(EOSMP);
    assert_eq!(b.read(reg::ISR), EOSMP);
    // The conversions are of 10 bits.
    b.until_flag(EOC);
    assert_eq!((b.read(reg::DR), b.read(reg::ISR)), (4 * 310, EOSMP | EOS));
    b.set(reg::ISR, EOSMP | EOS).set(reg::CR, JADSTART);
    b.trgo();
    b.until_flag(JEOS);
    assert_eq!([b.read(reg::JDR[0]), b.read(reg::JDR[1])], [4 * 310; 2]);
}

/// RM section 12.3.25.2: the watchdog compares bits 15 to 4 of the result with
/// the whole thresholds.
#[test]
fn the_watchdog_compares_the_upper_bits_of_the_sum() {
    // Sixteen times 1241 is 0x4D90.
    for (high, is_outside) in [(0x4D9, false), (0x4D8, true)] {
        let mut b = one_volt();
        b.set(reg::CFGR, AWDEN).set(reg::TR, high << 16).set(reg::CFGR2, ROVSE | 3 << 2);
        assert_eq!(b.converted(2), 0x4D90);
        assert_eq!(b.read(reg::ISR) & AWD != 0, is_outside);
    }
}

/// RM section 12.3.22.3: "the gain calculation is performed after the
/// accumulation and right shift operation".
#[test]
fn the_gain_comes_after_the_shift() {
    let mut b = one_volt();
    b.set(reg::GCOMP, 0x1800).set(reg::CFGR2, GCOMP | ROVSE | 1 << 2 | 2 << 5);
    // 1241 × 1.5 is 1861.5.
    assert_eq!(b.converted(2), 1862);
    b.set(reg::CFGR2, GCOMP | ROVSE | 7 << 2).set(reg::CR, ADSTART);
    assert!(b.stops_within(10_000).contains("above 16 bits with GCOMP"));
}

/// RM section 12.3.25.3: with TROVS each conversion needs a trigger of its own,
/// and EOC comes with the last.
#[test]
fn trovs_converts_once_for_each_trigger() {
    let mut b = one_volt();
    b.trgo_is_cen();
    b.set(reg::SQR[0], 2 << 6).set(reg::CFGR, 0b01 << 10);
    b.set(reg::CFGR2, ROVSE | TROVS | 1 << 2).enabled().set(reg::CR, ADSTART);
    for _ in 0..3 {
        b.trgo();
        b.until_flag(EOSMP);
        b.set(reg::ISR, EOSMP).go_on(100);
        assert_eq!(b.read(reg::ISR), 0);
    }
    b.trgo();
    b.until_flag(EOC);
    assert_eq!(b.read(reg::DR), 4 * ONE_VOLT);
}

/// RM sections 12.3.25.3 and 12.3.25.9.
#[test]
fn the_oversamplers_modes_exclude_each_other() {
    for (cfgr, cfgr2, what) in [
        (0, TROVS | ROVSE, "TROVS"),
        (0b01 << 10, TROVS, "TROVS"),
        (0b01 << 10, TROVS | ROVSE | JOVSE, "TROVS"),
        (0b01 << 10 | CONT, TROVS | ROVSE, "CONT"),
        (JAUTO, ROVSE, "JAUTO"),
        (JAUTO, JOVSE, "JAUTO"),
    ] {
        let mut b = one_volt();
        b.set(reg::CFGR, cfgr).set(reg::CFGR2, cfgr2).set(reg::SQR[0], 2 << 6).enabled();
        let fault = b.refused(reg::CR, ADSTART);
        assert!(fault.contains(what), "{cfgr:#x} {cfgr2:#x}: {fault}");
    }
}

/// RM section 12.3.25.5 and figure 12-23: after injected conversions the sum
/// goes on, or with ROVSM starts over. Section 12.3.25.7: with JOVSE it always
/// does.
#[test]
fn an_injected_sequence_interrupts_the_oversampling() {
    for (cfgr2, conversions) in [(0, 2), (ROVSM, 4), (JOVSE, 4)] {
        let mut b = one_volt();
        b.trgo_is_cen();
        b.set(reg::SQR[0], 2 << 6).set(reg::JSQR, jsqr(&[2]) | 0b01 << 6);
        b.set(reg::CFGR2, ROVSE | cfgr2 | 1 << 2).enabled();
        b.set(reg::CR, JADSTART).set(reg::CR, ADSTART);
        // During the third conversion.
        b.go_on(3 + 2 * 19 + 5);
        b.trgo();
        let injected = b.until_flag(JEOS);
        let done = b.until_flag(EOC);
        assert_eq!(done, injected + 19 * conversions, "{cfgr2:#x}");
        assert_eq!(b.read(reg::DR), 4 * ONE_VOLT);
    }
}

/// RM section 12.3.25.8 and figure 12-25: with TROVS an injected start drops
/// the conversion under way and the sum, and a trigger during the injected
/// conversions is lost.
#[test]
fn an_injected_start_restarts_the_triggered_oversampling() {
    let mut b = one_volt();
    b.trgo_is_cen();
    b.put(0x4000_0404, 0b001 << 4); // TIM3_CR2: TRGO is CEN
    b.set(reg::SQR[0], 2 << 6).set(reg::CFGR, 0b01 << 10);
    b.set(reg::JSQR, jsqr(&[2, 2]) | 8 << 2 | 0b01 << 6);
    b.set(reg::CFGR2, ROVSE | TROVS).enabled().set(reg::CR, ADSTART | JADSTART);
    b.trgo();
    b.go_on(40);
    b.trgo();
    b.go_on(5).put(0x4000_0400, 1);
    b.go_on(10);
    b.trgo();
    b.until_flag(JEOS);
    b.go_on(100);
    assert_eq!(b.read(reg::ISR) & EOC, 0);
    b.trgo();
    b.go_on(40);
    assert_eq!(b.read(reg::ISR) & EOC, 0);
    b.trgo();
    b.until_flag(EOC);
    assert_eq!(b.read(reg::DR), 2 * ONE_VOLT);
}

/// RM section 12.3.25.9 and figure 12-26: with JAUTO the oversampled injected
/// channels follow the oversampled regular ones.
#[test]
fn jauto_oversamples_both_groups() {
    let mut b = bench(&[("PA2", 1.0), ("PA3", 0.5)]);
    b.set(reg::SQR[0], 2 << 6).set(reg::JSQR, jsqr(&[3, 2])).set(reg::CFGR, JAUTO);
    b.set(reg::CFGR2, ROVSE | JOVSE | 1 << 2).enabled().set(reg::CR, ADSTART);
    let start = b.cycle();
    assert_eq!(b.until_flag(JEOS), start + FIRST + 11 * 19);
    assert_eq!(b.read(reg::DR), 4 * ONE_VOLT);
    let injected = [b.read(reg::JDR[0]), b.read(reg::JDR[1])];
    assert_eq!(injected, [4 * scaled(0.5, VCC), 4 * ONE_VOLT]);
}

// ---- errata ----

/// AN1112 V1.1 section 3.2: an injected sequence must not be started by
/// software in single conversions or with DISCEN. Nor may AUTDLY be on with
/// DISCEN.
#[test]
fn an_injected_start_that_an1112_rules_out_is_a_finding() {
    for (cfgr, trigger, findings) in [
        (0, 0, 1),
        (DISCEN, 0, 1),
        (CONT, 0, 0),
        (0, 0b01 << 6, 0),
        (DISCEN, 0b01 << 6, 0),
        (DISCEN | AUTDLY, 0b01 << 6, 1),
    ] {
        let mut b = one_volt().allowing(&[FindingKind::Erratum]);
        b.set(reg::CFGR, cfgr).set(reg::JSQR, jsqr(&[2]) | trigger).enabled();
        b.set(reg::CR, JADSTART);
        assert_eq!(b.found(), vec![FindingKind::Erratum; findings], "{cfgr:#x} {trigger:#x}");
    }
}

/// The same: with AUTDLY, JEOS has to be cleared before the next start.
#[test]
fn jadstart_with_autdly_waits_for_jeos_to_be_cleared() {
    let mut b = one_volt().allowing(&[FindingKind::Erratum]);
    b.set(reg::CFGR, CONT | AUTDLY).set(reg::JSQR, jsqr(&[2])).enabled();
    b.set(reg::CR, JADSTART);
    b.until_flag(JEOS);
    assert_eq!(b.found(), []);
    b.set(reg::CR, JADSTART);
    assert_eq!(b.found(), [FindingKind::Erratum]);
    b.set(reg::ISR, JEOS).set(reg::CR, JADSTART);
    b.until_flag(JEOS);
    assert_eq!(b.found().len(), 1);
}
