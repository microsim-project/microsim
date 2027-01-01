//! Tests of the PY32F032's ADC against the PY32F032 Reference Manual (Chinese)
//! V0.3 ("RM") and the PY32F032 Datasheet V0.11 ("DS"), on
//! [`crate::testing`]'s bench.
//!
//! The chip is on 3.3 V. HCLK and PCLK run at 8 MHz, so a cycle is 125 ns. The
//! ADC's clock is PCLK unless the test says otherwise, so a conversion with the
//! shortest sampling takes 15 cycles.

use std::ops::{Deref, DerefMut};

use super::*;
use crate::py32f032::{Config, device};
use crate::testing::{Bench, RCC_AHBENR, RCC_CFGR};

const ADC: u32 = 0x4001_2400;
const RCC_APBENR2: u32 = 0x4002_1040;
const RCC_APBRSTR2: u32 = 0x4002_1030;
const SYSCFG_CFGR3: u32 = 0x4001_0008;
const DMA1: u32 = 0x4002_0000;
const TIM1: u32 = 0x4001_2C00;
const VREFBUF_CR: u32 = 0x4001_0800;
const BUFFER: u32 = 0x2000_0200;
/// In RCC_APBENR2: SYSCFG, TIM1, the ADC and VREFBUF. RM section 8.7.15.
const CLOCKS: u32 = 1 << 0 | 1 << 11 | 1 << 20 | 1 << 26;
/// The ADC's interrupt. RM section 12.1.3.
const IRQ: u32 = 8;
/// In ADC_IER. RM section 14.4.2.
const EOCIE: u32 = EOC;
/// In ADC_CALFACT. RM section 14.4.16.
const WRVLD: u32 = 1 << 14;
const RDVLD: u32 = 1 << 15;
/// EXTSEL and JEXTSEL. RM sections 14.4.4 and 14.4.14.
const EXTSEL_TIM3_TRGO: u32 = 8 << 5;
const JEXTSEL_TIM3_TRGO: u32 = 8 << 2;
/// VCC, in volts.
const VCC: f64 = 3.3;
/// Cycles from a start to the sampling with PCLK as the clock: table 14-1.
const LATENCY: u64 = 3;
/// Those of a conversion with the shortest sampling.
const CONVERSION: u64 = 15;
/// Those of tSTAB, 3 µs.
const TSTAB: u64 = 24;

struct Adc(Bench);

impl Deref for Adc {
    type Target = Bench;

    fn deref(&self) -> &Bench {
        &self.0
    }
}

impl DerefMut for Adc {
    fn deref_mut(&mut self) -> &mut Bench {
        &mut self.0
    }
}

/// The bench with the ADC clocked by PCLK, from cycle 100.
fn bench_with(config: Config) -> Adc {
    let mut b = Bench::with(config, ADC).enable(RCC_APBENR2, CLOCKS);
    b.mcu.volts_set(VCC);
    b.at(100).set(reg::CCR, CKMODE_PCLK);
    Adc(b)
}

fn bench() -> Adc {
    bench_with(Config::new(device()))
}

/// The same with a source at the pin of each channel.
fn with_inputs(volts: &[(usize, f64)]) -> Adc {
    let mut b = bench();
    for &(channel, volts) in volts {
        b.source(channel, volts);
    }
    b
}

/// One with 0.1 V for each channel's number and one more on channels 0 to 7.
fn with_steps() -> Adc {
    with_inputs(&std::array::from_fn::<_, 8, _>(|channel| (channel, step(channel))))
}

fn step(channel: usize) -> f64 {
    0.1 * (channel + 1) as f64
}

/// The code of [`step`].
fn stepped(channel: usize) -> u32 {
    scaled(step(channel), VCC)
}

/// The code of `volts` with a full scale of `full`, by the formula of RM
/// section 14.3.24.
fn scaled(volts: f64, full: f64) -> u32 {
    (volts / full * 4095.0).round() as u32
}

/// ADC_SQR1 to ADC_SQR4 for `channels`.
fn sqr(channels: &[u32]) -> [u32; 4] {
    let mut sqr = [channels.len() as u32 - 1, 0, 0, 0];
    for (place, channel) in (1..).zip(channels) {
        sqr[place / 5] |= channel << (6 * (place % 5));
    }
    sqr
}

/// ADC_JSQR for `channels`.
fn jsqr(channels: &[u32]) -> u32 {
    let places = (0u32..).zip(channels);
    places
        .fold(channels.len() as u32 - 1, |bits, (place, channel)| bits | channel << (8 + 6 * place))
}

impl Adc {
    fn source(&mut self, channel: usize, volts: f64) {
        let (port, pin) = PINS[channel].unwrap();
        let (net, gnd) = (self.mcu.pad(&format!("P{port}{pin}")).unwrap(), self.mcu.rails.gnd);
        self.mcu.sim.source_add(net, gnd, volts);
    }

    #[track_caller]
    fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.0.set(offset, value);
        self
    }

    #[track_caller]
    fn at(&mut self, cycle: u64) -> &mut Self {
        self.0.at(cycle);
        self
    }

    fn cycle(&self) -> u64 {
        self.mcu.cycles()
    }

    #[track_caller]
    fn go_on(&mut self, cycles: u64) -> &mut Self {
        let later = self.cycle() + cycles;
        self.at(later);
        self
    }

    #[track_caller]
    fn put(&mut self, address: u32, value: u32) {
        self.mcu.write(address, Size::Word, value).unwrap();
    }

    #[track_caller]
    fn list(&mut self, channels: &[u32]) -> &mut Self {
        for (offset, value) in reg::SQR.into_iter().zip(sqr(channels)) {
            self.set(offset, value);
        }
        self
    }

    /// Set ADEN, wait for ADRDY and clear it.
    #[track_caller]
    fn enabled(&mut self) -> &mut Self {
        self.set(reg::CR, ADEN);
        self.go_on(TSTAB).set(reg::ISR, ADRDY);
        self
    }

    /// Set `bits` of ADC_CR. The cycle at which the sampling begins.
    #[track_caller]
    fn starts(&mut self, bits: u32) -> u64 {
        self.set(reg::CR, bits);
        self.cycle() + LATENCY
    }

    /// The flags set, less EOSMP.
    #[track_caller]
    fn flags(&mut self) -> u32 {
        self.read(reg::ISR) & !EOSMP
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

    /// Wait for the next regular result, and read it.
    #[track_caller]
    fn data(&mut self) -> u32 {
        self.until_flag(EOC);
        self.read(reg::DR)
    }

    /// Convert `channel` alone, from ADEN on.
    #[track_caller]
    fn converted(&mut self, channel: usize) -> u32 {
        self.list(&[channel as u32]).enabled();
        self.set(reg::CR, ADSTART);
        self.data()
    }

    /// Record findings of `kinds` instead of stopping at them.
    fn allowing(mut self, kinds: &[FindingKind]) -> Adc {
        for &kind in kinds {
            self.mcu.sim.allow(kind);
        }
        self
    }

    fn found(&self) -> Vec<FindingKind> {
        self.mcu.sim.findings().iter().map(|finding| finding.kind).collect()
    }

    fn stops_within(&mut self, cycles: u64) -> String {
        let later = self.mcu.time_of_cycle(self.cycle() + cycles);
        self.mcu.advance_to(later).unwrap_err().to_string()
    }

    /// Have TRGO of TIM1 follow its CEN, MMS 001: RM section 17.4.2.
    fn trgo_is_cen(&mut self) {
        self.put(TIM1 + 0x04, 0b001 << 4);
    }

    /// Set or clear CEN of TIM1, for an edge of TRGO.
    fn trgo(&mut self, high: bool) {
        self.put(TIM1, high.into());
    }

    /// Have the DMA's first channel move `count` results as half-words.
    fn dma(&mut self, count: u32, circular: bool) {
        self.or(RCC_AHBENR, 1);
        // PINC and MINC have the memory's in bit 10, and the sizes in 13:12 and
        // 15:14: RM section 11.5.
        let ccr = 1 << 10 | 0b0101 << 12 | u32::from(circular) << 6;
        self.put(SYSCFG_CFGR3, 0x3F_3F00);
        for (offset, value) in
            [(0x0C, count), (0x10, ADC + reg::DR), (0x14, BUFFER), (0x08, ccr), (0x08, ccr | 1)]
        {
            self.put(DMA1 + offset, value);
        }
    }

    fn buffered<const N: usize>(&mut self) -> [u32; N] {
        std::array::from_fn(|index| {
            self.mcu.read(BUFFER + 2 * index as u32, Size::Half).expect("it is memory")
        })
    }
}

// ---- registers ----

/// RM sections 14.4.1 to 14.4.17.
#[test]
fn the_registers_have_their_reset_values() {
    let mut b = bench();
    b.set(reg::CCR, 0);
    for register in REGISTERS {
        assert_eq!(Some(b.read(register.offset)), register.reset, "{}", register.name);
    }
}

/// RM sections 14.4.1 to 14.4.17.
#[test]
fn reserved_bits_and_values_are_refused() {
    let mut b = bench();
    for (offset, value) in [
        (reg::IER, 1 << 8),
        (reg::CR, 1 << 6),
        (reg::CFGR, 1 << 2),
        (reg::CFGR, 1 << 9),
        (reg::CFGR, 1 << 21),
        (reg::CFGR2, 1),
        (reg::CFGR2, 6 << 28),
        (reg::SMPR[0], 1 << 30),
        (reg::SMPR[1], 1 << 15),
        (reg::TR, 1 << 15),
        (reg::SQR[0], 1 << 4),
        (reg::SQR[3], 1 << 12),
        (reg::CCR, 1),
        (reg::CCR, 12 << 18),
    ] {
        let fault = b.refused(offset, value);
        assert!(fault.contains("reserved bit or value"), "{offset:#x}: {fault}");
    }
    for value in [RDVLD, WRVLD | 2 << 9] {
        assert!(b.refused(reg::CALFACT, value).contains("calibration factors"));
    }
}

/// RM sections 14.4.2 to 14.4.14: "software may only write these bits with
/// ADSTART=0", with JADSTART=0, or with both. Section 14.3.5 has ADC_TR and
/// ADC_JSQR change during conversions, which their registers rule out.
#[test]
fn the_start_bits_lock_the_settings_of_their_groups() {
    const BOTH: [bool; 2] = [true, true];
    let cases = [
        (reg::IER, EOCIE, [true, false]),
        (reg::IER, JEOS, [false, true]),
        (reg::IER, AWD, BOTH),
        (reg::IER, EOCAL, [false, false]),
        (reg::CFGR, CONT, [true, false]),
        (reg::CFGR, AWDEN, [true, false]),
        (reg::CFGR, JAWDEN, [false, true]),
        (reg::CFGR, JDISCEN, [false, true]),
        (reg::CFGR, ALIGN, BOTH),
        (reg::CFGR, RES, BOTH),
        (reg::CFGR, DMAEN, BOTH),
        (reg::SMPR[0], 1, BOTH),
        (reg::TR, 1, BOTH),
        (reg::SQR[1], 1, [true, false]),
        (reg::JSQR, JEXTEN | 1 << 8, [false, true]),
    ];
    for (offset, change, locks) in cases {
        for (start, is_locked) in [ADSTART, JADSTART].into_iter().zip(locks) {
            let mut b = bench();
            b.set(reg::CFGR, EXTEN).set(reg::JSQR, JEXTEN);
            b.enabled().set(reg::CR, start);
            let value = b.read(offset) ^ change;
            let result = b.mcu.write(ADC + offset, Size::Word, value);
            assert_eq!(result.is_err(), is_locked, "{offset:#x} {change:#x} {start:#x}");
        }
    }
}

/// RM section 14.4.17: ADC_CCR may only be written with ADEN and ADCAL clear.
#[test]
fn ccr_is_locked_while_the_adc_is_on() {
    let mut b = bench();
    b.enabled();
    assert!(b.refused(reg::CCR, CKMODE_PCLK | TSEN).contains("ADC_CCR"));
    let mut b = bench();
    b.set(reg::CR, ADCAL);
    assert!(b.refused(reg::CCR, CKMODE_PCLK_2).contains("ADC_CCR"));
}

// ---- power and calibration ----

/// RM section 14.3.4.1: "after the ADC's start-up time, ADRDY is set". DS table
/// 5-26: tSTAB is 3 µs at most.
#[test]
fn adrdy_is_set_tstab_after_aden() {
    let mut b = bench();
    b.set(reg::IER, ADRDY).set(reg::CR, ADEN);
    assert_eq!(b.read(reg::CR), ADEN);
    b.go_on(TSTAB - 1);
    assert_eq!(b.read(reg::ISR), 0);
    b.go_on(1);
    assert_eq!(b.read(reg::ISR), ADRDY);
    b.go_on(1);
    assert!(b.requests(IRQ));
    b.set(reg::ISR, ADRDY);
    assert_eq!(b.read(reg::ISR), 0);
}

/// RM section 14.3.4.1 has firmware wait for ADRDY.
#[test]
fn a_start_before_adrdy_waits_for_it_and_is_reported() {
    let mut b = with_inputs(&[(0, 1.0)]).allowing(&[FindingKind::Busy]);
    b.set(reg::CR, ADEN);
    let ready = b.cycle() + TSTAB;
    b.go_on(4).set(reg::CR, ADSTART);
    assert_eq!(b.until_flag(EOC), ready + LATENCY + CONVERSION);
    assert_eq!(b.read(reg::DR), scaled(1.0, VCC));
    assert_eq!(b.found(), [FindingKind::Busy]);
}

/// RM section 14.3.4.2: ADDIS clears ADEN, and itself.
#[test]
fn addis_disables_the_adc() {
    let mut b = bench();
    b.enabled().set(reg::CR, ADDIS);
    assert_eq!(b.read(reg::CR), 0);
    assert!(b.refused(reg::CR, ADSTART).contains("with ADEN clear"));
    // Section 14.4.3: ADDIS only with ADEN set and no conversion under way.
    assert!(bench().refused(reg::CR, ADDIS).contains("ADDIS"));
    let mut b = bench();
    b.enabled().set(reg::CR, ADSTART);
    assert!(b.refused(reg::CR, ADDIS).contains("ADDIS"));
}

/// RM section 14.4.3: "the interval between clearing ADEN and setting it again
/// is 4 cycles of ADC_CLK".
#[test]
fn aden_waits_four_cycles_after_addis() {
    let mut b = bench();
    b.set(reg::CCR, CKMODE_PCLK_2).enabled().set(reg::CR, ADDIS);
    b.go_on(7);
    assert!(b.refused(reg::CR, ADEN).contains("four cycles"));
    b.go_on(1).set(reg::CR, ADEN);
    assert_eq!(b.read(reg::CR), ADEN);
}

/// RM section 14.3.2, and section 14.4.5 for CALNUM. DS table 5-26: tCAL is 192
/// cycles of the ADC's clock.
#[test]
fn a_calibration_takes_192_cycles_for_each_time_of_calnum() {
    for (calnum, times) in [(0, 1), (1, 2), (2, 4), (3, 8), (4, 16), (5, 32)] {
        for (ckmode, divider) in [(CKMODE_PCLK, 1), (CKMODE_PCLK_2, 2)] {
            let mut b = bench();
            b.set(reg::CCR, ckmode).set(reg::CFGR2, calnum << 28).set(reg::IER, EOCAL);
            b.set(reg::CR, ADCAL).go_on(192 * times * divider - 1);
            assert_eq!((b.read(reg::CR), b.read(reg::ISR)), (ADCAL, 0));
            b.go_on(1);
            assert_eq!((b.read(reg::CR), b.read(reg::ISR)), (0, EOCAL));
            assert_eq!(b.read(reg::CALFACT), OFFSUC | CAPSUC);
            b.go_on(1);
            assert!(b.requests(IRQ));
        }
    }
}

/// RM section 14.4.16: OFFSUC and CAPSUC are cleared by writing 1. Section
/// 14.4.3: RSTCAL "is cleared once the calibration registers are initialised".
#[test]
fn the_status_of_a_calibration_can_be_cleared() {
    let mut b = bench();
    b.set(reg::CR, ADCAL).go_on(192).set(reg::CALFACT, OFFSUC);
    assert_eq!(b.read(reg::CALFACT), CAPSUC);
    b.set(reg::CR, RSTCAL);
    assert_eq!((b.read(reg::CR), b.read(reg::CALFACT)), (0, 0));
}

/// RM section 14.3.2: "ADCAL can only be set with ADEN=0". HAL, ADC_Enable:
/// ADEN "is reset by the calibration logic" within four cycles after a
/// calibration.
#[test]
fn aden_does_not_mix_with_a_calibration() {
    let mut b = bench();
    b.set(reg::CR, ADCAL);
    assert!(b.refused(reg::CR, ADEN).contains("during a calibration"));
    b.go_on(192 + 3).set(reg::CR, ADEN);
    assert_eq!(b.read(reg::CR), 0);
    b.go_on(1).set(reg::CR, ADEN);
    assert_eq!(b.read(reg::CR), ADEN);
    assert!(b.refused(reg::CR, ADCAL).contains("ADEN set"));
}

// ---- the clock ----

/// RM table 14-1: 3, 2.75 and 2.625 cycles of the ADC's clock pass from a
/// trigger to the sampling, with PCLK divided by 1, 2 and 4.
#[test]
fn the_sampling_begins_after_the_latency_of_the_clock() {
    for (ckmode, divider, halves) in
        [(CKMODE_PCLK, 1, 6), (CKMODE_PCLK_2, 2, 11), (CKMODE_PCLK_4, 4, 21)]
    {
        let mut b = with_inputs(&[(0, 1.0)]).allowing(&[FindingKind::ClockFrequency]);
        b.set(reg::CCR, ckmode).enabled().set(reg::CR, ADSTART);
        let start = b.cycle();
        // The sampling takes 2.5 cycles.
        let sampled = (halves + 5 * divider) as f64 / 2.0;
        assert_eq!(b.until_flag(EOSMP), start + sampled.ceil() as u64, "/{divider}");
        let done = (halves + 30 * divider) as f64 / 2.0;
        assert_eq!(b.until_flag(EOC), start + done.ceil() as u64, "/{divider}");
    }
}

/// RM section 14.4.17: with CKMODE 00 the clock is SYSCLK divided by PRESC.
/// HPRE does not divide it.
#[test]
fn presc_divides_the_clock_of_rcc() {
    let dividers = [1, 2, 4, 6, 8, 10, 12, 16, 32, 64, 128, 256];
    for (presc, divider) in (0..).zip(dividers) {
        let mut b = with_inputs(&[(0, 1.0)]).allowing(&[FindingKind::ClockFrequency]);
        b.set(reg::CCR, presc << 18).enabled().set(reg::CR, ADSTART);
        let start = b.cycle();
        assert_eq!(b.until_flag(EOC), start + 18 * divider, "/{divider}");
    }
    let mut b = with_inputs(&[(0, 1.0)]).allowing(&[FindingKind::ClockFrequency]);
    b.put(RCC_CFGR, 0b1000 << 8); // HPRE: HCLK is SYSCLK / 2
    b.go_on(4).set(reg::CCR, 2 << 18).enabled().set(reg::CR, ADSTART);
    let start = b.cycle();
    assert_eq!(b.until_flag(EOC), start + 18 * 4 / 2);
}

/// DS table 5-26: 4 MHz to 8, 16 or 48 MHz by VCC, or up to 2 MHz on VREFBUF.
#[test]
fn a_clock_outside_its_range_is_a_finding() {
    let runs = |ccr: u32, vcc| {
        let mut b = bench().allowing(&[FindingKind::ClockFrequency]);
        b.mcu.volts_set(vcc);
        b.put(VREFBUF_CR, vrefbuf::EN | 1);
        b.go_on(4000).set(reg::CCR, ccr).set(reg::CR, ADEN);
        b.found()
    };
    for (ccr, vcc, is_bad) in [
        (CKMODE_PCLK, VCC, false),
        (CKMODE_PCLK, 1.8, false),
        (CKMODE_PCLK_2, VCC, false),
        (CKMODE_PCLK_4, VCC, true),
        (CKMODE_PCLK_4 | VREFSEL, VCC, false),
        (CKMODE_PCLK_2 | VREFSEL, VCC, true),
    ] {
        let expected = if is_bad { vec![FindingKind::ClockFrequency] } else { vec![] };
        assert_eq!(runs(ccr, vcc), expected, "{ccr:#x} at {vcc} V");
    }
    // 1.7 V is the least VCC. The pull-up of NRST is slower than its fall.
    let mut b = bench().allowing(&[FindingKind::UnknownInput, FindingKind::SupplyRange]);
    b.mcu.volts_set(1.6);
    let fault = b.refused(reg::CR, ADEN);
    assert!(fault.contains("below 1.7 V"), "{fault}");
}

/// RM section 14.3.6: with the ADC's clock from 4 times PCLK it does not work.
/// From 3 times it converts to 12 bits, from 2 times to 12 or 10, both with a
/// sampling above 6.5 cycles, and above PCLK not to 6 bits.
#[test]
fn a_clock_faster_than_pclk_limits_the_sampling_and_the_resolution() {
    for (ppre, times) in [(0b000, 1), (0b100, 2), (0b101, 4)] {
        for (smp, res) in [(0, 0), (1, 0), (2, 0), (2, 1), (2, 2), (2, 3), (0, 2)] {
            let is_allowed = match times {
                1 => res < 3,
                2 => smp > 1 && res < 2,
                _ => false,
            };
            let mut b = with_inputs(&[(0, 1.0)]);
            b.put(RCC_CFGR, ppre << 12);
            b.set(reg::CCR, 0).set(reg::SMPR[0], smp).set(reg::CFGR, res << 3).enabled();
            let result = b.mcu.write(ADC + reg::CR, Size::Word, ADSTART);
            assert_eq!(result.is_ok(), is_allowed, "{times} times, SMP {smp}, RES {res}");
        }
    }
}

/// RM section 14.3.6: PCLK as the clock needs a duty cycle of 50 %, and "HPRE
/// and PPRE not dividing".
#[test]
fn pclk_itself_needs_the_prescalers_at_1() {
    for cfgr in [0b100 << 12, 0b1000 << 8] {
        let mut b = bench();
        b.put(RCC_CFGR, cfgr);
        assert!(b.go_on(4).refused(reg::CR, ADEN).contains("HPRE or PPRE"));
    }
}

// ---- results ----

/// RM section 14.3.21.1: where each resolution and alignment has the data.
#[test]
fn the_result_is_cut_and_aligned() {
    let code = scaled(2.0, VCC);
    for (res, right, left) in [
        (0, code, code << 4),
        (1, code >> 2, code >> 2 << 6),
        (2, code >> 4, code >> 4 << 8),
        (3, code >> 6, code >> 6 << 2),
    ] {
        for (align, expected) in [(0, right), (ALIGN, left)] {
            let mut b = with_inputs(&[(1, 2.0)]);
            b.set(reg::CCR, CKMODE_PCLK_2).set(reg::CFGR, res << 3 | align);
            b.set(reg::JSQR, jsqr(&[1]));
            assert_eq!(b.converted(1), expected, "RES {res}");
            b.set(reg::CR, JADSTART);
            b.until_flag(JEOC);
            assert_eq!(b.read(reg::JDR[0]), expected, "RES {res}");
        }
    }
}

/// RM section 14.3.8: SMPx is 2.5 to 640.5 cycles. Section 14.3.17: the
/// conversion takes 12.5, 10.5, 8.5 or 6.5 more.
#[test]
fn a_conversion_takes_the_sampling_and_the_bits() {
    let samplings = [5, 13, 25, 49, 95, 185, 495, 1281];
    for (smp, sampling) in (0..).zip(samplings) {
        for (res, converting) in (0..).zip([25, 21, 17, 13]) {
            for channel in [3, 9] {
                let mut b = with_inputs(&[(channel, 1.0)]);
                // PCLK / 2, so that a half cycle is one of HCLK.
                b.set(reg::CCR, CKMODE_PCLK_2).set(reg::CFGR, res << 3);
                b.set(reg::SMPR[0], smp << (3 * channel)).list(&[channel as u32]).enabled();
                b.set(reg::CR, ADSTART);
                // The latency is 5.5 cycles of HCLK.
                let start = b.cycle();
                assert_eq!(b.until_flag(EOSMP), start + (11 + 2 * sampling as u64).div_ceil(2));
                let halves = 11 + 2 * (sampling + converting);
                assert_eq!(b.until_flag(EOC), start + (halves as u64).div_ceil(2));
            }
        }
    }
}

/// RM section 14.4.9: channels 0 to 7 are PA0 to PA7, and 8 and 9 PB0 and PB1.
#[test]
fn channels_0_to_9_are_pins() {
    for (channel, pad) in
        ["PA0", "PA1", "PA2", "PA3", "PA4", "PA5", "PA6", "PA7", "PB0", "PB1"].iter().enumerate()
    {
        let mut b = bench();
        let (net, gnd) = (b.mcu.pad(pad).unwrap(), b.mcu.rails.gnd);
        b.mcu.sim.source_add(net, gnd, 1.2);
        assert_eq!(b.converted(channel), scaled(1.2, VCC), "{pad}");
    }
    let mut b = bench();
    b.list(&[15]).enabled();
    assert!(b.refused(reg::CR, ADSTART).contains("reserved channel"));
}

/// A floating pin has no voltage, and what the ADC makes of it is luck.
#[test]
fn a_floating_pin_is_a_finding() {
    let mut b = bench().allowing(&[FindingKind::FloatingInput, FindingKind::UndefinedRegister]);
    b.converted(0);
    assert_eq!(b.found(), [FindingKind::FloatingInput, FindingKind::UndefinedRegister]);
}

/// The bench for a channel inside the chip, sampled for 247.5 cycles of 4 MHz,
/// 62 µs, after 200 µs for the sources to start.
fn internal(config: Config, bits: u32) -> Adc {
    let mut b = bench_with(config);
    b.set(reg::CCR, CKMODE_PCLK_2 | bits).set(reg::SMPR[1], 0x6DB6).go_on(1600);
    b
}

/// RM section 14.4.9: channel 10 is the temperature sensor, 11 VREFINT and 12 a
/// third of VCC. DS tables 5-32 and 5-33: 0.76 V at 30 °C and 2.5 mV for each
/// degree, and 1.2 V.
#[test]
fn channels_10_to_12_are_inside_the_chip() {
    for (celsius, volts) in [(30.0, 0.76), (85.0, 0.8975), (-10.0, 0.66)] {
        let mut b = internal(Config::new(device()).temperature(celsius), TSEN);
        assert_eq!(b.converted(10), scaled(volts, VCC), "{celsius} °C");
    }
    let mut b = internal(Config::new(device()), VREFINT_EN);
    assert_eq!(b.converted(11), scaled(1.2, VCC));
    let mut b = internal(Config::new(device()), 0);
    assert_eq!(b.converted(12), 1365);
    assert_eq!(b.found(), []);
}

/// RM section 14.4.17: TSEN enables the sensor and VREFINT_EN the reference.
#[test]
fn the_sensor_and_vrefint_need_their_enables() {
    for (channel, bits, what) in [(10, VREFINT_EN, "TSEN"), (11, TSEN, "VREFINT_EN")] {
        let mut b = internal(Config::new(device()).temperature(30.0), bits);
        b.list(&[channel]).enabled();
        assert!(b.refused(reg::CR, ADSTART).contains(what));
    }
    let mut b = internal(Config::new(device()), TSEN);
    b.list(&[10]).enabled().set(reg::CR, ADSTART);
    assert!(b.stops_within(1000).contains("without a temperature"));
}

/// DS table 5-26: 20 µs is the least sampling time of the channels inside the
/// chip. Tables 5-32 and 5-33: the sensor takes up to 120 µs to start, and
/// VREFINT 15 µs.
#[test]
fn a_hasty_conversion_inside_the_chip_is_a_finding() {
    // SMP 101 is 92.5 cycles, 23 µs at 4 MHz, and 100 is 47.5, 12 µs.
    for (smp, expected) in [(0b101, vec![]), (0b100, vec![FindingKind::SetupTime])] {
        for channel in [10, 11, 12] {
            let mut b = internal(Config::new(device()).temperature(30.0), TSEN | VREFINT_EN)
                .allowing(&[FindingKind::SetupTime]);
            b.set(reg::SMPR[1], smp << (3 * (channel - 10)));
            b.converted(channel);
            assert_eq!(b.found(), expected, "channel {channel}");
        }
    }
    for (cycles, expected) in [(960, vec![]), (0, vec![FindingKind::SetupTime])] {
        let mut b =
            bench_with(Config::new(device()).temperature(30.0)).allowing(&[FindingKind::SetupTime]);
        // SMP 110 samples for 31 µs, from 3 µs after TSEN.
        b.set(reg::CCR, CKMODE_PCLK | TSEN).set(reg::SMPR[1], 0b110).go_on(cycles);
        b.converted(10);
        assert_eq!(b.found(), expected, "after {cycles}");
    }
    // The shortest sampling is too short in any case.
    for (cycles, found) in [(120, 1), (0, 2)] {
        let mut b = bench().allowing(&[FindingKind::SetupTime]);
        b.set(reg::CCR, CKMODE_PCLK | VREFINT_EN).go_on(cycles);
        b.converted(11);
        assert_eq!(b.found(), vec![FindingKind::SetupTime; found], "after {cycles}");
    }
}

/// RM section 14.4.17: VREFSEL has VREFBUF as the reference, with VREFBUF_EN,
/// and section 31.1.1 its voltage by VREFBUF_OUT_SEL. DS table 5-34: it takes
/// up to 450 µs to start.
#[test]
fn vrefsel_measures_against_vrefbuf() {
    for (select, full) in [(0, 1.024), (1, 1.5), (2, 2.048)] {
        let mut b = with_inputs(&[(0, 0.9)]).allowing(&[FindingKind::SetupTime]);
        b.put(VREFBUF_CR, vrefbuf::EN | select);
        b.set(reg::CCR, CKMODE_PCLK_4 | VREFSEL).go_on(3600);
        assert_eq!(b.converted(0), scaled(0.9, full), "{full} V");
        assert_eq!(b.found(), []);
        // A change of the voltage starts it over.
        b.put(VREFBUF_CR, vrefbuf::EN | ((select + 1) % 3));
        b.set(reg::CR, ADSTART);
        b.data();
        assert_eq!(b.found(), [FindingKind::SetupTime]);
    }
    let mut b = with_inputs(&[(0, 0.9)]);
    b.set(reg::CCR, CKMODE_PCLK_4 | VREFSEL).enabled().set(reg::CR, ADSTART);
    assert!(b.stops_within(200).contains("VREFBUF_EN clear"));
    let mut b = with_inputs(&[(0, 0.9)]);
    b.mcu.volts_set(2.0);
    b.put(VREFBUF_CR, vrefbuf::EN | 2);
    b.set(reg::CCR, CKMODE_PCLK_4 | VREFSEL).go_on(3600);
    b.enabled().set(reg::CR, ADSTART);
    assert!(b.stops_within(200).contains("no higher than it"));
}

/// RM table 4-4 and section 14.3.24, with the typical values of DS tables 5-32
/// to 5-34.
#[test]
fn the_factorys_words_have_the_measurements() {
    let mut b = bench();
    let words = FACTORY.map(|(address, _)| b.mcu.read(address, Size::Word).unwrap());
    assert_eq!(words, FACTORY.map(|(_, word)| word));
    assert_eq!(FACTORY[4].1, scaled(0.76, 3.3));
    assert_eq!(FACTORY[5].1, scaled(0.76 + 95.0 * 0.0025, 3.3));
}

// ---- the regular group ----

/// RM section 14.3.9: a start converts the sequence once. Each result sets EOC
/// and the last EOS, and then hardware clears ADSTART (section 14.3.13).
#[test]
fn a_start_converts_the_sequence_once() {
    // Section 14.3.7: "in the following order: ADC_IN3, ADC_IN8, ADC_IN2, …".
    let order = [3, 7, 2, 2, 0, 2, 2, 5, 1, 4, 6, 3, 0, 1, 7, 2];
    let mut b = with_steps();
    b.list(&order).enabled();
    let begin = b.starts(ADSTART);
    for (index, &channel) in (1..).zip(&order) {
        b.at(begin + index * CONVERSION - 1);
        assert_eq!((b.flags(), b.read(reg::CR)), (0, ADEN | ADSTART));
        b.go_on(1);
        let is_last = index == 16;
        assert_eq!(b.flags(), if is_last { EOC | EOS } else { EOC });
        assert_eq!(b.read(reg::DR), stepped(channel as usize));
        assert_eq!(b.flags() & EOC, 0, "a read of ADC_DR clears it");
        assert_eq!(b.read(reg::CR) & ADSTART == 0, is_last);
    }
    b.go_on(100);
    assert_eq!(b.flags(), EOS);
}

/// RM section 14.3.18: EOSMP is set at the end of the sampling, and software
/// clears the flags by writing 1.
#[test]
fn the_flags_are_cleared_by_writing_1() {
    let mut b = with_steps();
    b.enabled();
    let begin = b.starts(ADSTART);
    b.at(begin + 2);
    assert_eq!(b.read(reg::ISR), 0);
    b.at(begin + 3);
    assert_eq!(b.read(reg::ISR), EOSMP);
    b.at(begin + CONVERSION);
    assert_eq!(b.read(reg::ISR), EOSMP | EOC | EOS);
    for (flag, left) in [(EOSMP, EOC | EOS), (EOC, EOS), (EOS, 0)] {
        b.set(reg::ISR, flag);
        assert_eq!(b.read(reg::ISR), left);
    }
}

/// RM section 14.3.10: with CONT the sequence starts over, and ADSTART stays
/// set until ADSTP (section 14.3.13).
#[test]
fn cont_repeats_the_sequence() {
    let mut b = with_steps();
    b.set(reg::CFGR, CONT).list(&[1, 2]).enabled();
    let begin = b.starts(ADSTART);
    for index in 1..=5 {
        assert_eq!(b.until_flag(EOC), begin + index * CONVERSION);
        assert_eq!(b.read(reg::DR), stepped(if index % 2 == 1 { 1 } else { 2 }));
    }
    b.set(reg::CR, ADSTP);
    assert_eq!(b.read(reg::CR), ADEN);
    b.set(reg::ISR, EOS).go_on(100);
    assert_eq!(b.flags(), 0);
}

/// RM section 14.3.11.1: each start converts the next DISCNUM + 1 channels, and
/// the last part alone sets EOS. Section 14.3.13: ADSTART is cleared at the end
/// of each part.
#[test]
fn discen_converts_a_part_of_the_sequence_at_each_start() {
    let mut b = with_steps();
    b.set(reg::CFGR, DISCEN | 1 << 17).list(&[0, 3, 7]).enabled();
    for (channels, ends) in [(&[0, 3][..], false), (&[7], true), (&[0, 3], false)] {
        b.set(reg::CR, ADSTART);
        for &channel in channels {
            assert_eq!(b.data(), stepped(channel));
        }
        b.go_on(2 * CONVERSION);
        assert_eq!(b.read(reg::CR), ADEN);
        assert_eq!(b.flags(), if ends { EOS } else { 0 });
        b.set(reg::ISR, EOS);
    }
}

/// RM section 14.4.4: DISCEN and CONT "cannot both be set". Section 14.3.11.2:
/// discontinuous mode of both groups "has to be avoided", and with JAUTO.
#[test]
fn discontinuous_mode_does_not_mix() {
    for cfgr in [DISCEN | CONT, DISCEN | JDISCEN, DISCEN | JAUTO, JDISCEN | JAUTO] {
        let mut b = with_steps();
        b.set(reg::CFGR, cfgr).enabled();
        assert!(b.refused(reg::CR, ADSTART).contains("DISCEN"), "{cfgr:#x}");
    }
}

/// RM section 14.3.13: "ADSTART should not be set if EOC is still high".
#[test]
fn a_start_with_eoc_set_is_a_finding() {
    let mut b = with_steps().allowing(&[FindingKind::Busy]);
    b.enabled().set(reg::CR, ADSTART);
    b.go_on(30).set(reg::CR, ADSTART);
    assert_eq!(b.found(), [FindingKind::Busy]);
}

/// RM section 14.3.15: ADSTP drops the conversion, ADC_DR keeps its value, and
/// the next start begins the sequence again.
#[test]
fn adstp_stops_the_sequence() {
    let mut b = with_steps();
    b.list(&[1, 2, 3]).enabled();
    let begin = b.starts(ADSTART);
    b.at(begin + CONVERSION + 5);
    assert_eq!(b.data(), stepped(1));
    b.set(reg::CR, ADSTP).go_on(100);
    assert_eq!((b.flags(), b.read(reg::CR), b.read(reg::DR)), (0, ADEN, stepped(1)));
    b.set(reg::CR, ADSTART);
    assert_eq!(b.data(), stepped(1));
    b.set(reg::CR, ADSTP);
    // Section 14.4.3: ADSTP only with ADSTART set.
    assert!(b.refused(reg::CR, ADSTP).contains("ADSTP"));
    assert!(b.refused(reg::CR, JADSTP).contains("JADSTP"));
}

/// RM section 14.3.21.2: a result with EOC still set sets OVR. With OVRMOD
/// clear ADC_DR keeps the old one, and drops all until OVR is cleared. With it
/// set ADC_DR has the last.
#[test]
fn an_overrun_keeps_or_overwrites_the_result() {
    for (mode, first, second) in [(0, 1, 1), (OVRMOD, 2, 3)] {
        let mut b = with_steps();
        b.set(reg::CFGR, mode).list(&[1, 2, 3, 4]).enabled();
        let begin = b.starts(ADSTART);
        b.at(begin + CONVERSION);
        assert_eq!(b.flags(), EOC);
        b.at(begin + 2 * CONVERSION);
        assert_eq!(b.flags(), EOC | OVR);
        assert_eq!(b.read(reg::DR), stepped(first));
        b.at(begin + 3 * CONVERSION);
        assert_eq!(b.read(reg::DR), stepped(second));
        b.set(reg::ISR, OVR).at(begin + 4 * CONVERSION);
        assert_eq!(b.flags(), EOC | EOS);
        assert_eq!(b.read(reg::DR), stepped(4));
    }
}

// ---- triggers ----

/// RM sections 14.3.16 and 14.4.4: EXTEN selects rising edges, falling ones or
/// both, and ADSTART stays set for the next (section 14.3.13).
#[test]
fn an_edge_of_the_trigger_starts_the_sequence() {
    for exten in 1..=3 {
        let mut b = with_steps();
        b.trgo_is_cen();
        b.set(reg::CFGR, exten << 10).list(&[2]).enabled();
        b.set(reg::CR, ADSTART).go_on(50);
        for (high, starts) in [(true, exten & 1 != 0), (false, exten & 2 != 0)] {
            b.trgo(high);
            b.go_on(50);
            assert_eq!(b.flags(), if starts { EOC | EOS } else { 0 }, "EXTEN {exten}, {high}");
            assert_eq!(b.read(reg::CR), ADEN | ADSTART);
            b.set(reg::ISR, EOC | EOS);
        }
    }
}

/// RM table 14-1: "the delay is fixed", 3 cycles with PCLK.
#[test]
fn a_trigger_has_the_latency_of_a_start() {
    let mut b = with_steps();
    b.trgo_is_cen();
    b.set(reg::CFGR, 0b01 << 10).enabled().set(reg::CR, ADSTART);
    b.trgo(true);
    let net = b.mcu.nets().find("TIM1_TRGO").unwrap();
    b.until_flag(EOC);
    let edge = b.mcu.nets().history(net).iter().last().unwrap().0;
    let edge = (edge.as_ps() - b.mcu.time_of_cycle(0).as_ps()).div_ceil(125_000);
    assert_eq!(b.cycle(), edge + LATENCY + CONVERSION);
}

/// RM section 14.3.16: triggers during a conversion, and those with ADSTART or
/// JADSTART clear, are ignored.
#[test]
fn a_trigger_during_a_conversion_or_without_adstart_does_nothing() {
    let mut b = with_steps();
    b.trgo_is_cen();
    b.set(reg::CFGR, 0b11 << 10).list(&[1, 2]).enabled();
    b.trgo(true);
    b.go_on(50);
    assert_eq!(b.flags(), 0);
    b.set(reg::CR, ADSTART);
    b.trgo(false);
    b.go_on(10);
    b.trgo(true);
    assert_eq!([b.data(), b.data()], [stepped(1), stepped(2)]);
    b.set(reg::ISR, EOS).go_on(100);
    assert_eq!(b.flags(), 0);
}

/// RM sections 14.4.4 and 14.4.14: what the manual has as TIMx_CCy, and the
/// lines of EXTI, have no model, and 11 to 15 are reserved.
#[test]
fn triggers_without_a_model_are_refused() {
    let expected = |select| match select {
        1..=7 => "a timer's channel",
        9 | 10 => "EXTI's line 11 or 15",
        _ => "a reserved bit or value",
    };
    for select in (1..=7).chain(9..=15) {
        let mut b = with_steps();
        b.set(reg::CFGR, 0b01 << 10 | select << 5).enabled();
        assert!(b.refused(reg::CR, ADSTART).contains(expected(select)), "{select}");
        let mut b = with_steps();
        b.set(reg::JSQR, 0b01 << 6 | select << 2).enabled();
        assert!(b.refused(reg::CR, JADSTART).contains(expected(select)), "{select}");
    }
}

/// RM sections 14.4.4 and 14.4.14: 8 is TIM3_TRGO.
#[test]
fn tim3_triggers_either_group() {
    const TIM3: u32 = 0x4000_0400;
    let mut b = with_steps();
    b.or(0x4002_103C, 1 << 1); // TIM3EN in RCC_APBENR1
    b.put(TIM3 + 0x04, 0b001 << 4);
    b.set(reg::CFGR, 0b01 << 10 | EXTSEL_TIM3_TRGO);
    b.set(reg::JSQR, jsqr(&[2]) | 0b10 << 6 | JEXTSEL_TIM3_TRGO);
    b.list(&[1]).enabled().set(reg::CR, ADSTART | JADSTART);
    b.put(TIM3, 1);
    b.go_on(50);
    assert_eq!((b.flags(), b.read(reg::DR)), (EOC | EOS, stepped(1)));
    b.put(TIM3, 0);
    b.go_on(50);
    assert_eq!((b.flags(), b.read(reg::JDR[0])), (EOS | JEOC | JEOS, stepped(2)));
}

// ---- the injected group ----

/// RM sections 14.3.9 and 14.4.15: JADSTART converts the injected sequence into
/// ADC_JDR1 to ADC_JDR4. Each result sets JEOC, which a read of its register
/// clears, and the last JEOS. Hardware then clears JADSTART.
#[test]
fn jadstart_converts_the_injected_sequence() {
    let order = [4, 1, 6, 2];
    let mut b = with_steps();
    b.set(reg::JSQR, jsqr(&order)).enabled();
    let begin = b.starts(JADSTART);
    for (index, &channel) in (0..).zip(&order) {
        b.at(begin + (index + 1) * CONVERSION - 1);
        assert_eq!((b.flags(), b.read(reg::CR)), (0, ADEN | JADSTART));
        b.go_on(1);
        assert_eq!(b.flags(), if index == 3 { JEOC | JEOS } else { JEOC });
        assert_eq!(b.read(reg::JDR[index as usize]), stepped(channel as usize));
        assert_eq!(b.flags() & JEOC, 0);
    }
    assert_eq!(b.read(reg::CR), ADEN);
    b.set(reg::ISR, JEOS);
    assert_eq!(b.flags(), 0);
    // Section 14.4.3: a write to them does nothing.
    b.set(reg::JDR[0], 5);
    assert_eq!(b.read(reg::JDR[0]), stepped(4));
}

/// RM section 14.3.12.1: an injected start resets the regular conversion under
/// way, which begins again after the injected sequence.
#[test]
fn an_injected_start_interrupts_the_regular_sequence() {
    let mut b = with_steps();
    b.list(&[1, 2]).set(reg::JSQR, jsqr(&[5, 6])).enabled();
    let begin = b.starts(ADSTART);
    b.at(begin + CONVERSION + 4);
    assert_eq!(b.read(reg::DR), stepped(1));
    let injected = b.starts(JADSTART);
    assert_eq!(b.until_flag(JEOS), injected + 2 * CONVERSION);
    assert_eq!(b.flags() & (EOC | EOS), 0);
    assert_eq!([0, 1].map(|which| b.read(reg::JDR[which])), [stepped(5), stepped(6)]);
    assert_eq!(b.until_flag(EOS), injected + 3 * CONVERSION);
    assert_eq!(b.read(reg::DR), stepped(2));
}

/// RM section 14.3.12.1: a regular trigger during the injected sequence does
/// not interrupt it, "but the regular sequence is executed at its end".
#[test]
fn a_regular_trigger_waits_for_the_injected_sequence() {
    let mut b = with_steps();
    b.trgo_is_cen();
    b.set(reg::CFGR, 0b01 << 10).list(&[1]).set(reg::JSQR, jsqr(&[5, 6])).enabled();
    b.set(reg::CR, ADSTART);
    let injected = b.starts(JADSTART);
    b.go_on(8);
    b.trgo(true);
    assert_eq!(b.until_flag(EOC), injected + 3 * CONVERSION);
    assert_eq!(b.flags(), EOC | EOS | JEOC | JEOS);
}

/// RM section 14.3.11.2: with JDISCEN a start converts one channel, and the
/// last sets JEOS.
#[test]
fn jdiscen_converts_one_injected_channel_at_each_start() {
    let mut b = with_steps();
    b.set(reg::CFGR, JDISCEN).set(reg::JSQR, jsqr(&[1, 3, 7])).enabled();
    for (which, channel) in [(0, 1), (1, 3), (2, 7), (0, 1)] {
        b.set(reg::CR, JADSTART).go_on(50);
        assert_eq!(b.flags(), if which == 2 { JEOC | JEOS } else { JEOC });
        assert_eq!(b.read(reg::JDR[which]), stepped(channel));
        assert_eq!(b.read(reg::CR), ADEN);
        b.set(reg::ISR, JEOS);
    }
}

/// RM section 14.3.12.2: with JAUTO the injected channels follow the regular
/// ones, and with CONT the two repeat. ADSTP ends both.
#[test]
fn jauto_converts_the_injected_group_after_the_regular_one() {
    for cont in [0, CONT] {
        let mut b = with_steps();
        b.set(reg::CFGR, JAUTO | cont).list(&[1]).set(reg::JSQR, jsqr(&[5, 6])).enabled();
        let begin = b.starts(ADSTART);
        assert_eq!(b.until_flag(EOS), begin + CONVERSION);
        assert_eq!(b.read(reg::DR), stepped(1));
        assert_eq!(b.until_flag(JEOS), begin + 3 * CONVERSION);
        assert_eq!([0, 1].map(|which| b.read(reg::JDR[which])), [stepped(5), stepped(6)]);
        b.go_on(CONVERSION);
        assert_eq!(b.flags() & EOC != 0, cont != 0);
        if cont != 0 {
            b.set(reg::CR, ADSTP).set(reg::ISR, FLAGS).go_on(100);
            assert_eq!((b.flags(), b.read(reg::CR)), (0, ADEN));
        }
    }
    // "JADSTART has to stay clear", and the injected trigger off.
    let mut b = with_steps();
    b.set(reg::CFGR, JAUTO).enabled();
    assert!(b.refused(reg::CR, JADSTART).contains("JAUTO"));
    let mut b = with_steps();
    b.set(reg::CFGR, JAUTO).set(reg::JSQR, 0b01 << 6).enabled();
    assert!(b.refused(reg::CR, ADSTART).contains("JAUTO"));
}

/// RM section 14.3.15: JADSTP ends the injected conversions alone, and the
/// regular ones go on. ADSTP does the reverse.
#[test]
fn either_group_stops_alone() {
    let mut b = with_steps();
    b.list(&[1]).set(reg::JSQR, jsqr(&[5, 6])).enabled();
    b.set(reg::CR, ADSTART).go_on(4).set(reg::CR, JADSTART);
    b.go_on(4).set(reg::CR, JADSTP);
    let begin = b.cycle();
    assert_eq!(b.read(reg::CR), ADEN | ADSTART);
    assert_eq!(b.until_flag(EOC), begin + CONVERSION);
    assert_eq!(b.flags(), EOC | EOS);
    assert_eq!((b.read(reg::DR), b.read(reg::JDR[0])), (stepped(1), 0));

    b.set(reg::ISR, EOS).set(reg::CR, ADSTART).go_on(4);
    let injected = b.starts(JADSTART);
    b.go_on(4).set(reg::CR, ADSTP);
    assert_eq!(b.until_flag(JEOS), injected + 2 * CONVERSION);
    b.go_on(100);
    assert_eq!(b.flags() & (EOC | EOS), 0);
}

// ---- AUTDLY ----

/// RM section 14.3.22.1: with AUTDLY the next regular conversion waits until
/// ADC_DR is read or EOC cleared.
#[test]
fn autdly_waits_until_the_result_is_taken() {
    let mut b = with_steps();
    b.set(reg::CFGR, AUTDLY | CONT).list(&[1, 2]).enabled();
    b.set(reg::CR, ADSTART).go_on(500);
    assert_eq!(b.flags(), EOC);
    assert_eq!(b.read(reg::DR), stepped(1));
    let read = b.cycle();
    assert_eq!(b.until_flag(EOC), read + CONVERSION);
    b.go_on(200);
    assert_eq!(b.flags(), EOC | EOS);
    b.set(reg::ISR, EOC);
    let cleared = b.cycle();
    assert_eq!(b.until_flag(EOC), cleared + CONVERSION);
    assert_eq!(b.read(reg::DR), stepped(1));
}

/// The same: ADSTART "cannot be set" until the regular result is taken, nor
/// JADSTART until JEOS is cleared.
#[test]
fn autdly_keeps_the_start_bits_clear_until_the_results_are_taken() {
    let mut b = with_steps();
    b.set(reg::CFGR, AUTDLY).enabled();
    b.set(reg::CR, ADSTART).go_on(50).set(reg::CR, ADSTART);
    assert_eq!(b.read(reg::CR), ADEN);
    b.read(reg::DR);
    b.set(reg::CR, ADSTART);
    assert_eq!(b.read(reg::CR), ADEN | ADSTART);
    b.data();
    b.set(reg::CR, JADSTART).go_on(50);
    b.read(reg::JDR[0]);
    b.set(reg::CR, JADSTART);
    assert_eq!(b.read(reg::CR), ADEN);
    b.set(reg::ISR, JEOS).set(reg::CR, JADSTART);
    assert_eq!(b.read(reg::CR), ADEN | JADSTART);
}

/// The same: an injected trigger during the delay converts at once, and the
/// regular sequence goes on once its own delay is over.
#[test]
fn an_injected_start_does_not_wait_for_the_delay_of_the_regular_group() {
    let mut b = with_steps();
    b.set(reg::CFGR, AUTDLY).list(&[1, 2]).set(reg::JSQR, jsqr(&[5])).enabled();
    b.set(reg::CR, ADSTART).go_on(50);
    let injected = b.starts(JADSTART);
    assert_eq!(b.until_flag(JEOS), injected + CONVERSION);
    b.go_on(50);
    assert_eq!(b.data(), stepped(1));
    let read = b.cycle();
    assert_eq!(b.until_flag(EOC), read + CONVERSION);
    assert_eq!(b.read(reg::DR), stepped(2));
}

/// The same: with JAUTO "a new regular conversion can only start" once JEOS is
/// cleared.
#[test]
fn autdly_with_jauto_waits_for_jeos_to_be_cleared() {
    let mut b = with_steps();
    b.set(reg::CFGR, AUTDLY | JAUTO | CONT).list(&[1]).set(reg::JSQR, jsqr(&[5])).enabled();
    b.set(reg::CR, ADSTART);
    b.data();
    b.until_flag(JEOS);
    b.go_on(100);
    assert_eq!(b.flags() & EOC, 0);
    b.set(reg::ISR, JEOS);
    let cleared = b.cycle();
    assert_eq!(b.until_flag(EOC), cleared + CONVERSION);
}

/// The same: a regular trigger in the delay is ignored, and so is one before
/// JEOS is cleared. One during the injected sequence is "ignored" and
/// "pending".
#[test]
fn autdly_ignores_the_triggers_in_the_delays() {
    let mut b = with_steps();
    b.trgo_is_cen();
    b.set(reg::CFGR, AUTDLY | 0b11 << 10).list(&[1]).set(reg::JSQR, jsqr(&[5])).enabled();
    b.set(reg::CR, ADSTART);
    b.trgo(true);
    b.go_on(50);
    b.trgo(false);
    b.go_on(50);
    assert_eq!(b.data(), stepped(1));
    b.set(reg::ISR, EOS).go_on(50);
    assert_eq!(b.flags(), 0);
    b.set(reg::CR, JADSTART).go_on(50);
    b.trgo(true);
    b.go_on(5).set(reg::ISR, JEOS).go_on(50);
    assert_eq!(b.flags(), JEOC);
    b.set(reg::CR, JADSTART);
    b.trgo(false);
    assert!(b.stops_within(10).contains("ignored and pending"));
}

// ---- the DMA ----

/// RM section 14.3.21.5: each regular result requests the DMA. With DMACFG
/// clear the conversions end with the DMA's last item, and no request follows.
#[test]
fn the_dma_in_one_shot_mode_ends_the_conversions() {
    let mut b = with_steps();
    b.dma(5, false);
    b.set(reg::CFGR, CONT | DMAEN).list(&[1, 2, 3]).enabled();
    b.set(reg::CR, ADSTART).go_on(500);
    assert_eq!(
        b.buffered(),
        [1, 2, 3, 1, 2, 0].map(|channel| { if channel == 0 { 0 } else { stepped(channel) } })
    );
    assert_eq!(b.flags(), EOS, "neither EOC nor OVR");
    assert_eq!(b.read(reg::DR), stepped(2), "it is frozen");
    // Clearing DMAEN, after ADSTP, has the next start work.
    b.set(reg::CR, ADSTP).set(reg::CFGR, 0).set(reg::CR, ADSTART);
    assert_eq!(b.data(), stepped(1));
}

/// The same: with DMACFG set the requests go on, for a DMA in circular mode.
#[test]
fn the_dma_in_circular_mode_goes_on() {
    let mut b = with_steps();
    b.dma(2, true);
    b.set(reg::CFGR, CONT | DMAEN | DMACFG).list(&[1, 2, 3]).enabled();
    let begin = b.starts(ADSTART);
    b.at(begin + 5 * CONVERSION + 8);
    assert_eq!(b.buffered(), [stepped(2), stepped(1)]);
    assert_eq!(b.found(), []);
}

/// The same: an overrun stops the requests until software clears OVR.
#[test]
fn an_overrun_stops_the_dma_requests() {
    let mut b = with_steps();
    b.set(reg::CFGR, CONT | DMAEN | DMACFG).list(&[1]).enabled();
    let request = b.mcu.nets().find("ADC_DMA").unwrap();
    let begin = b.starts(ADSTART);
    b.at(begin + CONVERSION + 1);
    assert_eq!(b.mcu.nets().level(request), Level::High);
    b.at(begin + 2 * CONVERSION + 1);
    assert_eq!((b.flags(), b.mcu.nets().level(request)), (EOC | EOS | OVR, Level::Low));
    b.set(reg::ISR, OVR).go_on(1);
    assert_eq!(b.mcu.nets().level(request), Level::High);
}

// ---- the watchdog ----

/// RM section 14.3.23 and table 14-3: AWDEN guards the regular channels and
/// JAWDEN the injected ones, all of them or with AWDSGL the one of AWDCH.
#[test]
fn the_watchdog_guards_the_channels_of_the_table() {
    // Channel 7 at 0.8 V is above the window and channel 1 at 0.2 V below.
    let window = scaled(0.7, VCC) << 16 | scaled(0.3, VCC);
    for (cfgr, regular, injected) in [
        (0, false, false),
        (AWDEN, true, false),
        (JAWDEN, false, true),
        (AWDEN | JAWDEN, true, true),
        (AWDEN | AWDSGL | 7 << 26, true, false),
        (AWDEN | AWDSGL | 1 << 26, false, false),
        (AWDEN | JAWDEN | AWDSGL | 1 << 26, false, true),
    ] {
        let mut b = with_steps();
        b.set(reg::TR, window).set(reg::CFGR, cfgr).set(reg::IER, AWD);
        b.list(&[7]).set(reg::JSQR, jsqr(&[1])).enabled();
        for (start, expected) in [(ADSTART, regular), (JADSTART, injected)] {
            b.set(reg::CR, start).go_on(50);
            assert_eq!(b.flags() & AWD != 0, expected, "{cfgr:#x} {start:#x}");
            assert_eq!(b.requests(IRQ), expected);
            b.set(reg::ISR, AWD);
        }
    }
    // A result at either threshold is inside.
    for (high, low, expected) in [(1000, 1000, false), (999, 0, true), (0xFFF, 1001, true)] {
        let mut b = with_inputs(&[(0, 1000.0 / 4095.0 * VCC)]);
        b.set(reg::TR, high << 16 | low).set(reg::CFGR, AWDEN);
        assert_eq!(b.converted(0), 1000);
        assert_eq!(b.flags() & AWD != 0, expected, "{low} to {high}");
    }
}

/// RM table 14-2: the watchdog compares 12 bits, and the lower ones that the
/// resolution lacks have to be 0 in the thresholds.
#[test]
fn the_thresholds_have_no_bits_below_the_resolution() {
    // 1.65 V is 800h, and 80h of 8 bits.
    for (threshold, expected) in [(0x7F0, true), (0x800, false)] {
        let mut b = with_inputs(&[(0, 1.65)]);
        b.set(reg::CFGR, 0b10 << 3 | AWDEN).set(reg::TR, threshold << 16);
        b.converted(0);
        assert_eq!(b.flags() & AWD != 0, expected, "{threshold:#x}");
    }
    let mut b = with_inputs(&[(0, 1.65)]);
    b.set(reg::CFGR, 0b10 << 3 | AWDEN).set(reg::TR, 0x808 << 16);
    b.enabled().set(reg::CR, ADSTART);
    assert!(b.stops_within(50).contains("bits below the resolution"));
}

/// RM sections 14.3.23.1 and 14.4.8: AWDFILT 001 is "two in a row", up to 111
/// for eight, with one channel alone.
#[test]
fn awdfilt_waits_for_several_results_outside() {
    for filter in [0, 1, 7] {
        let mut b = with_steps();
        b.set(reg::TR, 10 << 16 | filter << 12).set(reg::CFGR, AWDEN | CONT | OVRMOD);
        b.enabled();
        let begin = b.starts(ADSTART);
        assert_eq!(b.until_flag(AWD), begin + u64::from(filter + 1) * CONVERSION);
    }
    let mut b = with_steps();
    b.set(reg::TR, 10 << 16 | 1 << 12).set(reg::CFGR, AWDEN).list(&[1, 2]).enabled();
    assert!(b.refused(reg::CR, ADSTART).contains("AWDFILT"));
}

/// RM section 14.3.23.2: ADC_AWD_OUT goes high for a guarded result outside the
/// window and low for one inside, whatever AWD is, and with ADDIS. ADSTP leaves
/// it.
#[test]
fn the_watchdogs_output_follows_the_guarded_results() {
    let mut b = with_steps();
    b.set(reg::TR, scaled(0.55, VCC) << 16).set(reg::CFGR, AWDEN | CONT | OVRMOD);
    b.list(&[1, 6, 2]).enabled();
    let net = b.mcu.nets().find("ADC_AWD_OUT").unwrap();
    let begin = b.starts(ADSTART);
    for (index, level) in (1..).zip([Level::Low, Level::High, Level::Low, Level::Low, Level::High])
    {
        b.at(begin + index * CONVERSION + 1);
        assert_eq!(b.mcu.nets().level(net), level, "after {index}");
    }
    b.set(reg::CR, ADSTP).go_on(20);
    assert_eq!(b.mcu.nets().level(net), Level::High);
    b.set(reg::CR, ADDIS).go_on(1);
    assert_eq!(b.mcu.nets().level(net), Level::Low);
}

// ---- interrupts, and the rest of the chip ----

/// RM table 14-4: each flag has its enable, in the same place.
#[test]
fn each_flag_requests_the_interrupt_with_its_enable() {
    for flag in [EOSMP, EOC, EOS, OVR, JEOC, JEOS, AWD] {
        let mut b = with_steps();
        b.set(reg::IER, flag).set(reg::TR, 0).set(reg::CFGR, AWDEN).list(&[1, 2]).enabled();
        assert!(!b.requests(IRQ));
        b.set(reg::CR, ADSTART).go_on(50).set(reg::CR, JADSTART).go_on(50);
        assert!(b.requests(IRQ), "{flag:#x}");
        b.set(reg::ISR, flag).go_on(1);
        assert!(!b.requests(IRQ), "{flag:#x}");
    }
}

/// RM section 8.7.15 has the ADC's clock enable, and section 8.7.12 its reset.
#[test]
fn rcc_gates_and_resets_the_adc() {
    let mut b = with_steps();
    b.enabled();
    let off = b.mcu.write(RCC_APBENR2, Size::Word, CLOCKS & !(1 << 20));
    assert!(off.unwrap_err().to_string().contains("stopping the clock of the ADC"));
    b.set(reg::CR, ADSTART).go_on(5);
    b.put(RCC_APBRSTR2, 1 << 20);
    b.put(RCC_APBRSTR2, 0);
    for register in REGISTERS {
        assert_eq!(Some(b.read(register.offset)), register.reset, "{}", register.name);
    }
    b.put(RCC_APBENR2, CLOCKS & !(1 << 20));
    assert!(b.unreadable(reg::CR).contains("clock disabled"));
}
