//! Tests of the PY32F040's ADC against the PY32F040 Reference Manual V0.2
//! ("RM"), the PY32F040 Datasheet V1.1 ("DS") and Puya's application note
//! AN1034E V1.7, on [`crate::testing`]'s bench.
//!
//! The chip is on 3.3 V. PCLK runs at 8 MHz, so a cycle is 125 ns. The ADC's
//! clock is half that unless ADC_DIV says otherwise, so a conversion with the
//! shortest sampling takes 32 cycles.

use microsim_core::param::Param;
use microsim_core::units::Voltage;

use super::*;
use crate::py32f040::{Config, device};
use crate::testing::{Bench, RCC_AHBENR, RCC_APBENR1, RCC_CFGR};

const ADC: u32 = 0x4001_2400;
pub(super) const RCC_CR: u32 = 0x4002_1000;
const RCC_APBENR2: u32 = 0x4002_1040;
const SYSCFG_CFGR3: u32 = 0x4001_0008;
const DMA1: u32 = 0x4002_0000;
const TIM3: u32 = 0x4000_0400;
const TIM15: u32 = 0x4001_4000;
const BUFFER: u32 = 0x2000_0200;
/// ADCEN in RCC_APBENR2.
const ADCEN: u32 = 1 << 9;
/// The ADC's interrupt. RM section 12.1.3.
const IRQ: u32 = 12;
/// VCC, in volts.
pub(super) const VCC: f64 = 3.3;
/// Cycles of a conversion with the shortest sampling.
pub(super) const CONVERSION: u64 = 32;
/// Cycles of tSTAB, 20 µs.
const TSTAB: u64 = 160;
/// ADC_CR2 for starts by software, and what starts one.
pub(super) const ON: u32 = EXTTRIG | EXTSEL_SWSTART | ADON;
pub(super) const START: u32 = ON | SWSTART;

pub(super) fn bench_with(config: Config) -> Bench {
    let mut b = Bench::with(config, ADC).enable(RCC_APBENR2, ADCEN);
    b.mcu.volts_set(VCC);
    b.at(100);
    b
}

/// The bench with the ADC clocked, from cycle 100.
fn bench() -> Bench {
    bench_with(Config::new(device()))
}

/// The same with a source at a pin of each channel, which are the sequence.
fn with_inputs(volts: &[(usize, f64)]) -> Bench {
    let mut b = bench();
    for &(channel, volts) in volts {
        let (port, pin) = PINS[channel];
        let (net, gnd) = (b.mcu.pad(&format!("P{port}{pin}")).unwrap(), b.mcu.rails.gnd);
        b.mcu.sim.source_add(net, gnd, volts);
    }
    let channels: Vec<_> = volts.iter().map(|&(channel, _)| channel).collect();
    b.list(&channels);
    b
}

impl Bench {
    pub(super) fn cycle(&self) -> u64 {
        self.mcu.cycles()
    }

    #[track_caller]
    pub(super) fn pass(&mut self, cycles: u64) -> &mut Self {
        let now = self.cycle();
        self.at(now + cycles)
    }

    /// Have the sequence convert `channels`.
    #[track_caller]
    pub(super) fn list(&mut self, channels: &[usize]) -> &mut Self {
        let mut sqr = [0; 3];
        for (index, channel) in channels.iter().enumerate() {
            sqr[2 - index / 6] |= (*channel as u32) << (5 * (index % 6));
        }
        sqr[0] |= (channels.len() as u32 - 1) << 20;
        for (offset, value) in reg::SQR.into_iter().zip(sqr) {
            self.set(offset, value);
        }
        self
    }

    /// Set ADON with `extra` in ADC_CR2, and wait for tSTAB.
    #[track_caller]
    pub(super) fn power_up(&mut self, extra: u32) -> &mut Self {
        self.set(reg::CR2, ON | extra).pass(TSTAB)
    }

    /// Set ADON, wait for tSTAB and start, with `extra` in ADC_CR2. The cycle
    /// of the start.
    #[track_caller]
    pub(super) fn convert(&mut self, extra: u32) -> u64 {
        self.power_up(extra).set(reg::CR2, START | extra);
        self.cycle()
    }

    /// Wait for `flag` in ADC_SR, and return the first cycle that has it.
    #[track_caller]
    pub(super) fn until_flag(&mut self, flag: u32) -> u64 {
        for _ in 0..20_000 {
            if self.read(reg::SR) & flag != 0 {
                return self.cycle();
            }
            self.pass(1);
        }
        panic!("ADC_SR is {:#x}, without {flag:#x}", self.read(reg::SR));
    }

    /// Wait for the end of the sequence, and read the result.
    #[track_caller]
    pub(super) fn data(&mut self) -> u32 {
        self.until_flag(EOC);
        self.read(reg::DR)
    }

    /// The kinds of the findings so far.
    pub(super) fn found(&self) -> Vec<FindingKind> {
        self.mcu.sim.findings().iter().map(|finding| finding.kind).collect()
    }

    /// The text of the fault that stops the chip within `cycles`.
    #[track_caller]
    pub(super) fn stops_within(&mut self, cycles: u64) -> String {
        let later = self.mcu.time_of_cycle(self.cycle() + cycles);
        self.mcu.advance_to(later).unwrap_err().to_string()
    }
}

/// The code of `volts` with a full scale of `full`, by the formula of RM
/// section 14.9 for channels in general.
pub(super) fn scaled(volts: f64, full: f64) -> u32 {
    (volts / full * 4095.0).round() as u32
}

fn codes<const N: usize>(volts: [f64; N]) -> [u32; N] {
    volts.map(|volts| scaled(volts, VCC))
}

// ---- results ----

/// RM section 14.6: the result has 12 bits, and with ALIGN bit 11 is in bit 15.
#[test]
fn a_result_is_the_voltage_of_the_pin_as_a_part_of_vcc_in_4095ths() {
    for (volts, expected) in [(0.0, 0), (VCC / 4095.0, 1), (1.65, 2048), (2.0, 2482), (VCC, 4095)] {
        for (align, shift) in [(0, 0), (ALIGN, 4)] {
            let mut b = with_inputs(&[(1, volts)]);
            b.convert(align);
            assert_eq!(b.data(), expected << shift, "{volts} V");
        }
    }
}

/// DS table 3-1: ADC_IN0 to ADC_IN7 are on PA0 to PA7, ADC_IN8 and ADC_IN9 on
/// PB0 and PB1, and ADC_IN10 to ADC_IN15 on PC0 to PC5.
#[test]
fn every_channel_reads_its_own_pin() {
    let pins = [
        "PA0", "PA1", "PA2", "PA3", "PA4", "PA5", "PA6", "PA7", "PB0", "PB1", "PC0", "PC1", "PC2",
        "PC3", "PC4", "PC5",
    ];
    let mut b = bench();
    let volts = |channel: usize| 0.2 * (channel + 1) as f64;
    for (channel, pin) in pins.into_iter().enumerate() {
        let (net, gnd) = (b.mcu.pad(pin).unwrap(), b.mcu.rails.gnd);
        b.mcu.sim.source_add(net, gnd, volts(channel));
    }
    b.power_up(0);
    for channel in 0..16 {
        b.list(&[channel]).set(reg::CR2, START);
        assert_eq!(b.data(), scaled(volts(channel), VCC), "channel {channel}");
    }
}

/// A floating pin is a finding, and ADC_DR then has no defined value.
#[test]
fn a_floating_pin_is_a_finding() {
    let mut b = bench();
    b.list(&[1]).convert(0);
    let text = b.stops_within(CONVERSION);
    assert!(text.contains("an ADC input") && text.contains("floating"), "{text}");

    let mut b = bench();
    b.mcu.sim.allow(FindingKind::FloatingInput);
    b.mcu.sim.allow(FindingKind::UndefinedRegister);
    b.list(&[1]).convert(0);
    b.data();
    assert_eq!(b.found(), [FindingKind::FloatingInput, FindingKind::UndefinedRegister]);
}

/// AN1034E section 3.2: "The voltage of the ADC channel must not exceed
/// VCC+0.3V) (even if the ADC channel is not configured as an AD function)".
#[test]
fn a_pin_above_the_supply_is_a_fault() {
    let mut b = with_inputs(&[(1, 1.0), (13, VCC + 0.4)]);
    b.list(&[1]).convert(0);
    assert!(b.stops_within(CONVERSION).contains("VCC + 0.3 V"));
}

/// RM section 14.11.3 has VREFBUFF_SEL 01 for 2.048 V and 10 for 2.5 V. DS
/// table 5-33 has 2.14 V and 2.66 V, and so have Puya's drivers and examples.
/// No hardware test has settled it.
#[test]
fn vrefbuf_takes_vccs_place_as_the_full_scale() {
    for (select, full) in [(0b01, 2.14), (0b10, 2.66)] {
        let mut b = with_inputs(&[(1, 1.0)]);
        b.convert(VREFBUF_EN | select << 26);
        assert_eq!(b.data(), scaled(1.0, full), "VREFBUFF_SEL {select}");
        assert_eq!(b.found(), []);
    }
    for (select, what) in [(0b00, "1.5 V"), (0b11, "reserved")] {
        let text = bench().refused(reg::CR2, VREFBUF_EN | select << 26);
        assert!(text.contains(what), "{text}");
    }
    let mut b = with_inputs(&[(1, 1.0)]);
    b.mcu.volts_set(2.5);
    b.convert(VREFBUF_EN | 0b10 << 26);
    assert!(b.stops_within(CONVERSION).contains("VREFBUF with VCC no higher"));
}

/// DS table 5-33: VREFBUF takes at most 2 µs to start.
#[test]
fn a_conversion_within_vrefbufs_start_is_a_finding() {
    for (cycles, found) in [(16, vec![]), (6, vec![FindingKind::SetupTime])] {
        let mut b = with_inputs(&[(1, 1.0)]);
        b.mcu.sim.allow(FindingKind::SetupTime);
        // The sampling ends 7 cycles after the start.
        b.power_up(0).set(reg::CR2, ON | VREFBUF_EN | 1 << 26).pass(cycles - 6);
        b.set(reg::CR2, START | VREFBUF_EN | 1 << 26);
        b.data();
        assert_eq!(b.found(), found, "{cycles}");
    }
}

// ---- timing ----

/// RM section 14.3.6 and DS table 5-25: 3.5 to 239.5 cycles of sampling, and
/// 12.5 more. Sections 14.11.4 to 14.11.6 have a field for each channel, and
/// Puya's LL driver the cycles of its values.
#[test]
fn a_conversion_takes_the_time_of_its_channels_sampling() {
    let sampling = [3.5, 5.5, 7.5, 13.5, 28.5, 41.5, 71.5, 239.5];
    for (channel, offset, shift) in [(1, 0x14, 3), (9, 0x14, 27), (10, 0x10, 0), (15, 0x10, 15)] {
        for (smp, sampling) in (0..).zip(sampling) {
            let mut b = with_inputs(&[(channel, 1.0)]);
            b.set(offset, smp << shift);
            let start = b.convert(0);
            let expected = (2.0 * (sampling + 12.5)) as u64;
            assert_eq!(b.until_flag(EOC) - start, expected, "channel {channel}, SMP {smp}");
        }
    }
}

/// The pin is sampled as the sampling ends.
#[test]
fn a_conversion_takes_the_voltage_at_the_end_of_its_sampling() {
    let mut b = with_inputs(&[(1, 1.0)]);
    let (net, gnd) = (b.mcu.pad("PA1").unwrap(), b.mcu.rails.gnd);
    let source = b.mcu.sim.nets().source_between(net, gnd).unwrap();
    b.set(reg::SMPR[2], 3 << 3); // 13.5 cycles
    let start = b.convert(0);
    b.at(start + 26);
    b.mcu.sim.source_set(source, 2.0);
    b.at(start + 28);
    b.mcu.sim.source_set(source, 3.0);
    assert_eq!(b.data(), scaled(2.0, VCC));
}

/// RM section 8.4.1: ADC_DIV in RCC_CR divides PCLK by 2, 4, 6 or 8. DS table
/// 5-25: fADC is at least 0.8 MHz.
#[test]
fn adc_div_divides_pclk() {
    for (ppre, pclk) in [(0, 1), (0b100, 2)] {
        for div in 0..4 {
            let mut b = with_inputs(&[(1, 1.0)]);
            b.mcu.sim.allow(FindingKind::ClockFrequency);
            b.or(RCC_CFGR, ppre << 12).or(RCC_CR, div << 21);
            let start = b.convert(0);
            let divider = pclk * 2 * (u64::from(div) + 1);
            assert_eq!(b.until_flag(EOC) - start, 16 * divider, "ADC_DIV {div}");
            assert_eq!(b.found().is_empty(), divider <= 10, "8 MHz / {divider}");
        }
    }
    let mut b = with_inputs(&[(1, 1.0)]);
    b.convert(0);
    b.or(RCC_CR, 1 << 21);
    assert!(b.stops_within(CONVERSION).contains("a change of ADC_DIV"));
}

/// DS table 5-25: "VCCA=2.0 ~ 2.3 V" has fADC at up to 8 MHz, and more has up
/// to 16 MHz.
#[test]
fn a_supply_too_low_for_the_adc_is_a_fault() {
    for (volts, fine) in [(1.9, false), (2.1, true)] {
        let mut b = with_inputs(&[(1, 1.0)]);
        b.mcu.volts_set(volts);
        b.power_up(0);
        if fine {
            b.set(reg::CR2, START);
            assert_eq!(b.data(), scaled(1.0, volts));
        } else {
            assert!(b.refused(reg::CR2, START).contains("VCC below 2.0 V"));
        }
    }
}

/// RM section 14.3.3: "The ADC starts to convert after a power-up delay (tSTAB,
/// not less than 20 us)".
#[test]
fn a_conversion_within_tstab_waits_and_is_a_finding() {
    let mut b = with_inputs(&[(1, 1.0)]);
    b.mcu.sim.allow(FindingKind::Busy);
    let on = b.set(reg::CR2, ON).cycle();
    b.pass(TSTAB - 1).set(reg::CR2, START);
    assert_eq!(b.until_flag(EOC) - on, TSTAB + CONVERSION);
    assert_eq!(b.found(), [FindingKind::Busy]);
}

// ---- sequences ----

/// RM section 14.3.8: a start converts one channel, sets STRT and EOC, and
/// "then the ADC stops". ADON stays set for the next.
#[test]
fn a_single_conversion_sets_eoc() {
    let mut b = with_inputs(&[(1, 1.0)]);
    let start = b.convert(0);
    assert_eq!(b.read(reg::SR), STRT);
    assert_eq!(b.read(reg::CR2), ON, "SWSTART is cleared at once");
    assert_eq!(b.until_flag(EOC), start + CONVERSION);
    assert_eq!(b.read(reg::SR), STRT | EOC);
    b.pass(1000);
    assert_eq!(b.read(reg::DR), scaled(1.0, VCC));
    assert_eq!(b.read(reg::SR), STRT, "reading ADC_DR clears EOC");
    b.set(reg::SR, !STRT).set(reg::CR2, START);
    assert_eq!(b.data(), scaled(1.0, VCC));
    assert_eq!(b.found(), []);
}

/// Without SCAN, L does not matter: section 14.3.10 has SCAN scan the channels.
#[test]
fn without_scan_the_first_channel_alone_is_converted() {
    let mut b = with_inputs(&[(4, 1.0), (2, 2.0)]);
    let start = b.convert(0);
    assert_eq!(b.until_flag(EOC), start + CONVERSION);
    assert_eq!(b.pass(1000).read(reg::DR), scaled(1.0, VCC));
}

/// Set up DMA channel 1 for `count` half-words from ADC_DR to [`BUFFER`], with
/// `extra` in its DMA_CCR.
fn dma(b: &mut Bench, count: u32, extra: u32) {
    b.or(RCC_AHBENR, 1).or(RCC_APBENR2, 1);
    let ccr = 0b0101 << 8 | 1 << 7 | extra | 1; // MSIZE, PSIZE: 16 bits, MINC, EN
    b.mcu.write(SYSCFG_CFGR3, Size::Word, 0x3F3F_3F00).unwrap();
    for (offset, value) in [(0x0C, count), (0x10, ADC + reg::DR), (0x14, BUFFER), (0x08, ccr)] {
        b.mcu.write(DMA1 + offset, Size::Word, value).unwrap();
    }
}

/// The first half-words of [`BUFFER`].
fn buffered<const N: usize>(b: &mut Bench) -> [u32; N] {
    std::array::from_fn(|index| {
        b.mcu.read(BUFFER + 2 * index as u32, Size::Half).expect("it is memory")
    })
}

/// RM section 14.3.10: with SCAN each channel of the sequence is converted
/// once, in the order of ADC_SQRx. Section 14.8: each requests the DMA. AN1034E
/// section 3.1: "the ADC only sets an EOC (End of Conversion) flag after all
/// channels have completed conversion".
#[test]
fn a_scan_converts_the_sequence_and_the_dma_moves_each_result() {
    // Section 14.3.5: "conversions can be done in the following order: channel
    // 3, channel 8, channel 2, channel 2, channel 0". ADC_SQR2 has the 7th on.
    let order = [3, 8, 2, 2, 0, 11, 3];
    let volts = [(3, 0.3), (8, 0.8), (2, 0.2), (0, 0.1), (11, 1.1)];
    let mut b = with_inputs(&volts);
    b.list(&order).set(reg::CR1, SCAN);
    dma(&mut b, 7, 0);
    let start = b.convert(DMA);
    b.at(start + 7 * CONVERSION - 1);
    assert_eq!(b.read(reg::SR), STRT);
    b.pass(1);
    assert_eq!(b.read(reg::SR), STRT | EOC);
    b.pass(1000);
    assert_eq!(buffered(&mut b), codes([0.3, 0.8, 0.2, 0.2, 0.1, 1.1, 0.3]));
    assert_eq!(b.read(reg::SR), STRT, "the DMA read ADC_DR");
}

/// RM section 14.3.9: with CONT "another conversion is started as soon as the
/// previous ADC conversion is completed", from the first channel again. Section
/// 14.11.3: "until this bit is cleared".
#[test]
fn a_continuous_sequence_repeats_until_cont_is_cleared() {
    let mut b = with_inputs(&[(1, 1.0), (2, 2.0)]);
    b.set(reg::CR1, SCAN);
    dma(&mut b, 4, 1 << 5); // CIRC
    let start = b.convert(DMA | CONT);
    b.at(start + 5 * CONVERSION + 16);
    assert_eq!(buffered(&mut b), codes([1.0, 2.0, 1.0, 2.0]));
    b.set(reg::CR2, ON | DMA).at(start + 6 * CONVERSION + 10).set(reg::SR, 0);
    assert_eq!(b.pass(1000).read(reg::SR), 0);
}

/// RM section 14.3.11, with n = 3 and the channels 0, 1, 2, 3, 6, 7, 9, 10: the
/// starts convert "0, 1, 2", "3, 6, 7", "9, 10" and "0, 1, 2" again. The manual
/// has EOC after the third part alone. AN1034E section 3.1 has it after each,
/// as "an EOC flag will be generated after each channel conversion" there. No
/// hardware test has settled it.
#[test]
fn with_discen_each_start_converts_a_part_of_the_sequence() {
    let channels = [0, 1, 2, 3, 6, 7, 9, 10];
    let volts = |channel| 0.1 * (channel + 1) as f64;
    let mut b = with_inputs(&channels.map(|channel| (channel, volts(channel))));
    b.set(reg::CR1, SCAN | DISCEN | 2 << 13);
    dma(&mut b, 11, 0);
    b.power_up(DMA);
    let mut moved = 0;
    for part in [3, 3, 2, 3] {
        b.set(reg::CR2, START | DMA);
        let start = b.cycle();
        assert_eq!(b.until_flag(EOC), start + part * CONVERSION);
        moved += part;
        b.pass(200);
        let left = b.mcu.read(DMA1 + 0x0C, Size::Word).unwrap();
        assert_eq!(u64::from(left), 11 - moved);
    }
    let expected = [0, 1, 2, 3, 6, 7, 9, 10, 0, 1, 2].map(volts);
    assert_eq!(buffered(&mut b), codes(expected));
}

/// RM section 14.7: an overrun is when the result "is not read by the CPU or
/// DMA in time and another conversion is already valid". AN1034E section 3.1:
/// "it is not possible to use non-DMA multi-channel sampling". Puya's HAL reads
/// ADC_DR "to clear the OVR Flag".
#[test]
fn a_result_that_is_not_read_is_overwritten_and_sets_over() {
    let mut b = with_inputs(&[(1, 1.0), (2, 2.0)]);
    b.set(reg::CR1, SCAN);
    let start = b.convert(0);
    b.at(start + 2 * CONVERSION - 1);
    assert_eq!(b.read(reg::SR), STRT);
    b.pass(1);
    assert_eq!(b.read(reg::SR), STRT | EOC | OVER);
    b.set(reg::SR, 0);
    assert_eq!(b.read(reg::SR), OVER);
    assert_eq!(b.read(reg::DR), scaled(2.0, VCC));
    assert_eq!(b.read(reg::SR), 0);
}

/// RM section 14.3.13: with ADSTP "any ongoing conversion is aborted and the
/// result is discarded", and the next start begins a new sequence. Section
/// 14.3.3: clearing ADON stops a conversion.
#[test]
fn adstp_and_clearing_adon_abort_the_sequence() {
    for with_adstp in [true, false] {
        let mut b = with_inputs(&[(1, 1.0), (2, 2.0)]);
        b.set(reg::CR1, SCAN);
        let start = b.convert(CONT);
        b.at(start + CONVERSION + 8);
        if with_adstp {
            b.set(reg::CR1, SCAN | ADSTP);
            assert_eq!(b.read(reg::CR1), SCAN);
        } else {
            b.set(reg::CR2, 0);
        }
        assert_eq!(b.pass(1000).read(reg::DR), scaled(1.0, VCC));
        assert_eq!(b.read(reg::SR), STRT);
        b.set(reg::CR1, 0);
        if !with_adstp {
            b.power_up(0);
        }
        b.set(reg::CR2, START);
        assert_eq!(b.data(), scaled(1.0, VCC));
    }
}

// ---- triggers ----

/// `timer` with TRGO at each update, every `period` cycles.
fn timer(b: &mut Bench, timer: u32, period: u32) {
    b.or(RCC_APBENR1, 1 << 1).or(RCC_APBENR2, 1 << 16);
    b.mcu.write(timer + 0x2C, Size::Word, period - 1).unwrap(); // TIMx_ARR
    b.mcu.write(timer + 0x04, Size::Word, 0b010 << 4).unwrap(); // TIMx_CR2: MMS
}

/// RM section 14.11.3, EXTSEL: 100 is TIM3's TRGO and 101 TIM15's. Section
/// 14.5: "only the rising edge can initiate the conversion".
#[test]
fn each_trigger_of_a_timer_starts_a_conversion() {
    for (at, extsel) in [(TIM3, EXTSEL_TIM3_TRGO), (TIM15, EXTSEL_TIM15_TRGO)] {
        let mut b = with_inputs(&[(1, 1.0)]);
        timer(&mut b, at, 1000);
        b.set(reg::CR2, ADON | extsel).pass(TSTAB).set(reg::CR2, ADON | extsel | EXTTRIG);
        b.mcu.write(at, Size::Word, 1).unwrap();
        let started = b.cycle();
        for period in 1..4 {
            let done = b.until_flag(EOC) - started;
            let expected = 1000 * period + CONVERSION;
            assert!((expected..expected + 4).contains(&done), "{done}");
            assert_eq!(b.read(reg::DR), scaled(1.0, VCC));
        }
        // Section 14.11.3: EXTTRIG "disables external triggering".
        b.set(reg::CR2, ADON | extsel);
        assert_eq!(b.pass(3000).read(reg::SR), STRT);
        assert_eq!(b.found(), []);
    }
}

/// No document says what a trigger during a conversion does. AN1034E section
/// 3.1: with a timer as the trigger "the ADC clock must not be divided by 8".
#[test]
fn a_trigger_that_the_documents_warn_of_is_a_finding_or_a_fault() {
    let mut b = with_inputs(&[(1, 1.0)]);
    b.set(reg::SMPR[2], 7 << 3);
    timer(&mut b, TIM3, 300);
    b.set(reg::CR2, ADON | EXTSEL_TIM3_TRGO | EXTTRIG).pass(TSTAB);
    b.mcu.write(TIM3, Size::Word, 1).unwrap();
    assert!(b.stops_within(700).contains("a trigger of the ADC during a conversion"));

    let mut b = with_inputs(&[(1, 1.0)]);
    b.or(RCC_CR, 0b11 << 21);
    timer(&mut b, TIM3, 300);
    b.set(reg::CR2, ADON | EXTSEL_TIM3_TRGO | EXTTRIG).pass(TSTAB);
    b.mcu.write(TIM3, Size::Word, 1).unwrap();
    assert!(b.stops_within(700).contains("ADC_DIV in RCC_CR at 8"));
}

/// AN1034E section 3.1: "Software should judge EOC pulled low before starting".
#[test]
fn a_start_with_eoc_set_is_a_finding() {
    let mut b = with_inputs(&[(1, 1.0)]);
    b.mcu.sim.allow(FindingKind::Erratum);
    b.convert(0);
    b.until_flag(EOC);
    b.set(reg::CR2, START);
    assert_eq!(b.found(), [FindingKind::Erratum]);
}

// ---- interrupts ----

/// RM section 14.10: EOC, AWD and OVER request the interrupt with their bits in
/// ADC_CR1.
#[test]
fn each_flag_requests_the_interrupt_that_adc_cr1_enables() {
    for (flag, enable) in [(EOC, EOCIE), (AWD, AWDIE), (OVER, OVRIE)] {
        let mut b = with_inputs(&[(1, 1.0), (2, 2.0)]);
        b.set(reg::CR1, SCAN | AWDEN | enable).set(reg::HTR, 0xFF);
        b.convert(0);
        b.until_flag(flag);
        assert!(!b.requests(IRQ), "from the next cycle");
        b.pass(1);
        assert!(b.requests(IRQ));
        b.pass(100).set(reg::SR, 0).read(reg::DR);
        b.pass(1);
        assert!(!b.requests(IRQ));
    }
}

/// RM section 14.4: AWD is set for a result below LT or above HT, before the
/// alignment. Table 14-2: AWDEN watches all channels, and with AWDSGL the one
/// of AWDCH.
#[test]
fn the_watchdog_flags_a_result_outside_its_window() {
    let one = scaled(1.0, VCC);
    let cases = [
        (one, one, AWDEN, false),
        (one + 1, 0xFFF, AWDEN, true),
        (0, one - 1, AWDEN, true),
        (0, one - 1, JAWDEN, false),
        (0, one - 1, AWDEN | AWDSGL | 1, true),
        (0, one - 1, AWDEN | AWDSGL | 2, false),
    ];
    for (ltr, htr, cr1, expected) in cases {
        for align in [0, ALIGN] {
            let mut b = with_inputs(&[(1, 1.0)]);
            b.set(reg::LTR, ltr).set(reg::HTR, htr).set(reg::CR1, cr1);
            b.convert(align);
            b.until_flag(EOC);
            assert_eq!(b.read(reg::SR) & AWD != 0, expected, "{ltr} {htr} {cr1:#x}");
        }
    }
}

// ---- channels inside the chip ----

/// A bench at `celsius`, that converts `channel` with 239.5 cycles of sampling
/// of 0.5 µs, and with TSVREFE set long enough.
fn internal(channel: usize, config: Config) -> Bench {
    let mut b = bench_with(config);
    b.or(RCC_CR, 1 << 21).list(&[channel]);
    b.set(reg::SMPR[1], 0o777 << 18).set(reg::SMPR[2], 7);
    b.power_up(TSVREFE).pass(1000);
    b
}

/// RM section 14.3.5: channel 16 is the temperature sensor, 17 VREFINT and 18
/// VCC/3. DS table 5-30: V30 is 0.76 V and Avg_Slope 2.5 mV/°C, typically.
#[test]
fn channels_16_to_18_are_the_temperature_sensor_vrefint_and_a_third_of_vcc() {
    for (channel, volts) in [(16, 0.8975), (17, 1.2), (18, 1.1)] {
        let mut b = internal(channel, Config::new(device()).temperature(85.0));
        b.set(reg::CR2, START | TSVREFE);
        assert_eq!(b.data(), scaled(volts, VCC), "channel {channel}");
        assert_eq!(b.found(), []);
    }
}

/// DS table 5-25: tsamp_int is at least 20 µs. AN1034E section 3.3 asks for as
/// much of the whole conversion of VREFINT alone. DS table 5-30: the sensor
/// takes up to 120 µs to start, and table 5-32: VREFINT 15 µs.
#[test]
fn a_hasty_conversion_of_an_internal_channel_is_a_finding() {
    // At 2 MHz, 41.5 cycles are 20.75 µs and 28.5 are 14.25 µs.
    for (channel, smp, wait, fine) in [
        (16, 5, 960, true),
        (16, 4, 960, false),
        (16, 5, 400, false),
        (17, 5, 960, true),
        (17, 4, 960, false),
        (18, 5, 960, true),
        (18, 4, 960, false),
    ] {
        let mut b = bench_with(Config::new(device()).temperature(30.0));
        b.mcu.sim.allow(FindingKind::SetupTime);
        b.or(RCC_CR, 1 << 21).list(&[channel]);
        b.set(reg::SMPR[1], (smp * 0o111) << 18).set(reg::SMPR[2], smp);
        b.power_up(0).set(reg::CR2, ON | TSVREFE).pass(wait).set(reg::CR2, START | TSVREFE);
        b.data();
        assert_eq!(b.found().is_empty(), fine, "channel {channel}, SMP {smp}, {wait}");
    }
}

/// RM section 14.9: "The TSVREFE bit must be set to activate the conversion of
/// the internal channels".
#[test]
fn an_internal_channel_that_is_off_or_has_nothing_to_measure_is_a_fault() {
    let hot = Config::new(device()).temperature(30.0);
    for (channel, config, tsvrefe, what) in [
        (16, hot.clone(), 0, "TSVREFE clear"),
        (17, hot, 0, "TSVREFE clear"),
        (16, Config::new(device()), TSVREFE, "without a temperature"),
        (16, Config::new(device()).temperature(130.0), TSVREFE, "outside -40 to 110"),
    ] {
        let mut b = internal(channel, config);
        if tsvrefe == 0 {
            b.set(reg::CR2, ON);
        }
        b.set(reg::CR2, START | tsvrefe);
        let text = b.stops_within(1000);
        assert!(text.contains(what), "{text}");
    }
}

/// AN1034E section 3.1: "channel 0 and channel 16 need to be configured as the
/// same sample time". It calls channel 16 OPA3_IN, which the chip lacks, and
/// Puya's example for the sensor sets that of channel 16 alone. No hardware
/// test has settled it.
#[test]
fn channel_16_needs_the_sampling_time_of_channel_0() {
    let mut b = internal(16, Config::new(device()).temperature(30.0));
    b.mcu.sim.allow(FindingKind::Erratum);
    b.set(reg::SMPR[2], 6).set(reg::CR2, START | TSVREFE);
    assert_eq!(b.data(), scaled(0.76, VCC));
    assert_eq!(b.found(), [FindingKind::Erratum]);
}

/// RM section 4.4.2: TS_CAL1 is at 0x1FFF_3228, for 30 °C, and TS_CAL2 at
/// 0x1FFF_3230, for 85 °C. AN1034E section 3.3 and appendix 2: 0x1FFF_3020 has
/// VREFINT in BCD, and its complement.
#[test]
fn the_factory_words_measure_the_chip() {
    let mut b = bench();
    for (address, value) in FACTORY {
        assert_eq!(b.mcu.read(address, Size::Word), Ok(value), "{address:#x}");
    }
    assert_eq!(FACTORY.map(|(address, _)| address), [0x1FFF_3020, 0x1FFF_3228, 0x1FFF_3230]);
    let config = Config::new(device()).param("V30", Param::Maximum).unwrap();
    let config = config.param("VREFINT", Voltage::from_uv(1_228_800)).unwrap();
    let mut b = bench_with(config);
    let mut word = |address| b.mcu.read(address, Size::Word).unwrap();
    assert_eq!(word(0x1FFF_3020), 0x1229_EDD6);
    assert_eq!(word(0x1FFF_3228), scaled(0.785, 3.3));
    assert_eq!(word(0x1FFF_3230), scaled(0.785 + 55.0 * 0.0025, 3.3));
}

// ---- calibration ----

/// RM section 14.3.2: CAL is "cleared by hardware" when the calibration is
/// done. DS table 5-25: that takes 70 to 119 cycles of the ADC's clock. Section
/// 14.11.16: CALON says that it is under way, and OFFSUC, and with CALSEL
/// CAPSUC, that it succeeded.
#[test]
fn a_calibration_clears_cal_when_it_is_done() {
    for (calsel, outcome) in [(0, OFFSUC), (CALSEL, CAPSUC | OFFSUC)] {
        let mut b = bench();
        b.or(RCC_CR, 1 << 21).set(reg::CCSR, calsel | CALBYP).set(reg::CR2, CAL);
        assert_eq!(b.read(reg::CR2), CAL);
        assert_eq!(b.read(reg::CCSR), CALON | calsel);
        b.pass(119 * 4 - 1);
        assert_eq!(b.read(reg::CR2), CAL);
        b.pass(1);
        assert_eq!(b.read(reg::CR2), 0);
        assert_eq!(b.read(reg::CCSR), outcome | calsel);
        b.set(reg::CCSR, outcome);
        assert_eq!(b.read(reg::CCSR), 0);
    }
}

/// RM section 14.3.2: "Calibration can only be started when the ADC is not
/// enabled". AN1034E section 3.1: "When the system clock is 8M and the ADC
/// CLOCK is divided by two, the ADC cannot be calibrated."
#[test]
fn a_calibration_that_cannot_work_is_a_fault_or_a_finding() {
    let text = bench().refused(reg::CR2, CAL | ADON);
    assert!(text.contains("CAL and ADON"), "{text}");
    let mut b = bench();
    b.set(reg::CR2, ADON);
    assert!(b.refused(reg::CR2, CAL | ADON).contains("CAL and ADON"));
    let mut b = bench();
    b.or(RCC_CR, 1 << 21).set(reg::CR2, CAL).pass(100);
    assert!(b.refused(reg::CR2, ADON).contains("CAL and ADON"));
    let text = bench().refused(reg::CR2, CAL);
    assert!(text.contains("calibrating the ADC at 8 MHz with ADC_DIV in RCC_CR at 2"), "{text}");
}

/// RM section 14.11.3: RSTCAL "is set to 1 by a software write 1 and cleared to
/// 0 by hardware and is cleared after the calibration register has been
/// initialized". The Rust crate py32-hal waits for that.
#[test]
fn rstcal_reads_as_0_once_the_calibration_is_reset() {
    let mut b = bench();
    b.set(reg::CR2, RSTCAL);
    assert_eq!(b.read(reg::CR2) & RSTCAL, 0);
}

// ---- registers ----

/// What no document gives a meaning, what they rule out, and what has no model.
#[test]
fn what_makes_no_sense_or_has_no_model_is_a_fault() {
    let cases = [
        (reg::CR1, JAUTO, "injected"),
        (reg::CR1, 1 << 16, "reserved bit"),
        (reg::CR1, AWDEN | AWDSGL | 19, "reserved channel"),
        (reg::CR2, JEXTTRIG, "injected"),
        (reg::CR2, RSTCAL | CAL, "RSTCAL"),
        (reg::CR2, 1 << 4, "reserved bit"),
        (reg::CR2, EXTTRIG, "a timer's channel"),
        (reg::CR2, EXTTRIG | EXTSEL_EXTI11, "EXTI's line 11"),
        (reg::CR2, SWSTART, "ADON clear"),
        (reg::SQR[0], 1 << 24, "reserved bit"),
        (reg::CCSR, CALSET, "CALSET"),
        (0x18, 1, "injected"),
        (0x3C, 1, "injected"),
    ];
    for (offset, value, what) in cases {
        let text = bench().refused(offset, value);
        assert!(text.contains(what), "{offset:#x} {value:#x}: {text}");
    }
    let starts: [(u32, u32, &[usize], &str); 4] = [
        (RESSEL, 0, &[1], "10, 8 or 6 bits"),
        (SCAN | DISCEN, CONT, &[1, 2], "together with CONT"),
        (DISCEN, 0, &[1, 2], "without SCAN"),
        (0, 0, &[19], "reserved channel"),
    ];
    for (cr1, cr2, channels, what) in starts {
        let mut b = bench();
        b.list(channels).set(reg::CR1, cr1).power_up(cr2);
        let text = b.refused(reg::CR2, START | cr2);
        assert!(text.contains(what), "{text}");
    }
    // A start needs EXTTRIG and EXTSEL.
    let mut b = bench();
    b.set(reg::CR2, ADON).pass(TSTAB);
    assert!(b.refused(reg::CR2, ADON | SWSTART).contains("without EXTTRIG"));
    // Section 14.3.8 has "setting the ADON bit" start a conversion.
    let mut b = bench();
    b.set(reg::CR2, ADON);
    assert!(b.refused(reg::CR2, ADON).contains("changes nothing"));
}

/// The note under ADON in RM section 14.11.3: "If SWSTART,JSWSTART is changed
/// in this register together with ADON, the conversion is not triggered."
#[test]
fn swstart_together_with_adon_starts_nothing() {
    let mut b = with_inputs(&[(1, 1.0)]);
    b.set(reg::CR2, START);
    assert_eq!(b.pass(1000).read(reg::SR), 0);
}

/// The settings do not change during a conversion, but for the interrupt
/// enables.
#[test]
fn a_change_of_the_settings_during_a_conversion_is_a_fault() {
    let cases = [
        (reg::CR1, SCAN),
        (reg::CR2, ON | ALIGN),
        (reg::CR2, START),
        (reg::SMPR[2], 1),
        (reg::HTR, 1),
        (reg::SQR[2], 1),
    ];
    for (offset, value) in cases {
        let mut b = with_inputs(&[(1, 1.0)]);
        b.convert(0);
        let text = b.refused(offset, value);
        assert!(text.contains("during a conversion"), "{offset:#x}: {text}");
    }
    let mut b = with_inputs(&[(1, 1.0)]);
    b.convert(0);
    b.set(reg::CR1, EOCIE);
    b.data();
}

/// RM section 6.5: the clock of a peripheral "can be stopped at any time". A
/// conversion stands still without it, and that is a finding.
#[test]
fn a_conversion_stands_still_without_the_clock() {
    let mut b = with_inputs(&[(1, 1.0)]);
    b.mcu.sim.allow(FindingKind::ClockStopped);
    let start = b.convert(0);
    assert_eq!(b.clocks(RCC_APBENR2, 0, start + 6), Ok(()));
    assert_eq!(b.clocks(RCC_APBENR2, ADCEN, start + 1006), Ok(()));
    assert_eq!(b.until_flag(EOC), start + 1000 + CONVERSION);
    assert_eq!(b.stopped(), ["an ADC"]);
}

/// RCC_APBRSTR2's ADCRST puts the registers back and stops a conversion.
#[test]
fn a_reset_by_rcc_stops_the_adc() {
    let mut b = with_inputs(&[(1, 1.0)]);
    b.convert(CONT);
    for value in [ADCEN, 0] {
        b.mcu.write(0x4002_1030, Size::Word, value).unwrap();
    }
    for register in REGISTERS {
        assert_eq!(Some(b.read(register.offset)), register.reset, "{}", register.name);
    }
    assert_eq!(b.pass(1000).read(reg::SR), 0);
    // RCC may change the APB prescaler again.
    b.or(RCC_CFGR, 0b100 << 12);
}
