//! Tests of the ADC against the CH32V003 Reference Manual V1.9 ("RM") and the
//! CH32V003 Datasheet V1.8 ("DS").
//!
//! The chip is on 3.3 V, and HCLK runs at the 8 MHz after a reset. ADCCLK is
//! half that unless ADCPRE says otherwise, so a conversion with the shortest
//! sampling takes 28 cycles.

use microsim_core::sim::Stop;
use microsim_loader::Segment;

use super::*;
use crate::ch32v003::Standalone;
use crate::testing::{refused, *};

/// RM figure 1-2.
const ADC: u32 = 0x4001_2400;
const TIM: [u32; 2] = [0x4001_2C00, 0x4000_0000];
const DMA1: u32 = 0x4002_0000;
const RCC_AHBPCENR: u32 = 0x4002_1014;
const RCC_APB2PRSTR: u32 = 0x4002_100C;
const RCC_APB1PCENR: u32 = 0x4002_101C;
/// ADC1EN and ADC1RST, RM sections 3.4.4 and 3.4.7.
const ADC1: u32 = 1 << 9;
/// AFIO, ports A, C and D, the ADC and TIM1 in RCC_APB2PCENR.
const APB2: u32 = 0b11_0101 | ADC1 | 1 << 11;

const VDD: f64 = 3.3;
/// The cycles of a conversion with the shortest sampling.
const CONVERSION: u64 = 28;
/// The cycles of tSTAB, 7 µs.
const TSTAB: u64 = 56;
/// SWSTART with its trigger selected, and JSWSTART with its.
const GO: u32 = SWSTART | EXTSEL;
const INJECT: u32 = JSWSTART | JEXTSEL;

/// OCxM that forces OCxREF, and CCxE and CCxP of channel 1: RM section 10.4.
const FORCED_LOW: u32 = 0b100;
const FORCED_HIGH: u32 = 0b101;
const CCE: u32 = 1 << 0;
const CCP: u32 = 1 << 1;

struct Bench {
    mcu: Standalone,
}

impl Bench {
    /// The chip with the ADC, the ports, TIM1, TIM2 and the DMA clocked.
    fn new() -> Self {
        let mut mcu = chip();
        // wfi, and a jump back to it. The core sleeps, so that every cycle can
        // be looked at.
        let program = [0x1050_0073_u32, 0xFFDF_F06F].iter().flat_map(|word| word.to_le_bytes());
        mcu.load(&[Segment { addr: 0, data: program.collect() }]).unwrap();
        mcu.volts_set(VDD);
        set(&mut mcu, RCC_APB2PCENR, APB2);
        set(&mut mcu, RCC_APB1PCENR, 1);
        set(&mut mcu, RCC_AHBPCENR, 0b101);
        let mut b = Bench { mcu };
        b.pass(20);
        b
    }

    /// The same, with findings of `kind` allowed.
    fn allowing(mut self, kind: FindingKind) -> Self {
        self.mcu.sim.allow(kind);
        self
    }

    /// The same with a source at the pin of each channel, which are the
    /// sequence.
    fn with_inputs(volts: &[(usize, f64)]) -> Self {
        let mut b = Bench::new();
        for &(channel, volts) in volts {
            b.supply(channel, volts);
        }
        let channels: Vec<_> = volts.iter().map(|&(channel, _)| channel).collect();
        b.list(&channels);
        b
    }

    fn supply(&mut self, channel: usize, volts: f64) {
        let (port, pin) = PINS[channel];
        let (net, gnd) = (self.mcu.pad(&format!("P{port}{pin}")).unwrap(), self.mcu.rails.gnd);
        self.mcu.sim.source_add(net, gnd, volts);
    }

    fn cycle(&self) -> u64 {
        self.mcu.cycles()
    }

    #[track_caller]
    fn pass(&mut self, cycles: u64) -> &mut Self {
        let time = self.mcu.time_of_cycle(self.cycle() + cycles);
        assert_eq!(self.mcu.advance_to(time), Ok(Stop::Deadline));
        self
    }

    #[track_caller]
    fn set(&mut self, register: u32, value: u32) -> &mut Self {
        set(&mut self.mcu, ADC + register, value);
        self
    }

    #[track_caller]
    fn get(&mut self, register: u32) -> u32 {
        read(&mut self.mcu, ADC + register)
    }

    /// The write is a fault whose text has `text` in it.
    #[track_caller]
    fn refuses(&mut self, register: u32, value: u32, text: &str) {
        refused(&mut self.mcu, ADC + register, value, text);
    }

    /// The text of the fault that stops the chip within `cycles`.
    #[track_caller]
    fn stops_within(&mut self, cycles: u64) -> String {
        let later = self.mcu.time_of_cycle(self.cycle() + cycles);
        self.mcu.advance_to(later).unwrap_err().to_string()
    }

    /// Have the sequence convert `channels`: RM sections 9.3.9 to 9.3.11.
    #[track_caller]
    fn list(&mut self, channels: &[usize]) -> &mut Self {
        let mut rsqr = [0; 3];
        for (index, &channel) in channels.iter().enumerate() {
            rsqr[2 - index / 6] |= (channel as u32) << (5 * (index % 6));
        }
        rsqr[0] |= (channels.len() as u32 - 1) << 20;
        for (offset, value) in reg::RSQR.into_iter().zip(rsqr) {
            self.set(offset, value);
        }
        self
    }

    /// Have the injected group convert `channels`: RM section 9.3.12, which has
    /// the last of them in JSQ4.
    #[track_caller]
    fn injected_list(&mut self, channels: &[usize]) -> &mut Self {
        let fields = (4 - channels.len()..).zip(channels);
        let listed = fields.fold(0, |isqr, (field, &channel)| isqr | channel << (5 * field));
        self.set(reg::ISQR, listed as u32 | (channels.len() as u32 - 1) << 20)
    }

    fn injected<const N: usize>(&mut self) -> [u32; N] {
        std::array::from_fn(|i| self.get(reg::IDATAR[i]))
    }

    /// Set ADON with `extra` in ADC_CTLR2, and wait for tSTAB.
    #[track_caller]
    fn power_up(&mut self, extra: u32) -> &mut Self {
        self.set(reg::CTLR2, ADON | extra).pass(TSTAB)
    }

    /// Set ADON, wait for tSTAB and start the sequence, with `extra` in
    /// ADC_CTLR2. The cycle of the start.
    #[track_caller]
    fn convert(&mut self, extra: u32) -> u64 {
        self.power_up(extra | EXTSEL).set(reg::CTLR2, ADON | GO | extra);
        self.cycle()
    }

    /// Wait for `flag` in ADC_STATR. The first cycle that has it.
    #[track_caller]
    fn until_flag(&mut self, flag: u32) -> u64 {
        for _ in 0..5_000 {
            if self.get(reg::STATR) & flag != 0 {
                return self.cycle();
            }
            self.pass(1);
        }
        panic!("ADC_STATR is {:#x}, without {flag:#x}", self.get(reg::STATR));
    }

    /// Wait for EOC, and read the result.
    #[track_caller]
    fn data(&mut self) -> u32 {
        self.until_flag(EOC);
        self.get(reg::RDATAR)
    }

    /// The kinds of the findings so far.
    fn found(&self) -> Vec<FindingKind> {
        self.mcu.sim.findings().iter().map(|finding| finding.kind).collect()
    }

    /// Whether the ADC's interrupt, number 29, is requested.
    fn is_requesting(&self) -> bool {
        self.mcu.chip.io.interrupts(self.cycle()).contains(29)
    }

    /// A pulse on TRGO of TIM1 or TIM2 by an update that UG makes: RM section
    /// 10.4.2, MMS 000.
    #[track_caller]
    fn trigger(&mut self, timer: usize) -> &mut Self {
        set(&mut self.mcu, TIM[timer - 1] + 0x14, 1);
        self
    }

    /// Have channel `channel` of TIM1 or TIM2 be an output with `mode` in OCxM
    /// and `ccer` as its bits of TIMx_CCER. MOE lets TIM1's out.
    #[track_caller]
    fn output(&mut self, timer: usize, channel: usize, mode: u32, ccer: u32) -> &mut Self {
        let (base, index) = (TIM[timer - 1], channel as u32 - 1);
        let chctlr = base + 0x18 + 4 * (index / 2);
        set(&mut self.mcu, chctlr, mode << (4 + 8 * (index % 2)));
        set(&mut self.mcu, base + 0x20, ccer << (4 * index));
        if timer == 1 {
            set(&mut self.mcu, base + 0x44, 1 << 15);
        }
        self.pass(4)
    }
}

/// The nearest code of ten bits.
fn scaled(volts: f64) -> u32 {
    ((1024.0 * volts / VDD).round() as u32).min(1023)
}

// ---- results ----

/// RM section 9.1: "10-bit resolution", and an input range of 0 to VDDA.
#[test]
fn a_result_is_the_voltage_of_the_pin_as_a_part_of_vdd_in_1024ths() {
    for (volts, expected) in [(0.0, 0), (1.0, 310), (1.65, 512), (3.0, 931), (3.3, 1023)] {
        let mut b = Bench::with_inputs(&[(2, volts)]);
        b.convert(0);
        assert_eq!(b.data(), expected, "{volts} V");
        assert_eq!(b.found(), []);
    }
}

/// DS table 2-1: A0 to A7 are PA2, PA1, PC4, PD2, PD3, PD5, PD6 and PD4.
#[test]
fn every_channel_reads_its_own_pin() {
    let pads = ["PA2", "PA1", "PC4", "PD2", "PD3", "PD5", "PD6", "PD4"];
    for (channel, pad) in pads.into_iter().enumerate() {
        let mut b = Bench::new();
        let (net, gnd) = (b.mcu.pad(pad).unwrap(), b.mcu.rails.gnd);
        b.mcu.sim.source_add(net, gnd, 1.2);
        b.list(&[channel]).convert(0);
        assert_eq!(b.data(), scaled(1.2), "{pad}");
    }
}

/// RM section 9.2.2 and DS table 3-5: channel 8 is Vref, 1.2 V.
#[test]
fn channel_8_is_the_internal_reference() {
    let mut b = Bench::new();
    b.list(&[8]).convert(0);
    assert_eq!(b.data(), scaled(1.2));
}

/// RM sections 9.2.2 and 9.3.2: channel 9 is Vcal, 2/4 of AVDD with CALVOL at
/// 01, as after a reset, and 3/4 with 10. The other values are "Invalid".
#[test]
fn channel_9_is_the_part_of_vdd_that_calvol_selects() {
    let mut b = Bench::new();
    b.list(&[9]).convert(0);
    assert_eq!(b.data(), 512);
    b.set(reg::CTLR1, 0b10 << 25).set(reg::CTLR2, ADON | GO);
    assert_eq!(b.data(), 768);
    for calvol in [0b00, 0b11] {
        b.set(reg::CTLR1, calvol << 25);
        b.refuses(reg::CTLR2, ADON | GO, "invalid CALVOL");
    }
}

/// RM table 9-1: a left-aligned result has D9 in bit 15.
#[test]
fn align_puts_the_result_at_the_upper_end() {
    let mut b = Bench::with_inputs(&[(2, 1.0)]);
    b.convert(ALIGN);
    assert_eq!(b.data(), 310 << 6);
}

/// "Never silently wrong": noise is no result.
#[test]
fn a_floating_pin_is_a_finding() {
    let mut b = Bench::new().allowing(FindingKind::FloatingInput);
    b = b.allowing(FindingKind::UndefinedRegister);
    b.list(&[2]).convert(0);
    b.until_flag(EOC);
    assert_eq!(b.found(), [FindingKind::FloatingInput]);
    b.get(reg::RDATAR);
    assert_eq!(b.found(), [FindingKind::FloatingInput, FindingKind::UndefinedRegister]);
}

// ---- timing ----

/// RM sections 9.2.2 and 9.3.5: the sampling time and 11 cycles of ADCCLK.
#[test]
fn a_conversion_takes_its_channels_sampling_time_and_11_cycles() {
    for (smp, sampling) in (0..).zip([3, 9, 15, 30, 43, 57, 73, 241]) {
        let mut b = Bench::with_inputs(&[(2, 1.0)]);
        let start = b.set(reg::SAMPTR[1], smp << 6).convert(0);
        assert_eq!(b.until_flag(EOC) - start, 2 * (sampling + 11), "SMP2 at {smp}");
    }
}

/// RM section 3.4.2: ADCPRE divides HCLK by 2 to 128. ch32fun's names of the
/// values, such as RCC_ADCPRE_DIV12 for 0xA000, have the bits where they are in
/// the register.
#[test]
fn adcclk_is_hclk_by_adcpre() {
    let dividers = [
        [2, 2, 2, 2, 4, 8, 16, 32],
        [4, 4, 4, 4, 8, 16, 32, 64],
        [6, 6, 6, 6, 12, 24, 48, 96],
        [8, 8, 8, 8, 16, 32, 64, 128],
    ];
    for (adcpre, divider) in (0..).zip(dividers.into_iter().flatten()) {
        let mut b = Bench::with_inputs(&[(2, 1.0)]).allowing(FindingKind::ClockFrequency);
        set(&mut b.mcu, RCC_CFGR0, 0x20 | adcpre << 11);
        let start = b.convert(0);
        assert_eq!(b.until_flag(EOC) - start, 14 * divider, "ADCPRE at {adcpre:#07b}");
        // DS table 3-23: 1 MHz at least.
        let slow = if divider > 8 { vec![FindingKind::ClockFrequency] } else { vec![] };
        assert_eq!(b.found(), slow, "ADCPRE at {adcpre:#07b}");
    }
}

/// DS table 3-23: at most 6 MHz from 2.8 V, 12 MHz from 3.2 V and 24 MHz from
/// 4.5 V. ADCCLK is 12 MHz or 24 MHz here.
#[test]
fn an_adcclk_too_fast_for_vdd_is_a_finding() {
    for (volts, hpre, is_fast) in
        [(3.1, 0, true), (3.3, 0, false), (2.9, 0b0001, false), (5.0, 0, false)]
    {
        let mut b = Bench::with_inputs(&[(2, 1.0)]).allowing(FindingKind::ClockFrequency);
        b.mcu.volts_set(volts);
        set(&mut b.mcu, RCC_CFGR0, hpre << 4);
        b.power_up(EXTSEL).pass(2 * TSTAB).set(reg::CTLR2, ADON | GO);
        let expected = if is_fast { vec![FindingKind::ClockFrequency] } else { vec![] };
        assert_eq!(b.found(), expected, "{volts} V");
    }
}

/// The voltage counts as the sampling ends, after 241 cycles of ADCCLK.
#[test]
fn a_conversion_takes_the_voltage_at_the_end_of_its_sampling() {
    let mut b = Bench::new();
    let pin = bench(&mut b.mcu, "PC4");
    b.mcu.drive(pin, Drive::Low);
    b.list(&[2]).set(reg::SAMPTR[1], 0b111 << 6).convert(0);
    b.pass(400);
    b.mcu.drive(pin, Drive::High);
    b.pass(90);
    b.mcu.drive(pin, Drive::Low);
    assert_eq!(b.data(), 1023);
}

/// RM section 9.2.2 and DS table 3-23: "a delay period tSTAB is required", 7
/// µs.
#[test]
fn a_conversion_within_tstab_is_a_finding() {
    for (cycles, expected) in [(TSTAB - 1, vec![FindingKind::SetupTime]), (TSTAB, vec![])] {
        let mut b = Bench::with_inputs(&[(2, 1.0)]).allowing(FindingKind::SetupTime);
        b.set(reg::CTLR2, ADON | EXTSEL).pass(cycles).set(reg::CTLR2, ADON | GO);
        assert_eq!(b.found(), expected);
    }
}

// ---- starts, flags and modes ----

/// RM section 9.3.1: STRT as it starts, EOC as it ends, and writing 0 clears a
/// flag, as does a read of ADC_RDATAR for EOC. Writing 1 "is not valid".
#[test]
fn a_single_conversion_sets_strt_and_eoc() {
    let mut b = Bench::with_inputs(&[(2, 1.0)]);
    let start = b.convert(0);
    assert_eq!(b.get(reg::STATR), STRT);
    assert_eq!(b.get(reg::CTLR2), ADON | EXTSEL, "hardware clears SWSTART");
    assert_eq!(b.until_flag(EOC) - start, CONVERSION);
    b.set(reg::STATR, !STRT);
    assert_eq!(b.get(reg::STATR), EOC);
    b.get(reg::RDATAR);
    assert_eq!(b.get(reg::STATR), 0);
    b.set(reg::STATR, 0x1F).pass(100);
    assert_eq!(b.get(reg::STATR), 0);
}

/// RM section 9.3.3: "when this bit is 1, writing 1 will start the conversion",
/// and "no new conversion is initiated if there are any other bits sent for
/// change".
#[test]
fn setting_adon_again_starts_a_conversion_unless_something_else_changes() {
    let mut b = Bench::with_inputs(&[(2, 1.0)]);
    b.power_up(0);
    assert_eq!(b.get(reg::STATR), 0);
    b.set(reg::CTLR2, ADON | ALIGN).pass(CONVERSION);
    assert_eq!(b.get(reg::STATR), 0);
    b.set(reg::CTLR2, ADON | ALIGN);
    assert_eq!(b.data(), 310 << 6);
}

/// RM section 9.2.4: without SCAN "only one conversion is executed", and with
/// it all channels of ADC_RSQRx, "one by one".
#[test]
fn scan_converts_the_whole_sequence() {
    let inputs = [(2, 1.0), (4, 2.0), (7, 3.0)];
    let mut b = Bench::with_inputs(&inputs);
    let start = b.convert(0);
    assert_eq!(b.until_flag(EOC) - start, CONVERSION);
    assert_eq!(b.get(reg::RDATAR), scaled(1.0));
    b.set(reg::CTLR1, SCAN).set(reg::CTLR2, ADON | GO);
    for (_, volts) in inputs {
        b.pass(CONVERSION - 1);
        assert_eq!(b.get(reg::STATR) & EOC, 0);
        b.pass(1);
        assert_eq!(b.get(reg::STATR) & EOC != 0, volts == 3.0, "EOC is the group's");
        assert_eq!(b.get(reg::RDATAR), scaled(volts));
    }
}

/// RM sections 9.3.9 to 9.3.11: L and SQ1 to SQ16.
#[test]
fn a_sequence_has_up_to_16_conversions_in_any_order() {
    let mut b = Bench::new();
    for channel in 0..8 {
        b.supply(channel, 0.4 * channel as f64);
    }
    let channels = [7, 6, 5, 4, 3, 2, 1, 0, 0, 2, 4, 6, 1, 3, 5, 7];
    b.list(&channels).set(reg::CTLR1, SCAN).convert(0);
    for channel in channels {
        b.pass(CONVERSION);
        assert_eq!(b.get(reg::RDATAR), scaled(0.4 * channel as f64));
    }
    assert_eq!(b.pass(100).get(reg::STATR), STRT);
}

/// RM section 9.2.4: CONT repeats "until CONT clears 0".
#[test]
fn a_continuous_sequence_repeats_until_cont_is_cleared() {
    let mut b = Bench::with_inputs(&[(2, 1.0), (4, 2.0)]);
    let start = b.set(reg::CTLR1, SCAN).convert(CONT);
    for round in 1..=3 {
        assert_eq!(b.until_flag(EOC) - start, round * 2 * CONVERSION);
        assert_eq!(b.get(reg::RDATAR), scaled(2.0));
    }
    b.set(reg::CTLR2, ADON | EXTSEL).pass(2 * CONVERSION).get(reg::RDATAR);
    b.pass(4 * CONVERSION);
    assert_eq!(b.get(reg::STATR) & EOC, 0);
}

/// RM section 9.2.4, the example of the intermittent mode of a rule group: each
/// trigger converts DISCNUM + 1 channels, and EOC comes with the last. The
/// example has DISCNUM at 3 for three channels, but section 9.3.2 has 0 for one
/// and 7 for eight.
#[test]
fn with_discen_each_start_converts_a_part_of_the_sequence() {
    let mut b = Bench::with_inputs(&[(1, 0.5), (3, 1.0), (2, 1.5), (5, 2.0), (4, 2.5)]);
    b.set(reg::CTLR1, SCAN | DISCEN | 2 << 13).power_up(EXTSEL);
    for (last, eoc) in [(1.5, 0), (2.5, EOC), (1.5, 0)] {
        b.set(reg::CTLR2, ADON | GO).pass(4 * CONVERSION);
        assert_eq!(b.get(reg::STATR) & EOC, eoc);
        assert_eq!(b.get(reg::RDATAR), scaled(last));
    }
}

/// RM section 9.2.2: "By clearing the ADON bit to 0, the current conversion can
/// be terminated".
#[test]
fn clearing_adon_stops_the_conversions() {
    let mut b = Bench::with_inputs(&[(2, 1.0)]);
    b.convert(CONT);
    b.set(reg::CTLR2, 0).pass(200);
    assert_eq!(b.get(reg::STATR), STRT);
}

// ---- triggers ----

/// RM table 9-3: EXTSEL selects TRGO, CC1 or CC2 of TIM1 or TIM2.
#[test]
fn an_edge_of_a_timer_starts_the_sequence() {
    for (extsel, timer) in [(0b000, 1), (0b011, 2)] {
        let mut b = Bench::with_inputs(&[(2, 1.0)]);
        b.power_up(EXTTRIG | extsel << 17).trigger(3 - timer).pass(100);
        assert_eq!(b.get(reg::STATR), 0, "the other timer's TRGO");
        b.trigger(timer);
        assert_eq!(b.data(), scaled(1.0), "EXTSEL at {extsel:#05b}");
    }
    for (extsel, timer, channel) in [(0b001, 1, 1), (0b010, 1, 2), (0b100, 2, 1), (0b101, 2, 2)] {
        let mut b = Bench::with_inputs(&[(2, 1.0)]);
        b.output(timer, channel, FORCED_LOW, CCE).power_up(EXTTRIG | extsel << 17);
        b.output(timer, channel, FORCED_HIGH, CCE);
        assert_eq!(b.data(), scaled(1.0), "EXTSEL at {extsel:#05b}");
        b.output(timer, channel, FORCED_LOW, CCE).pass(100);
        assert_eq!(b.get(reg::STATR) & EOC, 0, "a falling edge");
        b.output(timer, channel, FORCED_LOW, CCE | CCP);
        assert_eq!(b.data(), scaled(1.0), "after CCxP");
    }
}

/// RM table 9-4: JEXTSEL selects CC3 or CC4 of TIM1 or TIM2.
#[test]
fn an_edge_of_a_timer_starts_the_injected_group() {
    for (jextsel, timer, channel) in [(0b000, 1, 3), (0b001, 1, 4), (0b010, 2, 3), (0b011, 2, 4)] {
        let mut b = Bench::with_inputs(&[(2, 1.0)]);
        b.injected_list(&[2]).output(timer, channel, FORCED_LOW, CCE);
        b.power_up(JEXTTRIG | jextsel << 12).output(timer, channel, FORCED_HIGH, CCE);
        b.until_flag(JEOC);
        assert_eq!(b.injected(), [scaled(1.0)], "JEXTSEL at {jextsel:#05b}");
    }
}

/// RM tables 7-13, 7-14, 9-3 and 9-4: PD3 or PC2 starts the sequence, and PD1
/// or PA2 the injected group, as ADC_ETRGREG_RM and ADC_ETRGINJ_RM have it.
/// "Only its rising edge can start the conversion" (section 9.2.3).
#[test]
fn a_rising_edge_of_the_pin_that_afio_selects_starts_a_group() {
    // SWCFG at 100 gives PD1 to the port.
    const SWD_OFF: u32 = 0b100 << 24;
    for (pcfr1, pad, other, injected) in [
        (0, "PD3", "PC2", false),
        (1 << 18, "PC2", "PD3", false),
        (0, "PD1", "PA2", true),
        (1 << 17, "PA2", "PD1", true),
    ] {
        let mut b = Bench::with_inputs(&[(2, 1.0)]);
        set(&mut b.mcu, AFIO_PCFR1, SWD_OFF | pcfr1);
        let [pin, other] = [pad, other].map(|pad| bench(&mut b.mcu, pad));
        b.mcu.drive(pin, Drive::Low);
        b.mcu.drive(other, Drive::Low);
        let (trigger, flag) =
            if injected { (JEXTTRIG | 0b110 << 12, JEOC) } else { (EXTTRIG | 0b110 << 17, EOC) };
        b.injected_list(&[2]).power_up(trigger);
        b.mcu.drive(other, Drive::High);
        assert_eq!(b.pass(100).get(reg::STATR), 0, "the pin that is not selected");
        b.mcu.drive(pin, Drive::High);
        b.until_flag(flag);
        b.set(reg::STATR, 0);
        b.mcu.drive(pin, Drive::Low);
        assert_eq!(b.pass(100).get(reg::STATR), 0, "a falling edge of {pad}");
        assert_eq!(b.found(), []);
    }
}

#[test]
fn a_floating_trigger_pin_is_a_finding() {
    let mut b = Bench::with_inputs(&[(2, 1.0)]).allowing(FindingKind::FloatingInput);
    b.power_up(EXTTRIG | 0b110 << 17);
    assert_eq!(b.found(), [FindingKind::FloatingInput]);
}

/// RM section 9.3.3: EXTTRIG clear turns "off the external event activation
/// function".
#[test]
fn a_disabled_trigger_starts_nothing() {
    let mut b = Bench::with_inputs(&[(2, 1.0)]);
    b.power_up(0).trigger(1).pass(100);
    assert_eq!(b.get(reg::STATR), 0);
}

/// RM section 9.3.15: ADC_DLYR delays the triggers of one group by cycles of
/// ADCCLK.
#[test]
fn dlyr_delays_the_triggers_of_one_group() {
    let delay = |dlyr| {
        let mut b = Bench::with_inputs(&[(2, 1.0)]);
        b.set(reg::DLYR, dlyr).power_up(EXTTRIG).trigger(1);
        let start = b.cycle();
        b.until_flag(EOC) - start
    };
    let without = delay(0);
    assert_eq!(delay(100) - without, 200);
    assert_eq!(delay(DLYSRC | 100), without, "the delay is the injected group's");

    let delay = |dlyr| {
        let mut b = Bench::with_inputs(&[(2, 1.0)]);
        b.injected_list(&[2]).set(reg::DLYR, dlyr).output(1, 3, FORCED_LOW, CCE);
        b.power_up(JEXTTRIG).output(1, 3, FORCED_HIGH, CCE);
        let start = b.cycle();
        b.until_flag(JEOC) - start
    };
    assert_eq!(delay(DLYSRC | 0x1FF) - delay(0x1FF), 2 * 0x1FF);
}

// ---- the injected group ----

/// RM sections 9.2.4 and 9.3.12: JSWSTART converts the group, whose results go
/// to ADC_IDATARx, and JEOC and EOC rise after the last.
#[test]
fn jswstart_converts_the_injected_group() {
    let mut b = Bench::with_inputs(&[(1, 0.5), (2, 1.0), (3, 1.5), (4, 2.0)]);
    b.injected_list(&[4, 3, 2, 1]).set(reg::CTLR1, SCAN).power_up(JEXTSEL);
    b.set(reg::CTLR2, ADON | INJECT);
    let start = b.cycle();
    assert_eq!(b.get(reg::STATR), JSTRT);
    assert_eq!(b.get(reg::CTLR2), ADON | JEXTSEL, "hardware clears JSWSTART");
    assert_eq!(b.until_flag(JEOC) - start, 4 * CONVERSION);
    assert_eq!(b.get(reg::STATR), JSTRT | JEOC | EOC);
    assert_eq!(b.injected(), [2.0, 1.5, 1.0, 0.5].map(scaled));
}

/// RM section 9.3.12: with JL at 2 the ADC converts JSQ2, JSQ3 and JSQ4, 7, 3
/// and 7 in the manual's example.
#[test]
fn a_shorter_injected_group_starts_at_a_later_field() {
    let mut b = Bench::with_inputs(&[(2, 1.0), (3, 1.5), (7, 3.0)]);
    b.set(reg::ISQR, 0b10_00111_00011_00111_00010).set(reg::CTLR1, SCAN).power_up(JEXTSEL);
    b.set(reg::CTLR2, ADON | INJECT).until_flag(JEOC);
    assert_eq!(b.injected(), [scaled(3.0), scaled(1.5), scaled(3.0), 0]);
}

/// RM section 9.3.6 and tables 9-1 and 9-2: a result has its offset subtracted.
/// It is signed, and left-aligned it has the sign in bit 15 and D9 in bit 14.
#[test]
fn an_injected_result_has_its_offset_subtracted_and_a_sign() {
    for (offset, align, expected) in [
        (100, 0, 210),
        (400, 0, 0xFFFF & -90_i32 as u32),
        (100, ALIGN, 210 << 5),
        (400, ALIGN, 0xFFFF & (-90_i32 << 5) as u32),
    ] {
        let mut b = Bench::with_inputs(&[(2, 1.0)]);
        b.injected_list(&[2]).set(reg::IOFR[0], offset).power_up(JEXTSEL | align);
        b.set(reg::CTLR2, ADON | INJECT | align).until_flag(JEOC);
        assert_eq!(b.injected(), [expected]);
    }
}

/// RM section 9.2.4: "the current conversion is reset", and the "last
/// interrupted rule group channel conversion is resumed after". The note has 2
/// cycles of ADCCLK from one group to the other with a prescaler of 2, and 1
/// with 4 to 8.
#[test]
fn an_injected_group_interrupts_the_regular_sequence() {
    for (adcpre, divider, gap) in [(0, 2, 2), (0b01000, 4, 1)] {
        let mut b = Bench::with_inputs(&[(2, 1.0), (4, 2.0)]);
        set(&mut b.mcu, RCC_CFGR0, 0x20 | adcpre << 11);
        b.supply(1, 0.5);
        b.injected_list(&[1]).set(reg::CTLR1, SCAN).convert(JEXTSEL);
        // Within the second channel.
        b.pass(20 * divider).set(reg::CTLR2, ADON | EXTSEL | INJECT);
        let start = b.cycle();
        assert_eq!(b.until_flag(JEOC) - start, (gap + 14) * divider);
        assert_eq!(b.injected(), [scaled(0.5)]);
        assert_eq!(b.get(reg::RDATAR), scaled(1.0));
        assert_eq!(b.until_flag(EOC) - start, 2 * (gap + 14) * divider);
        assert_eq!(b.get(reg::RDATAR), scaled(2.0));
    }
}

/// RM section 9.2.4: a regular start in the meantime does not interrupt the
/// group, and "the rule sequence conversion is executed again after".
#[test]
fn a_regular_start_waits_for_the_injected_group() {
    let mut b = Bench::with_inputs(&[(2, 1.0)]);
    b.supply(1, 0.5);
    b.injected_list(&[1]).power_up(EXTSEL | JEXTSEL).set(reg::CTLR2, ADON | EXTSEL | INJECT);
    let start = b.cycle();
    b.pass(10).set(reg::CTLR2, ADON | GO | JEXTSEL);
    assert_eq!(b.get(reg::CTLR2) & SWSTART, SWSTART, "until the conversion starts");
    b.until_flag(JEOC);
    assert_eq!(b.get(reg::STATR), STRT | JSTRT | JEOC | EOC);
    assert_eq!(b.get(reg::CTLR2) & SWSTART, 0);
    b.set(reg::STATR, 0);
    assert_eq!(b.until_flag(EOC) - start, 2 * CONVERSION + 4);
    assert_eq!(b.get(reg::RDATAR), scaled(1.0));
}

/// RM section 9.2.4: with JAUTO the group follows the sequence "automatically".
#[test]
fn jauto_converts_the_injected_group_after_the_regular_one() {
    let mut b = Bench::with_inputs(&[(2, 1.0), (4, 2.0)]);
    b.supply(1, 0.5);
    let start = b.injected_list(&[1, 2]).set(reg::CTLR1, SCAN | JAUTO).convert(0);
    assert_eq!(b.until_flag(JEOC) - start, 4 * CONVERSION + 4);
    assert_eq!(b.injected(), [scaled(0.5), scaled(1.0)]);
    // With CONT, both repeat.
    b.set(reg::STATR, 0).set(reg::CTLR2, ADON | GO | CONT);
    let start = b.cycle();
    b.until_flag(JEOC);
    b.set(reg::STATR, 0);
    assert_eq!(b.until_flag(JEOC) - start, 8 * CONVERSION + 12);
}

/// RM section 9.2.4, the example of intermittent mode of an injected group: one
/// channel for each trigger, and EOC and JEOC after the last.
#[test]
fn with_jdiscen_each_start_converts_one_injected_channel() {
    let mut b = Bench::with_inputs(&[(1, 0.5), (3, 1.5), (2, 1.0)]);
    b.injected_list(&[1, 3, 2]).set(reg::CTLR1, SCAN | JDISCEN).power_up(JEXTSEL);
    for flags in [JSTRT, JSTRT, JSTRT | JEOC | EOC] {
        b.set(reg::CTLR2, ADON | INJECT).pass(2 * CONVERSION);
        assert_eq!(b.get(reg::STATR), flags);
    }
    assert_eq!(b.injected(), [0.5, 1.5, 1.0].map(scaled));
}

/// RM section 9.2.4(4): with CONT, an injected channel sets JEOC again and
/// again, on which ch32fun's example adc_injection counts.
#[test]
fn with_cont_the_injected_group_repeats() {
    let mut b = Bench::with_inputs(&[(1, 0.5), (3, 1.5)]);
    b.injected_list(&[1, 3]).set(reg::CTLR1, SCAN).power_up(JEXTSEL | CONT);
    b.set(reg::CTLR2, ADON | INJECT | CONT);
    let start = b.cycle();
    for round in 1..=3 {
        assert_eq!(b.until_flag(JEOC) - start, round * 2 * CONVERSION);
        b.set(reg::STATR, 0);
    }
}

// ---- watchdog, interrupts and DMA ----

/// RM section 9.2.5: AWD for a result below the low or above the high
/// threshold.
#[test]
fn the_watchdog_flags_a_result_outside_its_window() {
    for (low, high, awd) in
        [(310, 310, 0), (311, 1023, AWD), (0, 309, AWD), (0, 1023, 0), (0, 310, 0)]
    {
        let mut b = Bench::with_inputs(&[(2, 1.0)]);
        b.set(reg::WDLTR, low).set(reg::WDHTR, high).set(reg::CTLR1, AWDEN).convert(ALIGN);
        b.until_flag(EOC);
        assert_eq!(b.get(reg::STATR) & AWD, awd, "{low} to {high}");
    }
}

/// RM table 9-6: AWDEN is for regular channels, JAWDEN for injected ones, and
/// AWDSGL for the one of AWDCH.
#[test]
fn the_watchdog_guards_the_channels_of_table_9_6() {
    for (ctlr1, regular, injected) in [
        (0, 0, 0),
        (AWDEN, AWD, 0),
        (JAWDEN, 0, AWD),
        (AWDEN | JAWDEN, AWD, AWD),
        (AWDEN | JAWDEN | AWDSGL | 2, AWD, 0),
        (AWDEN | JAWDEN | AWDSGL | 1, 0, AWD),
        (AWDEN | AWDSGL | 1, 0, 0),
    ] {
        let mut b = Bench::with_inputs(&[(2, 1.0)]);
        b.supply(1, 1.0);
        b.injected_list(&[1]).set(reg::WDLTR, 500).set(reg::CTLR1, ctlr1).convert(JEXTSEL);
        b.until_flag(EOC);
        assert_eq!(b.get(reg::STATR) & AWD, regular, "{ctlr1:#x}");
        b.set(reg::STATR, 0).set(reg::CTLR2, ADON | EXTSEL | INJECT).until_flag(JEOC);
        assert_eq!(b.get(reg::STATR) & AWD, injected, "{ctlr1:#x}");
    }
}

/// RM section 9.3.7: a change of the thresholds in a conversion takes "effect
/// at the next conversion".
#[test]
fn new_thresholds_count_from_the_next_conversion() {
    let mut b = Bench::with_inputs(&[(2, 1.0)]);
    b.set(reg::CTLR1, AWDEN).convert(0);
    b.set(reg::WDLTR, 500).until_flag(EOC);
    assert_eq!(b.get(reg::STATR) & AWD, 0);
    b.set(reg::CTLR2, ADON | GO).until_flag(AWD);
}

/// RM section 9.3.2: "In scan mode, this interrupt will abort the scan if it
/// occurs." How is left open. After the last conversion there is nothing to
/// abort.
#[test]
fn an_alarm_with_awdie_during_a_scan_is_a_fault() {
    let mut b = Bench::with_inputs(&[(2, 1.0), (4, 2.0)]);
    b.set(reg::WDHTR, 500).set(reg::CTLR1, SCAN | AWDEN | AWDIE).convert(0);
    b.until_flag(EOC);
    assert_eq!(b.get(reg::STATR) & AWD, AWD);
    b.set(reg::WDHTR, 100).set(reg::CTLR2, ADON | GO);
    assert!(b.stops_within(2 * CONVERSION).contains("aborts the scan"));
}

/// RM section 9.3.2: EOCIE, JEOCIE and AWDIE.
#[test]
fn each_flag_with_an_enable_requests_the_interrupt() {
    for (enable, flag) in [(EOCIE, EOC), (JEOCIE, JEOC), (AWDIE, AWD)] {
        let mut b = Bench::with_inputs(&[(2, 1.0)]);
        b.injected_list(&[2]).set(reg::WDLTR, 500);
        b.set(reg::CTLR1, JAWDEN | (EOCIE | JEOCIE | AWDIE) & !enable).power_up(JEXTSEL);
        b.set(reg::CTLR2, ADON | INJECT).until_flag(JEOC);
        b.set(reg::STATR, flag).pass(2);
        assert!(!b.is_requesting(), "{flag:#x} without its enable");
        b.set(reg::CTLR1, JAWDEN | enable).pass(2);
        assert!(b.is_requesting(), "{flag:#x}");
        b.set(reg::STATR, !flag).pass(2);
        assert!(!b.is_requesting(), "{flag:#x} cleared");
    }
}

/// RM section 9.2.2 and table 8-2: the end of a regular conversion requests
/// channel 1 of the DMA, which reads ADC_RDATAR. An injected one does not.
#[test]
fn the_dma_moves_each_regular_result() {
    const BUFFER: u32 = 0x2000_0400;
    let mut b = Bench::with_inputs(&[(2, 1.0), (4, 2.0), (7, 3.0)]);
    // DMA_CNTR1, DMA_PADDR1, DMA_MADDR1 and DMA_CFGR1: half-words, MINC and EN.
    for (offset, value) in [(0x0C, 6), (0x10, ADC + reg::RDATAR), (0x14, BUFFER), (0x08, 0x581)] {
        set(&mut b.mcu, DMA1 + offset, value);
    }
    b.injected_list(&[4]).set(reg::CTLR1, SCAN).power_up(DMA | EXTSEL | JEXTSEL);
    b.set(reg::CTLR2, ADON | DMA | EXTSEL | INJECT).pass(2 * CONVERSION);
    assert_eq!(read(&mut b.mcu, DMA1 + 0x0C), 6);
    for _ in 0..2 {
        b.set(reg::CTLR2, ADON | DMA | GO | JEXTSEL).pass(4 * CONVERSION);
    }
    assert_eq!(read(&mut b.mcu, DMA1 + 0x0C), 0);
    let expected = [1.0, 2.0, 3.0, 1.0, 2.0, 3.0].map(scaled);
    let moved: [u32; 6] =
        std::array::from_fn(|i| b.mcu.read(BUFFER + 2 * i as u32, Size::Half).unwrap());
    assert_eq!(moved, expected);
}

// ---- calibration ----

/// RM section 9.2.2: RSTCAL and CAL stay set until hardware clears them, and
/// the calibration code goes to ADC_RDATAR, for which no value is given.
#[test]
fn a_calibration_clears_its_bits_and_leaves_its_code() {
    let mut b = Bench::with_inputs(&[(2, 1.0)]).allowing(FindingKind::UndefinedRegister);
    b.power_up(EXTSEL);
    for bit in [RSTCAL, CAL] {
        b.set(reg::CTLR2, ADON | EXTSEL | bit);
        assert_eq!(b.get(reg::CTLR2), ADON | EXTSEL | bit);
        b.pass(300);
        assert_eq!(b.get(reg::CTLR2), ADON | EXTSEL);
    }
    assert_eq!(b.found(), []);
    b.get(reg::RDATAR);
    assert_eq!(b.found(), [FindingKind::UndefinedRegister]);
    b.set(reg::CTLR2, ADON | GO);
    assert_eq!(b.data(), scaled(1.0));
}

/// RM section 9.2.2: "ADON=1 for more than at least two ADC clock cycles"
/// before a calibration.
#[test]
fn a_calibration_right_after_adon_is_a_finding() {
    for (cycles, expected) in [(3, vec![FindingKind::SetupTime]), (4, vec![])] {
        let mut b = Bench::new().allowing(FindingKind::SetupTime);
        b.set(reg::CTLR2, ADON).pass(cycles).set(reg::CTLR2, ADON | CAL);
        assert_eq!(b.found(), expected);
    }
}

/// The documents have no time for either, and nothing on what a start or a
/// change of the bits does meanwhile.
#[test]
fn a_calibration_that_is_disturbed_is_a_fault() {
    let calibrating = |bit| {
        let mut b = Bench::with_inputs(&[(2, 1.0)]);
        b.power_up(EXTSEL).set(reg::CTLR2, ADON | EXTSEL | bit);
        b
    };
    calibrating(CAL).refuses(reg::CTLR2, ADON | GO | CAL, "during a calibration");
    calibrating(CAL).refuses(reg::CTLR2, ADON | EXTSEL, "before hardware clears it");
    calibrating(RSTCAL).refuses(reg::CTLR2, ADON | EXTSEL | CAL, "before hardware clears it");
    // Clearing ADON ends it.
    let mut b = calibrating(CAL);
    b.set(reg::CTLR2, 0);
    assert_eq!(b.get(reg::CTLR2), 0);
    b.refuses(reg::CTLR2, CAL, "with ADON clear");
    b.power_up(EXTSEL).refuses(reg::CTLR2, ADON | CAL | RSTCAL, "RSTCAL together with CAL");
    let mut b = Bench::with_inputs(&[(2, 1.0)]);
    b.convert(0);
    b.refuses(reg::CTLR2, ADON | EXTSEL | CAL, "calibration of the ADC during a conversion");
}

// ---- clock, reset and faults ----

/// No document says what a conversion does without its clock.
#[test]
fn stopping_the_clock_is_a_fault_in_a_conversion_alone() {
    let mut b = Bench::with_inputs(&[(2, 1.0)]);
    b.convert(0);
    refused(&mut b.mcu, RCC_APB2PCENR, APB2 & !ADC1, "stopping the clock");
    b.until_flag(EOC);
    set(&mut b.mcu, RCC_APB2PCENR, APB2 & !ADC1);
    assert!(b.mcu.read(ADC, Size::Word).unwrap_err().to_string().contains("clock disabled"));
}

/// RM section 3.4.4: ADC1RST resets the ADC.
#[test]
fn a_reset_by_rcc_stops_the_adc() {
    let mut b = Bench::with_inputs(&[(2, 1.0)]);
    b.convert(CONT);
    b.pass(100);
    set(&mut b.mcu, RCC_APB2PRSTR, ADC1);
    set(&mut b.mcu, RCC_APB2PRSTR, 0);
    b.pass(100);
    for register in REGISTERS {
        assert_eq!(Some(b.get(register.offset)), register.reset, "{}", register.name);
    }
}

/// RM section 3.4.2: a reset of the chip puts ADCPRE back at 2.
#[test]
fn a_reset_of_the_chip_puts_the_prescaler_back() {
    let mut b = Bench::with_inputs(&[(2, 1.0)]);
    set(&mut b.mcu, RCC_CFGR0, 0x20 | 0b11000 << 11);
    b.mcu.reset(microsim_core::peripheral::Reset::Software).unwrap();
    wait(&mut b.mcu, Time::from_ms(20));
    set(&mut b.mcu, RCC_APB2PCENR, APB2);
    let start = b.list(&[2]).convert(0);
    assert_eq!(b.until_flag(EOC) - start, CONVERSION);
}

#[test]
fn registers_take_words_and_results_are_read_as_half_words_too() {
    let mut b = Bench::with_inputs(&[(2, 1.0)]);
    b.convert(0);
    b.until_flag(EOC);
    assert_eq!(b.mcu.read(ADC + reg::RDATAR, Size::Half), Ok(scaled(1.0)));
    assert!(b.mcu.read(ADC + reg::STATR, Size::Half).is_err());
    assert!(b.mcu.write(ADC + reg::STATR, Size::Byte, 0).is_err());
    b.set(reg::RDATAR, 1).set(reg::IDATAR[0], 1);
    assert_eq!([b.get(reg::RDATAR), b.get(reg::IDATAR[0])], [scaled(1.0), 0], "read-only");
}

/// RM section 9.3: the reserved bits, and tables 9-4, 9-5 and 9-7.
#[test]
fn what_is_reserved_or_makes_no_sense_is_a_fault() {
    let on = || {
        let mut b = Bench::with_inputs(&[(2, 1.0), (4, 2.0)]);
        b.injected_list(&[2, 4]).power_up(EXTSEL | JEXTSEL);
        b
    };
    let reserved = [
        (reg::CTLR1, 1 << 16),
        (reg::CTLR1, 1 << 24),
        (reg::CTLR2, 1 << 4),
        (reg::CTLR2, 1 << 23),
        (reg::SAMPTR[0], 1 << 18),
        (reg::SAMPTR[1], 1 << 30),
        (reg::IOFR[3], 1 << 10),
        (reg::WDHTR, 1 << 10),
        (reg::WDLTR, 1 << 10),
        (reg::RSQR[0], 1 << 24),
        (reg::RSQR[1], 1 << 30),
        (reg::ISQR, 1 << 22),
        (reg::DLYR, 1 << 10),
    ];
    for (register, value) in reserved {
        on().refuses(register, value, "a reserved bit");
    }
    on().refuses(reg::CTLR1, AWDEN | AWDSGL | 10, "a reserved channel");
    for jextsel in [0b100, 0b101] {
        on().refuses(reg::CTLR2, ADON | JEXTTRIG | jextsel << 12, "a reserved trigger");
    }
    on().list(&[10]).refuses(reg::CTLR2, ADON | GO, "a reserved channel");

    let modes = [
        (SCAN | DISCEN | JDISCEN, 0, "DISCEN together with JDISCEN"),
        (SCAN | DISCEN, CONT, "together with CONT"),
        (SCAN | JDISCEN, CONT, "together with CONT"),
        (SCAN | JAUTO | DISCEN, 0, "JAUTO together with"),
        (JAUTO, 0, "JAUTO without SCAN"),
        (SCAN | JAUTO, JEXTTRIG, "together with JEXTTRIG"),
        (DISCEN, 0, "without SCAN"),
    ];
    for (ctlr1, extra, text) in modes {
        let mut b = on();
        b.set(reg::CTLR1, ctlr1).refuses(reg::CTLR2, ADON | GO | JEXTSEL | extra, text);
    }
    for (ctlr1, text) in [(JDISCEN, "without SCAN"), (SCAN | JAUTO, "injected group with JAUTO")] {
        on().set(reg::CTLR1, ctlr1).refuses(reg::CTLR2, ADON | INJECT | EXTSEL, text);
    }

    on().refuses(reg::CTLR2, ADON | GO | INJECT, "SWSTART together with JSWSTART");
    on().refuses(reg::CTLR2, ADON | SWSTART, "another trigger selected");
    on().refuses(reg::CTLR2, ADON | JSWSTART, "another trigger selected");
    on().refuses(reg::CTLR2, GO, "with ADON clear");
    on().set(reg::CTLR2, 0).refuses(reg::CTLR2, ADON | GO, "the write that sets ADON");
    on().set(reg::DLYR, 5).refuses(reg::CTLR2, ADON | GO, "with ADC_DLYR");
}

/// RM sections 9.2.2, 9.2.4 and 9.3.4 leave open, or rule out, what these do.
#[test]
fn a_start_or_a_change_during_a_conversion_is_a_fault() {
    let busy = || {
        let mut b = Bench::with_inputs(&[(2, 1.0)]);
        b.injected_list(&[2]).convert(JEXTSEL);
        b.pass(4);
        b
    };
    busy().refuses(reg::CTLR2, ADON | GO | JEXTSEL, "during those of the same group");
    busy().refuses(reg::CTLR2, ADON | EXTSEL | JEXTSEL, "during those of the same group");
    busy().refuses(reg::CTLR2, ADON | EXTSEL | JEXTSEL | ALIGN, "settings during a conversion");
    busy().refuses(reg::CTLR1, SCAN, "settings during a conversion");
    busy().refuses(reg::RSQR[2], 4, "during a conversion");
    busy().refuses(reg::ISQR, 4, "during a conversion");
    busy().refuses(reg::SAMPTR[1], 1 << 6, "sampling time of the channel");
    busy().set(reg::SAMPTR[1], 1 << 9);
    busy().refuses(reg::CTLR2, ADON | EXTSEL | INJECT | CONT, "while the regular sequence waits");
    let mut b = busy();
    set(&mut b.mcu, RCC_CFGR0, 0x20 | 1 << 14);
    assert!(b.stops_within(CONVERSION).contains("a change of ADCPRE"));

    let mut b = Bench::with_inputs(&[(2, 1.0)]);
    b.power_up(EXTTRIG).trigger(1).pass(10).trigger(1);
    assert!(b.stops_within(10).contains("during those of the same group"));
    let mut b = Bench::with_inputs(&[(2, 1.0)]);
    b.set(reg::DLYR, 100).power_up(EXTTRIG).trigger(1).pass(10).trigger(1);
    assert!(b.stops_within(10).contains("while ADC_DLYR delays"));
}

/// DS table 3-23: the ADC works from a VDD of 2.8 V.
#[test]
fn a_conversion_below_2_8_v_is_a_fault() {
    let mut b = Bench::with_inputs(&[(2, 1.0)]);
    b.mcu.volts_set(2.75);
    b.power_up(EXTSEL).refuses(reg::CTLR2, ADON | GO, "below 2.8 V");
}
