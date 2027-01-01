//! Tests of the PY32L090's LPTIMs against its Reference Manual (Chinese) V0.2
//! ("RM"). The pins are those of the PY32L090 Datasheet V1.4 tables 3-3 to 3-6.
//!
//! With PCLK, a kernel cycle is an HCLK cycle. ENABLE set at cycle 100 with
//! PRESC at 0 enables the LPTIM at 103, and what is written with it arrives at
//! 106, in the model.

use microsim_core::FindingKind;
use microsim_core::sim::net::Level;

use super::*;
use crate::pwr::l090::testing::{Asleep, EXTI, PWR, RCC_BDCR, bench as asleep};
use crate::testing::{Bench, RCC_APBENR1, RCC_CCIPR, lsi_edge};
use crate::timer::tests::f040::alternate;
use crate::timer::tests::l090::{Comparators, history, input};
use crate::{Config, py32l090};

const LPTIM1: u32 = 0x4000_7C00;
const LPTIM2: u32 = 0x4000_9400;
/// RM section 10.1.3.
const IRQS: [(u32, u32); 2] = [(LPTIM1, 17), (LPTIM2, 18)];
/// RCC_APBENR1's LPTIM1EN and LPTIM2EN, section 6.4.11.
const CLOCKED: u32 = 0b11 << 30;
/// RCC_BDCR after reset with the LSI on, section 6.4.18.
const LSI_ON: u32 = 0x0200_2800 | 1 << 26;

/// PWR_CR1's, without which RCC_BDCR ignores writes: section 5.4.1.
const DBP: u32 = 1 << 8;

const LOW: Level = Level::Low;
const HIGH: Level = Level::High;

/// The chip at 5 V with its ports and both LPTIMs clocked, for a test of the
/// one at `base`.
fn chip(base: u32) -> Bench {
    let mut b = Bench::with(Config::new(py32l090::device()), base);
    b.mcu.volts_set(5.0);
    b.or(0x4002_1034, 0xF).or(RCC_APBENR1, CLOCKED | 1 << 28);
    b
}

/// What Puya's HAL_LPTIM_PWM_Start does, but at the cycle the chip is at.
fn start(b: &mut Bench, arr: u32, cmp: u32, start: u32) {
    b.set(reg::CR, ENABLE).set(reg::ARR, arr);
    if cmp != 0 {
        b.set(reg::CMP, cmp);
    }
    b.set(reg::CR, ENABLE | start);
}

fn found(b: &Bench) -> Vec<&'static str> {
    b.mcu.sim.findings().iter().map(|finding| finding.by).collect()
}

/// RM sections 24.3.7.1, 24.3.11 and 24.5: once enabled and started, the
/// counter counts once to LPTIM_ARR and is at 0 when it has stopped. CMPM and
/// ARRM request the interrupt.
#[test]
fn a_single_count_sets_cmpm_and_arrm_and_ends_at_zero() {
    for (base, irq) in IRQS {
        let mut b = chip(base);
        b.set(reg::IER, CMPM | ARRM).at(100);
        start(&mut b, 5, 2, SNGSTRT);
        assert_eq!(b.at(105).read(reg::CR), ENABLE | SNGSTRT);
        assert_eq!(b.at(106).read(reg::CR), ENABLE);
        let ok = ARROK | CMPOK;
        for (cycle, count, isr) in [
            (106, 0, ok),
            (107, 1, ok),
            (108, 2, ok | CMPM),
            (110, 4, ok | CMPM),
            (111, 5, ok | CMPM | ARRM),
            (112, 0, ok | CMPM | ARRM),
            (130, 0, ok | CMPM | ARRM),
        ] {
            b.at(cycle);
            assert_eq!((b.read(reg::CNT), b.read(reg::ISR)), (count, isr), "at {cycle}");
            assert_eq!(b.requests(irq), cycle > 108, "at {cycle}");
        }
        b.set(reg::ICR, ok | CMPM | ARRM);
        assert_eq!((b.read(reg::ISR), b.at(131).requests(irq)), (0, false));
    }
}

/// RM section 24.1: LPTIM1 counts with 32 bits and LPTIM2 with 16.
#[test]
fn lptim1_has_32_bits_and_lptim2_has_16() {
    let mut b = chip(LPTIM1);
    b.at(100);
    start(&mut b, 0x1_0002, 0x1_0000, CNTSTRT);
    b.at(106 + 0xFFFF);
    assert_eq!((b.read(reg::CNT), b.read(reg::ISR) & CMPM), (0xFFFF, 0));
    b.at(106 + 0x1_0000);
    assert_eq!((b.read(reg::CNT), b.read(reg::ISR) & CMPM), (0x1_0000, CMPM));
    assert_eq!(b.at(106 + 0x1_0003).read(reg::CNT), 0);
    for register in [reg::ARR, reg::CMP] {
        let mut b = chip(LPTIM2);
        b.set(reg::CR, ENABLE);
        assert!(b.refused(register, 0x1_0000).contains("a reserved bit"));
    }
}

/// RM table 24-2, and sections 24.3.6 and 24.3.11: three counter clocks until
/// the LPTIM is enabled, and three more until it starts.
#[test]
fn the_prescaler_divides_the_counter_clock() {
    for presc in 0..8 {
        let mut b = chip(LPTIM1);
        b.set(reg::CFGR, presc << 9).at(100);
        start(&mut b, 3, 0, CNTSTRT);
        let matched = 100 + (9 << presc);
        assert_eq!(b.at(matched - 1).read(reg::CNT), 2, "PRESC {presc}");
        assert_eq!(b.read(reg::ISR) & ARRM, 0, "PRESC {presc}");
        assert_eq!(b.at(matched).read(reg::CNT), 3, "PRESC {presc}");
        assert_eq!(b.read(reg::ISR) & ARRM, ARRM, "PRESC {presc}");
    }
}

/// RM section 24.3.8 and figure 24-5: the PWM, the single pulse and set-once
/// mode, and each of them inverted by WAVPOL, which acts before the LPTIM is
/// enabled.
#[test]
fn the_output_has_the_waveforms_of_figure_24_5() {
    for wavpol in [0, WAVPOL] {
        let [idle, active] = if wavpol == 0 { [LOW, HIGH] } else { [HIGH, LOW] };
        for (wave, mode, edges) in [
            (0, CNTSTRT, &[(109, active), (112, idle), (115, active), (118, idle)][..]),
            (0, SNGSTRT, &[(109, active), (112, idle)]),
            (WAVE, SNGSTRT, &[(109, active)]),
        ] {
            let mut b = chip(LPTIM1);
            alternate(&mut b, "PA0", 2);
            b.set(reg::CFGR, wave | wavpol).at(90);
            assert_eq!(b.mcu.nets().level(b.mcu.pad("PA0").unwrap()), idle);
            b.at(100);
            start(&mut b, 5, 2, mode);
            b.at(119);
            assert_eq!(history(&b, "PA0"), edges, "WAVE {wave:#x}, mode {mode}");
        }
    }
}

/// The output of each LPTIM on another pad. RM section 24.3.8: a frequency of
/// up to half the clock's.
#[test]
fn both_lptims_drive_a_pin_at_half_the_clock() {
    for (base, pin, af) in [(LPTIM1, "PC6", 1), (LPTIM2, "PB3", 2), (LPTIM2, "PA1", 1)] {
        let mut b = chip(base);
        alternate(&mut b, pin, af);
        b.at(100);
        start(&mut b, 1, 0, CNTSTRT);
        b.at(111);
        let expected = [(107, HIGH), (108, LOW), (109, HIGH), (110, LOW), (111, HIGH)];
        assert_eq!(history(&b, pin), expected, "{pin}");
    }
}

/// RM sections 24.3.9 and 24.6.4: with PRELOAD a new LPTIM_ARR waits for the
/// end of the period, and without it takes effect as it arrives. An LPTIM_CMP
/// always does.
#[test]
fn preload_holds_lptim_arr_until_the_period_ends() {
    for (preload, wraps) in [(0, 121), (PRELOAD, 116)] {
        let mut b = chip(LPTIM1);
        b.set(reg::CFGR, preload).at(100);
        start(&mut b, 9, 2, CNTSTRT);
        b.at(107).set(reg::ICR, ARROK | CMPOK).set(reg::ARR, 14).set(reg::CMP, 7);
        assert_eq!((b.read(reg::ARR), b.read(reg::CMP)), (14, 7));
        assert_eq!(b.at(109).read(reg::ISR) & (ARROK | CMPOK), 0);
        assert_eq!(b.at(110).read(reg::ISR) & (ARROK | CMPOK), ARROK | CMPOK);
        b.set(reg::ICR, CMPM);
        assert_eq!(b.at(112).read(reg::ISR) & CMPM, 0);
        assert_eq!(b.at(113).read(reg::ISR) & CMPM, CMPM);
        let last = b.at(wraps - 1).read(reg::CNT);
        assert_eq!((last, b.at(wraps).read(reg::CNT)), ((wraps - 107) as u32, 0));
        assert_eq!(b.at(wraps + 14).read(reg::CNT), 14);
        assert_eq!(b.at(wraps + 15).read(reg::CNT), 0);
    }
}

/// RM section 24.3.7.2: the mode can change while the counter runs.
#[test]
fn the_mode_changes_on_the_fly() {
    let mut b = chip(LPTIM1);
    b.at(100);
    start(&mut b, 5, 0, CNTSTRT);
    b.at(113).set(reg::CR, ENABLE | SNGSTRT);
    assert_eq!((b.at(117).read(reg::CNT), b.at(119).read(reg::CNT)), (5, 0));
    let mut b = chip(LPTIM1);
    b.at(100);
    start(&mut b, 5, 0, SNGSTRT);
    b.at(108).set(reg::CR, ENABLE | CNTSTRT);
    assert_eq!((b.at(111).read(reg::CNT), b.at(113).read(reg::CNT)), (5, 1));
}

/// RM section 24.3.12.2: COUNTRST takes three kernel clocks.
#[test]
fn countrst_resets_the_counter_three_kernel_clocks_later() {
    let mut b = chip(LPTIM1);
    b.at(100);
    start(&mut b, 100, 0, CNTSTRT);
    b.at(120).set(reg::CR, ENABLE | COUNTRST);
    assert!(b.refused(reg::CR, ENABLE | COUNTRST).contains("COUNTRST"));
    assert_eq!((b.at(122).read(reg::CNT), b.read(reg::CR)), (16, ENABLE | COUNTRST));
    assert_eq!((b.at(123).read(reg::CNT), b.read(reg::CR)), (0, ENABLE));
    assert_eq!(b.at(125).read(reg::CNT), 2);
    assert!(b.refused(reg::CR, ENABLE | RSTARE).contains("RSTARE"));
}

/// RM section 24.5: an enable set after its flag requests nothing until the
/// flag rises again.
#[test]
fn an_enable_set_after_its_flag_requests_nothing() {
    let mut b = chip(LPTIM1);
    b.at(100).set(reg::CR, ENABLE).set(reg::ARR, 9).at(110).set(reg::CR, 0);
    b.set(reg::IER, ARROK | ARRM).at(112);
    assert_eq!((b.read(reg::ISR), b.requests(17)), (ARROK, false));
    b.set(reg::CR, ENABLE).set(reg::CR, ENABLE | CNTSTRT);
    assert!(!b.at(127).requests(17));
    assert!(b.at(128).requests(17));
}

/// RM section 6.4.17: LPTIM1SEL and LPTIM2SEL at 01 select the LSI.
#[test]
fn the_lsi_can_clock_both_counters() {
    for (base, select) in [(LPTIM1, 16), (LPTIM2, 18)] {
        let mut b = chip(base);
        b.or(RCC_CCIPR, 0b01 << select);
        assert!(b.refused(reg::CR, ENABLE).contains("is off"));
        b.or(PWR, DBP).at(100).or(RCC_BDCR, LSI_ON);
        start(&mut b, 100, 0, CNTSTRT);
        // The LSI's edge 0 is the first.
        let matched = lsi_edge(100, 2 + 3 + 100);
        assert_eq!(b.at(matched - 2).read(reg::CNT), 99);
        assert_eq!(b.at(matched).read(reg::CNT), 100);
        assert_eq!(b.read(reg::ISR) & ARRM, ARRM);
        b.set(reg::CR, 0);
        assert_eq!(b.read(reg::CNT), 0);
    }
}

/// RM sections 24.3.6 and 24.6.4: an edge of ETR that TRIGEN selects starts the
/// counter two counter clocks later, and later ones are ignored while it
/// counts.
#[test]
fn an_edge_of_etr_starts_the_counter() {
    for (base, pin, trigen) in
        [(LPTIM1, "PB9", 0b01), (LPTIM1, "PB12", 0b10), (LPTIM2, "PC9", 0b01)]
    {
        let mut b = chip(base);
        let etr = input(&mut b, pin, 14);
        let [idle, active] =
            if trigen == 0b01 { [Drive::Low, Drive::High] } else { [Drive::High, Drive::Low] };
        b.mcu.drive(etr, idle);
        b.set(reg::CFGR, trigen << 17).at(100);
        start(&mut b, 9, 0, SNGSTRT);
        let pulse = |b: &mut Bench, cycle: u64| {
            b.at(cycle).mcu.drive(etr, active);
            b.at(cycle + 1).mcu.drive(etr, idle);
        };
        // Not before SNGSTRT has arrived.
        pulse(&mut b, 102);
        assert_eq!(b.at(120).read(reg::CNT), 0, "{pin}");
        for from in [200, 300] {
            pulse(&mut b, from);
            // The edge is sampled one cycle later.
            assert_eq!((b.at(from + 3).read(reg::CNT), b.at(from + 4).read(reg::CNT)), (0, 1));
            pulse(&mut b, from + 5);
            assert_eq!(b.at(from + 12).read(reg::CNT), 9, "{pin}");
            assert_eq!(b.at(from + 13).read(reg::CNT), 0, "{pin}");
        }
    }
}

/// RM figure 24-3: with WAVE set, only the first trigger starts the counter.
/// Figure 24-4: in continuous mode the later ones are discarded too.
#[test]
fn only_the_first_trigger_counts_with_wave_or_in_continuous_mode() {
    for (wave, mode, count) in [(WAVE, SNGSTRT, 0), (0, CNTSTRT, 7)] {
        let mut b = chip(LPTIM1);
        let etr = input(&mut b, "PB9", 14);
        b.set(reg::CFGR, wave | 0b01 << 17).at(100);
        start(&mut b, 9, 0, mode);
        for cycle in [200, 215] {
            b.at(cycle).mcu.drive(etr, Drive::High);
            b.at(cycle + 1).mcu.drive(etr, Drive::Low);
        }
        assert_eq!(b.at(220).read(reg::CNT), count);
    }
}

/// RM sections 24.3.4 and 24.6.4: TRGFLT wants 2, 4 or 8 samples in a row.
#[test]
fn trgflt_filters_the_trigger() {
    for (flt, samples) in [(0, 1), (1, 2), (2, 4), (3, 8)] {
        for long in [samples - 1, samples] {
            let mut b = chip(LPTIM1);
            let etr = input(&mut b, "PB9", 14);
            b.set(reg::CFGR, flt << 6 | 0b01 << 17).at(100);
            start(&mut b, 99, 0, CNTSTRT);
            b.at(200).mcu.drive(etr, if long == 0 { Drive::Low } else { Drive::High });
            b.at(200 + long).mcu.drive(etr, Drive::Low);
            let count = b.at(230).read(reg::CNT);
            let expected = if long == samples { 28 - samples as u32 } else { 0 };
            assert_eq!(count, expected, "TRGFLT {flt} with {long} samples");
        }
    }
}

/// RM section 24.6.4: TRIGSEL 001 is the RTC's alarm A and 011 a tamper event.
/// 110 and 111 are reserved.
#[test]
fn the_tamper_flag_starts_the_counter() {
    let mut b = chip(LPTIM1);
    b.or(PWR, DBP);
    let part = b.mcu.sim.component_add("bench", None);
    b.mcu.sim.rails_set(part, b.mcu.rails);
    let net = b.mcu.pad("PA8").unwrap();
    let pa8 = b.mcu.nets_mut().driver_add(net, part, Electrical::PLACEHOLDER);
    b.mcu.drive(pa8, Drive::Low);
    b.set(reg::CFGR, 0b011 << 13 | 0b01 << 17).at(100);
    start(&mut b, 1000, 0, CNTSTRT);
    b.or(0x4000_B000, 1).at(200); // TAMP_CR1: TAMP1E
    assert_eq!(b.read(reg::CNT), 0);
    b.mcu.drive(pa8, Drive::High);
    assert_ne!(b.at(300).read(reg::CNT), 0);
    for trigsel in [6, 7] {
        let text = chip(LPTIM1).refused(reg::CFGR, trigsel << 13 | 0b01 << 17);
        assert!(text.contains("TRIGSEL"), "{text}");
    }
}

/// An LPTIM in encoder mode with Input1 and Input2 driven low from outside.
struct Encoder {
    b: Bench,
    inputs: [DriverId; 2],
    levels: [bool; 2],
}

impl Encoder {
    fn new(base: u32, pins: [(&str, u32); 2], cfgr: u32, arr: u32, cmp: u32) -> Encoder {
        let mut b = chip(base);
        let inputs = pins.map(|(pin, af)| input(&mut b, pin, af));
        b.set(reg::CFGR, ENC | cfgr).set(reg::IER, UP | DOWN).at(100);
        start(&mut b, arr, cmp, CNTSTRT);
        b.at(120);
        Encoder { b, inputs, levels: [false; 2] }
    }

    /// Change Input1 or Input2, by its index, and give the counter afterwards.
    fn change(&mut self, index: usize) -> u32 {
        self.levels[index] ^= true;
        let drive = if self.levels[index] { Drive::High } else { Drive::Low };
        self.b.mcu.drive(self.inputs[index], drive);
        let next = self.b.mcu.cycles() + 20;
        self.b.at(next).read(reg::CNT)
    }
}

const LPTIM1_INPUTS: [(&str, u32); 2] = [("PC5", 11), ("PC3", 12)];

/// RM section 24.3.13, its table: on rising edges Input1 counts up with Input2
/// low and down with it high, and Input2 the other way round. On falling edges
/// each does the opposite.
#[test]
fn the_encoder_counts_as_the_table_has_it() {
    for (base, pins) in [(LPTIM1, LPTIM1_INPUTS), (LPTIM2, [("PB3", 12), ("PB10", 4)])] {
        for (ckpol, forwards, backwards) in
            [(0b00, [1, 2, 2, 2], [1, 0, 0, 0]), (0b01, [0, 0, 1, 2], [2, 2, 1, 0])]
        {
            let mut e = Encoder::new(base, pins, ckpol << 1, 50, 0);
            // Input1 leads Input2.
            let first = [0, 1, 0, 1].map(|index| e.change(index));
            let second = [0, 1, 0, 1].map(|index| e.change(index));
            assert_eq!(first, forwards, "CKPOL {ckpol}");
            assert_eq!(second, forwards.map(|count| count + 2), "CKPOL {ckpol}");
            assert_eq!(e.b.read(reg::ISR) & (UP | DOWN), 0);
            // And then follows it.
            let third = [1, 0, 1, 0].map(|index| e.change(index));
            let expected = if ckpol == 0 { [3, 2, 2, 2] } else { [4, 4, 3, 2] };
            assert_eq!(third, expected, "CKPOL {ckpol}");
            assert_eq!(e.b.read(reg::ISR) & (UP | DOWN), DOWN);
            let fourth = [1, 0, 1, 0].map(|index| e.change(index));
            assert_eq!(fourth, backwards, "CKPOL {ckpol}");
            e.b.set(reg::ICR, DOWN);
            for index in [0, 1, 0, 1] {
                e.change(index);
            }
            assert_eq!(e.b.read(reg::ISR) & (UP | DOWN), UP);
            assert_eq!(found(&e.b), [""; 0]);
        }
    }
}

/// RM section 24.3.13: it counts from 0 to LPTIM_ARR and from LPTIM_ARR to 0.
/// Section 24.5: ARRM is set in either direction.
#[test]
fn the_encoder_wraps_at_both_ends() {
    let mut e = Encoder::new(LPTIM1, LPTIM1_INPUTS, 0, 5, 3);
    e.b.set(reg::ICR, FLAGS);
    // Input2 leads, so that the counter goes down: 5, 4, 3.
    assert_eq!([1, 0].map(|index| e.change(index)), [5, 4]);
    assert_eq!(e.b.read(reg::ISR), ARRM | DOWN);
    for index in [1, 0] {
        e.change(index);
    }
    assert_eq!([1, 0].map(|index| e.change(index)), [3, 2]);
    assert_eq!(e.b.read(reg::ISR), ARRM | DOWN | CMPM);
    for index in [1, 0] {
        e.change(index);
    }
    // And up again: 3, 4, 5, 0.
    e.b.set(reg::ICR, FLAGS);
    assert_eq!([0, 1].map(|index| e.change(index)), [3, 4]);
    for index in [0, 1] {
        e.change(index);
    }
    assert_eq!([0, 1].map(|index| e.change(index)), [5, 0]);
    assert_eq!(e.b.read(reg::ISR), ARRM | UP | CMPM);
}

/// RM section 24.6.4: CKFLT wants as many samples in a row of the inputs.
#[test]
fn ckflt_filters_the_inputs() {
    let mut e = Encoder::new(LPTIM1, LPTIM1_INPUTS, 0b10 << 3, 50, 0);
    for (from, long, count) in [(200, 3, 0), (300, 4, 1)] {
        e.b.at(from).mcu.drive(e.inputs[0], Drive::High);
        e.b.at(from + long).mcu.drive(e.inputs[0], Drive::Low);
        assert_eq!(e.b.at(from + 50).read(reg::CNT), count);
    }
}

/// RM section 24.3.13: the inputs' frequency may not exceed a quarter of the
/// kernel clock's.
#[test]
fn an_encoder_that_is_too_fast_is_a_finding() {
    for (period, findings) in [(4, 0), (3, 1)] {
        let mut e = Encoder::new(LPTIM1, LPTIM1_INPUTS, 0, 50, 0);
        e.b.mcu.sim.allow(FindingKind::ClockFrequency);
        for cycle in [200, 200 + period] {
            e.b.at(cycle).mcu.drive(e.inputs[0], Drive::High);
            e.b.at(cycle + 2).mcu.drive(e.inputs[0], Drive::Low);
        }
        e.b.at(220);
        assert_eq!(found(&e.b).len(), findings, "a period of {period}");
    }
}

/// RM sections 24.3.13 and 24.3.4: what the encoder mode and CKSEL rule out.
#[test]
fn settings_that_do_not_go_together_are_refused() {
    for (cfgr, text) in [
        (ENC | CKSEL, "CKSEL or PRESC"),
        (ENC | 1 << 9, "CKSEL or PRESC"),
        (ENC | 0b10 << 1, "CKPOL"),
        (CKSEL | 1 << 3, "a filter"),
        (CKSEL | 1 << 6, "a filter"),
        (TRIGEN, "TRIGEN at 11"),
        (1 << 19, "a reserved bit"),
        (1 << 23, "a reserved bit"),
    ] {
        let fault = chip(LPTIM1).refused(reg::CFGR, cfgr);
        assert!(fault.contains(text), "{fault}");
    }
    let mut b = chip(LPTIM1);
    input(&mut b, "PC5", 11);
    input(&mut b, "PC3", 12);
    b.set(reg::CFGR, ENC).set(reg::CR, ENABLE);
    assert!(b.refused(reg::CR, ENABLE | SNGSTRT).contains("single mode"));
    assert!(chip(LPTIM1).refused(reg::IER, 1 << 2).contains("EXTTRIGIE"));
}

/// RM sections 24.1 and 24.3.10: with CKSEL set the LPTIM counts the edges of
/// Input1 that CKPOL selects, and its delays are in them too.
#[test]
fn with_cksel_the_edges_of_input1_are_the_clock() {
    for (ckpol, early) in [(0b00, 0), (0b01, 1)] {
        let mut b = chip(LPTIM1);
        let in1 = input(&mut b, "PC5", 11);
        b.set(reg::CFGR, CKSEL | ckpol << 1).set(reg::IER, ARRM).at(100);
        start(&mut b, 4, 0, CNTSTRT);
        let mut counts = Vec::new();
        for pulse in 0..12 {
            let from = 200 + 10 * pulse;
            b.at(from).mcu.drive(in1, Drive::High);
            b.at(from + 1);
            counts.push(b.read(reg::CNT));
            b.at(from + 5).mcu.drive(in1, Drive::Low);
        }
        // Six edges go by until the start arrives.
        let expected = [0, 0, 0, 0, 0, 0, 1, 2, 3, 4, 0, 1];
        let expected = std::iter::repeat_n(0, early).chain(expected).take(12).collect::<Vec<_>>();
        assert_eq!(counts, expected, "CKPOL {ckpol}");
        assert!(b.requests(17));
        // RSTARE is for a time without an edge: section 24.3.12.1.
        b.set(reg::CR, ENABLE | RSTARE);
        b.read(reg::CNT);
        assert_eq!(b.read(reg::CNT), 0);
    }
}

/// RM section 24.6.9: LPTIM_OR selects a comparator for Input1 and Input2, and
/// its other values are reserved.
#[test]
fn lptim_or_selects_the_inputs() {
    let mut b = chip(LPTIM1);
    for or in [0, 0b00_0001, 0b00_0101, 0b00_0010, 0b01_0010, 0b01_0111] {
        assert_eq!(b.set(reg::OR, or).read(reg::OR), or);
    }
    for or in [0b00_1001, 0b00_1101, 0b10_0010, 0b11_0010] {
        assert!(b.refused(reg::OR, or).contains("LPTIM_OR"));
        b = chip(LPTIM1);
    }
    // With a comparator that is off, the pin does nothing.
    let in1 = input(&mut b, "PC5", 11);
    input(&mut b, "PC3", 12);
    b.set(reg::OR, 1).set(reg::CFGR, ENC).at(100);
    start(&mut b, 9, 0, CNTSTRT);
    b.at(200).mcu.drive(in1, Drive::High);
    assert_eq!(b.at(210).read(reg::CNT), 0);
}

/// RM sections 24.6.4 and 24.3.15: three kernel clocks between two changes of
/// LPTIM_CFGR, and five from TRIGEN until a start.
#[test]
fn settings_that_follow_too_soon_are_findings() {
    for (wait, findings) in [(2, 1), (3, 0)] {
        let mut b = chip(LPTIM1);
        b.mcu.sim.allow(FindingKind::Busy);
        b.at(100).set(reg::CFGR, PRELOAD).at(100 + wait).set(reg::CFGR, 0);
        assert_eq!(found(&b).len(), findings, "{wait} clocks");
    }
    for (wait, findings) in [(4, 1), (5, 0)] {
        let mut b = chip(LPTIM1);
        b.mcu.sim.allow(FindingKind::Busy);
        input(&mut b, "PB9", 14);
        b.at(100).set(reg::CFGR, 0b01 << 17).set(reg::CR, ENABLE);
        b.at(100 + wait).set(reg::CR, ENABLE | CNTSTRT);
        assert_eq!(found(&b).len(), findings, "{wait} clocks");
    }
}

/// RM sections 24.3.6, 24.3.9, 24.3.11, 24.6.6 and 24.6.7.
#[test]
fn what_enable_rules_out_is_refused() {
    for (register, value) in [(reg::ARR, 5), (reg::CMP, 5)] {
        assert!(chip(LPTIM1).refused(register, value).contains("ENABLE is clear"));
        let mut b = chip(LPTIM1);
        b.set(reg::CR, ENABLE).set(register, value);
        assert!(b.refused(register, value).contains("has arrived"));
        let mut b = chip(LPTIM1);
        b.set(reg::CR, ENABLE).set(register, value);
        assert!(b.refused(reg::CR, 0).contains("has arrived"));
    }
    for (register, value) in [(reg::CFGR, WAVE), (reg::IER, ARRM), (reg::OR, 1)] {
        let mut b = chip(LPTIM1);
        assert!(b.set(reg::CR, ENABLE).refused(register, value).contains("ENABLE is set"));
    }
    // A start with the LPTIM off is discarded.
    let mut b = chip(LPTIM1);
    assert_eq!(b.at(100).set(reg::CR, CNTSTRT).read(reg::CR), 0);
    assert_eq!(b.set(reg::CR, ENABLE).at(200).read(reg::CNT), 0);
}

/// RM section 24.3.8: LPTIM_ARR has to be above LPTIM_CMP.
#[test]
fn an_arr_that_is_not_above_cmp_is_a_fault() {
    let mut b = chip(LPTIM1);
    b.at(100);
    start(&mut b, 5, 5, CNTSTRT);
    let fault = b.mcu.advance_to(b.mcu.time_of_cycle(110)).unwrap_err();
    assert!(fault.to_string().contains("not above LPTIM_CMP"), "{fault}");
}

/// A chip that LPTIM1 or LPTIM2 wakes `ms` after now, on the LSI, by ARRM.
fn waking(base: u32, ms: u32) -> Asleep {
    let (select, line) = if base == LPTIM1 { (16, 27) } else { (18, 28) };
    let mut b = asleep();
    b.cr1(0, DBP).modify(RCC_APBENR1, 0, CLOCKED);
    b.modify(RCC_BDCR, 0, LSI_ON).after(Time::from_ms(1));
    b.modify(RCC_CCIPR, 0, 0b01 << select);
    b.modify(EXTI + 0x18, 0, 1 << line).modify(EXTI + 0x1C, 0, 1 << line);
    b.set(base + reg::IER, ARRM).set(base + reg::CR, ENABLE);
    b.set(base + reg::ARR, ms * 32_768 / 1000).set(base + reg::CR, ENABLE | SNGSTRT);
    b.after(Time::from_us(300));
    b
}

/// RM table 24-3 and section 10.2.4.3: on the LSI, both count on in the Stop
/// modes, and wake the chip through lines 27 and 28.
#[test]
fn both_lptims_wake_the_chip_from_every_stop_mode() {
    for (base, mode) in [(LPTIM1, 1), (LPTIM1, 2), (LPTIM1, 3), (LPTIM1, 4), (LPTIM2, 4)] {
        let mut b = waking(base, 5);
        b.cr1(0, mode).sleep().after(Time::from_ms(4));
        assert_eq!(b.level("PB5"), LOW, "Stop {}", mode - 1);
        b.after(Time::from_ms(2));
        assert_eq!(b.level("PB5"), HIGH, "Stop {}", mode - 1);
        assert_eq!(b.read(base + reg::ISR) & ARRM, ARRM);
    }
    let mut b = waking(LPTIM1, 5);
    b.modify(EXTI + 0x18, 1 << 27, 0).modify(EXTI + 0x1C, 1 << 27, 0).cr1(0, 1);
    assert!(b.refused().contains("line of EXTI masked"));
    let mut b = asleep();
    b.modify(RCC_APBENR1, 0, CLOCKED).set(LPTIM1 + reg::CR, ENABLE);
    b.set(LPTIM1 + reg::ARR, 50_000).set(LPTIM1 + reg::CR, ENABLE | SNGSTRT);
    assert!(b.cr1(0, 1).refused().contains("PCLK, which it stops"));
}

/// RM table 24-3: Standby mode resets them.
#[test]
fn standby_mode_resets_the_lptim() {
    let mut b = waking(LPTIM1, 5);
    b.set(PWR + 8, 1 << 4).cr1(0, 0b101).sleep().after(Time::from_ms(10));
    assert_eq!(b.level("PB5"), Level::Floating);
    b.wake(Time::from_ms(1));
    b.modify(RCC_APBENR1, 0, CLOCKED);
    assert_eq!((b.read(LPTIM1 + reg::CR), b.read(LPTIM1 + reg::ARR)), (0, 1));
}

/// The reset in RCC_APBRSTR1 stops an LPTIM, as Puya's LPTIM_Disable uses it,
/// and lets go of its clock.
#[test]
fn the_reset_in_rcc_stops_the_lptim() {
    let mut b = chip(LPTIM1);
    b.set(reg::CFGR, WAVPOL).at(100);
    start(&mut b, 50, 0, CNTSTRT);
    b.at(120).or(0x4002_102C, 1 << 31);
    b.mcu.write(0x4002_102C, Size::Word, 0).unwrap();
    assert_eq!((b.read(reg::CR), b.read(reg::CNT), b.read(reg::CFGR)), (0, 0, 0));
    b.or(RCC_CCIPR, 0b11 << 16);
}

/// RM section 24.6.4: TRIGSEL 100 is COMP1 and 101 COMP2.
#[test]
fn a_comparator_triggers_the_counter() {
    for (base, _) in IRQS {
        for which in [0, 1] {
            let mut b = chip(base);
            let comparators = Comparators::on(&mut b);
            b.at(200).set(reg::CFGR, 0b01 << 17 | (4 + which as u32) << 13).at(210);
            start(&mut b, 9, 0, SNGSTRT);
            comparators.switch(&mut b, 1 - which, true, 220);
            assert_eq!(b.at(240).read(reg::CNT), 0);
            comparators.switch(&mut b, which, true, 300);
            assert!((1..=5).contains(&b.at(306).read(reg::CNT)), "{base:#x}");
        }
    }
}

/// RM section 24.6.9: LPTIM_OR has either comparator as Input1 or Input2.
#[test]
fn a_comparator_is_an_input_of_the_encoder() {
    // COMP1 as Input1 and COMP2 as Input2, and the reverse. Input1 leads.
    for (or, first) in [(0b01_0011, 0), (0b00_0111, 1)] {
        for (base, _) in IRQS {
            let mut b = chip(base);
            let comparators = Comparators::on(&mut b);
            b.at(200).set(reg::OR, or).set(reg::CFGR, ENC);
            start(&mut b, 50, 0, CNTSTRT);
            for (at, which, high) in
                [(220, 0, true), (240, 1, true), (260, 0, false), (280, 1, false)]
            {
                let which = if first == 0 { which } else { 1 - which };
                comparators.switch(&mut b, which, high, at);
            }
            assert_eq!(b.at(300).read(reg::CNT), 2, "{base:#x}, {or:#b}");
        }
    }
}

/// AN1112 V1.1 section 4: UP and DOWN have to be clear before the encoder mode
/// is left.
#[test]
fn leaving_the_encoder_mode_with_up_or_down_set_is_a_finding() {
    for (clears, expected) in [(false, 1), (true, 0)] {
        let mut e = Encoder::new(LPTIM1, LPTIM1_INPUTS, 0, 5, 3);
        e.b.mcu.sim.allow(FindingKind::Erratum);
        // Input2 leads, so that the counter goes down.
        for index in [1, 0] {
            e.change(index);
        }
        assert_eq!(e.b.read(reg::ISR) & DOWN, DOWN);
        if clears {
            e.b.set(reg::ICR, FLAGS);
        }
        e.b.set(reg::CR, 0);
        let next = e.b.mcu.cycles() + 20;
        e.b.at(next).set(reg::CFGR, 0);
        assert_eq!(found(&e.b).len(), expected);
    }
}
