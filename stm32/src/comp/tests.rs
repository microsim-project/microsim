//! Tests of COMP1 on the STM32U545, against RM0456 rev 7 chapter 37 and
//! DS14216 rev 5 tables 37 and 118.
//!
//! The chip is on 3.3 V, and typical: VREFINT is 1.215 V. HCLK is 4 MHz, or 160
//! MHz where a delay is measured.

use std::collections::BTreeMap;

use microsim_core::sim::net::SourceId;
use microsim_core::{Fault, FindingKind};
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::rcc::u5::pll_tests::at_160_mhz;
use crate::rcc::u5::tests::{SPIN, chip, pass, refusal_of};
use crate::stm32u545::{Standalone, device};
use crate::{Config, Param};

mod second;

const COMP: u32 = 0x4600_5400;
const SYSCFG_CFGR1: u32 = 0x4600_0404;
const PWR_SVMCR: u32 = 0x4602_0810;
const APB3ENR: u32 = 0x4602_0CA8;
const APB3RSTR: u32 = 0x4602_0C80;
const AHB3ENR: u32 = 0x4602_0C94;
const AHB2ENR1: u32 = 0x4602_0C8C;
const GPIOB: u32 = 0x4202_0400;

const COMPEN: u32 = 1 << 15;
const SYSCFGEN: u32 = 1 << 1;
const ASV: u32 = 1 << 30;
const ON_VDD: u32 = 1 << 9;
const BOOSTER: u32 = 1 << 8;

/// INPSEL and INMSEL for PB2 and PB1.
const PB2: u32 = 0b001 << 8;
const PB1: u32 = 0b0110 << 4;
const PINS: u32 = PB2 | PB1;
/// INMSEL for all of VREFINT.
const VREFINT: u32 = 0b0011 << 4;
const MEDIUM: u32 = 0b01 << 18;
const ULTRA_LOW: u32 = 0b11 << 18;

struct Bench {
    mcu: Standalone,
    sources: BTreeMap<&'static str, SourceId>,
}

/// The chip with what COMP1 needs: VDDA in use, and its analog switches on
/// VDD.
fn bench() -> Bench {
    bench_of(chip())
}

fn bench_of(mut mcu: Standalone) -> Bench {
    mcu.volts_set(3.3);
    let mut b = Bench { mcu, sources: BTreeMap::new() };
    b.set(APB3ENR, COMPEN | SYSCFGEN).set(AHB3ENR, 1 << 2);
    b.put(PWR_SVMCR, ASV).set(SYSCFG_CFGR1, ON_VDD);
    b
}

impl Bench {
    #[track_caller]
    fn put(&mut self, address: u32, value: u32) -> &mut Self {
        self.mcu.write(address, Size::Word, value).unwrap();
        self
    }

    #[track_caller]
    fn get(&mut self, address: u32) -> u32 {
        self.mcu.read(address, Size::Word).unwrap()
    }

    #[track_caller]
    fn set(&mut self, address: u32, bits: u32) -> &mut Self {
        let value = self.get(address);
        self.put(address, value | bits)
    }

    #[track_caller]
    fn after(&mut self, time: Time) -> &mut Self {
        pass(&mut self.mcu, time);
        self
    }

    /// The fault within the next `time`.
    #[track_caller]
    fn fault(&mut self, time: Time) -> Fault {
        let until = self.mcu.sim.now() + time;
        self.mcu.advance_to(until).unwrap_err()
    }

    /// Put `pin` at `volts` now.
    fn volts(&mut self, pin: &'static str, volts: f64) -> &mut Self {
        if let Some(&source) = self.sources.get(pin) {
            let now = self.mcu.sim.now();
            self.mcu.nets_mut().source_set(source, volts, now);
        } else {
            let (net, gnd) = (self.mcu.pad(pin).unwrap(), self.mcu.rails.gnd);
            let source = self.mcu.sim.source_add(net, gnd, volts);
            self.sources.insert(pin, source);
        }
        self
    }

    /// Switch a comparator on with `csr`, and wait for the longest that it
    /// takes to start.
    #[track_caller]
    fn on(&mut self, csr: u32) -> &mut Self {
        self.put(COMP, csr | EN).after(Time::from_us(221))
    }

    #[track_caller]
    fn value(&mut self) -> bool {
        self.get(COMP) & VALUE != 0
    }

    fn output(&self) -> Level {
        self.mcu.nets().level(self.net())
    }

    fn net(&self) -> NetId {
        self.mcu.nets().find(COMP1).unwrap()
    }

    /// How long after `since` the output last changed.
    fn changed(&self, since: Time) -> Time {
        self.mcu.nets().history(self.net()).last().unwrap().0 - since
    }

    fn kinds(&self) -> Vec<FindingKind> {
        self.mcu.sim.findings().iter().map(|finding| finding.kind).collect()
    }
}

/// Have the output of COMP1 high or low, by POLARITY, with the comparator off:
/// for the tests of what the output goes to.
pub(crate) fn output_set(mcu: &mut Standalone, high: bool) {
    output_set_of(mcu, 1, high);
}

/// The same of COMP1 or COMP2, by `number`.
pub(crate) fn output_set_of(mcu: &mut Standalone, number: u32, high: bool) {
    let enabled = mcu.read(APB3ENR, Size::Word).unwrap();
    mcu.write(APB3ENR, Size::Word, enabled | COMPEN).unwrap();
    let csr = COMP + 4 * (number - 1);
    mcu.write(csr, Size::Word, if high { POLARITY } else { 0 }).unwrap();
}

/// `fault` of COMP.
fn faulted(fault: PeripheralFault) -> Fault {
    let PeripheralFault::Undefined { what } = fault else { panic!("{fault:?}") };
    let Err(Fault::Component { component, .. }) = refusal_of::<()>("COMP", what) else {
        unreachable!()
    };
    let fault = microsim_core::ComponentFault::Peripheral { peripheral: "COMP".into(), fault };
    Fault::Component { component, fault }
}

/// Section 37.7.1: VALUE is high while the positive input is above the negative
/// one, and POLARITY inverts it.
#[test]
fn value_is_high_while_the_positive_input_is_higher() {
    let mut b = bench();
    b.volts("PB2", 1.0).volts("PB1", 1.5).on(PINS);
    assert!(!b.value());
    b.volts("PB2", 1.6).after(Time::from_us(1));
    assert!(b.value());
    b.volts("PB1", 1.7).after(Time::from_us(1));
    assert!(!b.value());
    b.put(COMP, PINS | POLARITY | EN);
    assert!(b.value());
    b.volts("PB2", 1.8).after(Time::from_us(1));
    assert!(!b.value());
    assert_eq!(b.kinds(), []);
}

/// Table 354: INPSEL, and DS14216 rev 5 table 27: the pins.
#[test]
fn inpsel_selects_the_positive_input() {
    for (select, pin) in [(1, "PB2"), (2, "PA2"), (3, "PB3"), (4, "PB4"), (5, "PB6")] {
        let mut b = bench();
        // PB3 and PB4 are not in analog mode after a reset.
        b.set(AHB2ENR1, 0b11).put(GPIOB, !0);
        for other in ["PB2", "PA2", "PB3", "PB4", "PB6"] {
            b.volts(other, 0.5);
        }
        b.volts("PB1", 1.0).volts(pin, 1.5).on(select << 8 | PB1);
        assert!(b.value(), "{pin}");
        b.volts(pin, 0.5).after(Time::from_us(1));
        assert!(!b.value(), "{pin}");
    }
}

/// Table 355: INMSEL 0000 to 0011 are a quarter, a half, three quarters and all
/// of VREFINT, 1.215 V typical (DS14216 rev 5 table 37).
#[test]
fn inmsel_selects_a_part_of_vrefint() {
    for (select, volts) in [(0, 0.303_75), (1, 0.6075), (2, 0.911_25), (3, 1.215)] {
        let mut b = bench();
        b.volts("PB2", volts - 0.002).on(PB2 | select << 4);
        assert!(!b.value(), "{select}");
        b.volts("PB2", volts + 0.002).after(Time::from_us(1));
        assert!(b.value(), "{select}");
    }
}

/// Section 37.4.5, figure 320 and DS14216 rev 5 table 118: the output falls 0,
/// 15, 30 or 45 mV below the negative input.
#[test]
fn hyst_has_the_output_fall_below_the_negative_input() {
    for (hyst, millivolts) in [(0, 0.0), (1, 15.0), (2, 30.0), (3, 45.0)] {
        let mut b = bench();
        b.volts("PB1", 1.0).volts("PB2", 0.999).on(PINS | hyst << 16);
        assert!(!b.value());
        b.volts("PB2", 1.001).after(Time::from_us(1));
        assert!(b.value());
        b.volts("PB2", 1.0 - millivolts / 1e3 + 0.001).after(Time::from_us(1));
        assert!(b.value(), "{millivolts}");
        b.volts("PB2", 1.0 - millivolts / 1e3 - 0.001).after(Time::from_us(1));
        assert!(!b.value(), "{millivolts}");
    }
}

/// DS14216 rev 5 table 118: the propagation delay, 40 ns, 0.5 µs and 2 µs
/// typical. PWRMODE 01 and 10 are medium speed (section 37.7.1).
#[test]
fn the_output_follows_after_the_propagation_delay() {
    for (mode, delay) in [(0, 40), (1, 500), (2, 500), (3, 2000)] {
        let mut b = bench_of(at_160_mhz());
        b.volts("PB1", 1.0).volts("PB2", 0.9).on(PINS | mode << 18);
        for volts in [1.1, 0.9] {
            let since = b.mcu.sim.now();
            b.volts("PB2", volts).after(Time::from_us(5));
            let late = b.changed(since).as_ps() - Time::from_ns(delay).as_ps();
            assert!(late < 6250, "{mode}: {late} ps");
        }
    }
}

/// A pulse shorter than the propagation delay does not reach the output.
#[test]
fn a_pulse_within_the_propagation_delay_is_lost() {
    let mut b = bench_of(at_160_mhz());
    b.volts("PB1", 1.0).volts("PB2", 0.9).on(PINS | ULTRA_LOW);
    let since = b.mcu.sim.now();
    b.volts("PB2", 1.1).after(Time::from_us(1));
    b.volts("PB2", 0.9).after(Time::from_us(5));
    assert!(b.mcu.nets().history(b.net()).last().unwrap().0 < since);
}

/// DS14216 rev 5 table 118: tSTART is 5, 25 or 80 µs at most, and
/// tSTART_SCALER 130 µs typical and 220 µs at most. VALUE read before the
/// longest is a finding.
#[test]
fn the_comparator_is_low_until_it_has_started() {
    for (csr, typical, delay, longest) in [
        (PINS, 5, 40, 5),
        (PINS | MEDIUM, 25, 500, 25),
        (PINS | ULTRA_LOW, 80, 2000, 80),
        (PB2 | VREFINT, 130, 40, 220),
        (PB2, 130, 40, 220),
    ] {
        let mut b = bench();
        b.mcu.sim.allow(FindingKind::Busy);
        let since = b.mcu.sim.now();
        b.volts("PB1", 1.0).volts("PB2", 1.5).put(COMP, csr | EN);
        b.after(Time::from_us(longest - 1));
        b.value();
        assert_eq!(b.kinds(), [FindingKind::Busy], "{csr:#x}");
        b.after(Time::from_us(9));
        assert!(b.value());
        assert_eq!(b.kinds(), [FindingKind::Busy], "{csr:#x}");
        // The propagation delay counts from then.
        let due = Time::from_us(typical) + Time::from_ns(delay);
        let late = b.changed(since).as_ps().checked_sub(due.as_ps());
        assert!(late.is_some_and(|late| late <= 500_000), "{csr:#x}: {late:?}");
    }
}

/// Section 37.4.8: "The amplifier and the resistor bridge are enabled by
/// setting the INMSEL value". Selecting VREFINT later has the scaler start
/// then, and so does its bridge.
#[test]
fn the_scaler_starts_as_inmsel_selects_it() {
    let mut b = bench();
    b.volts("PB1", 2.0).volts("PB2", 1.5).on(PINS);
    for select in [VREFINT, 0] {
        b.put(COMP, PB2 | select | EN).after(Time::from_us(129));
        assert_eq!(b.output(), Level::Low);
        b.after(Time::from_us(3));
        assert_eq!(b.output(), Level::High);
        b.after(Time::from_us(100));
        assert!(b.value());
    }
    // The bridge is on, and stays so. VREFINT itself does without it.
    for select in [1 << 4, VREFINT] {
        b.put(COMP, PB2 | select | EN).after(Time::from_us(1));
        assert!(b.value());
    }
}

/// The propagation delay counts from the write that selects another input.
#[test]
fn the_output_follows_a_change_of_the_inputs() {
    let mut b = bench();
    b.volts("PB1", 2.0).volts("PB2", 1.5).volts("PA2", 2.5).on(PINS | ULTRA_LOW);
    let since = b.mcu.sim.now();
    b.put(COMP, 0b010 << 8 | PB1 | ULTRA_LOW | EN).after(Time::from_us(5));
    let late = b.changed(since).as_ps().checked_sub(Time::from_us(2).as_ps());
    assert!(late.is_some_and(|late| late <= 500_000), "{late:?}");
}

/// Section 37.7.1: EN "switches COMP1 on/off". VALUE is read-only.
#[test]
fn a_comparator_that_is_switched_off_is_low() {
    let mut b = bench();
    b.volts("PB1", 1.0).volts("PB2", 1.5).on(PINS);
    let csr = b.get(COMP);
    assert_eq!(csr, PINS | EN | VALUE);
    b.put(COMP, csr & !EN);
    assert_eq!(b.get(COMP), PINS);
    b.put(COMP, csr);
    assert_eq!(b.output(), Level::Low);
}

/// Table 358 and figure 321: the output is low while the output of the timer
/// that BLANKSEL selects is high.
#[test]
fn a_timers_output_blanks_the_comparator() {
    // Section 11.8.33 and 11.8.31: the timers' enables.
    for (bit, name) in [(0, "TIM1_OC5"), (1, "TIM2_CH3"), (2, "TIM3_CH3")] {
        let mut b = bench();
        let (base, enable) = [
            (0x4001_2C00, (0x4602_0CA4, 11)),
            (0x4000_0000, (0x4602_0C9C, 0)),
            (0x4000_0400, (0x4602_0C9C, 1)),
        ][bit as usize];
        b.set(enable.0, 1 << enable.1);
        // PWM mode 1 on OC3 or OC5: high for 3 of 8 cycles.
        let (mode, ccr, ccer) = if bit == 0 { (0x50, 0x48, 1 << 16) } else { (0x1C, 0x3C, 1 << 8) };
        b.put(base + mode, 0b110 << 4).put(base + ccr, 3).put(base + 0x2C, 7);
        b.put(base + 0x20, ccer);
        if bit == 0 {
            b.put(base + 0x44, 1 << 15);
        }
        b.volts("PB1", 1.0).volts("PB2", 1.5).on(PINS | 1 << (20 + bit));
        b.put(base, 1).after(Time::from_us(10));
        let blank = b.mcu.nets().find(name).unwrap();
        let since = b.mcu.sim.now() - Time::from_us(8);
        let edges = |net| {
            let history = b.mcu.nets().history(net).iter();
            history.filter(|&&(time, _)| time > since).copied().collect::<Vec<_>>()
        };
        let (blanks, outputs) = (edges(blank), edges(b.net()));
        assert!(outputs.len() > 6, "{name}");
        let cycle = Time::from_ns(250);
        for ((at, high), (then, low)) in std::iter::zip(blanks, outputs) {
            assert_ne!(high, low, "{name}");
            assert!(then - at <= cycle, "{name}");
        }
    }
}

/// Table 358: BLANKSEL 01xxx and 1xxxx are reserved.
#[test]
fn what_comp1_does_not_have_is_refused() {
    let input = "an input of a comparator that the package has no pin for";
    let window = "the window mode of COMP1, on a chip with one comparator";
    let reserved = "setting a reserved bit of COMPx_CSR";
    let blank = "a reserved blanking source of a comparator's BLANKSEL (COMPx_CSR)";
    let mut b = bench();
    for (value, what) in [
        // PC5 and PC4, which the LQFP64_SMPS lacks.
        (PB1 | EN, input),
        (PB2 | 0b0111 << 4 | EN, input),
        (PB1 | 6 << 8 | EN, "a reserved input of a comparator's INPSEL (COMPx_CSR)"),
        (PB2 | 8 << 4 | EN, "a reserved input of a comparator's INMSEL (COMPx_CSR)"),
        (1 << 11, window),
        (1 << 14, window),
        (1 << 1, reserved),
        (1 << 12, reserved),
        (1 << 25, reserved),
        (1 << 23, blank),
        (1 << 24, blank),
    ] {
        let result = b.mcu.write(COMP, Size::Word, value);
        assert_eq!(result, refusal_of("COMP", what), "{value:#x}");
    }
    let narrow = "an access to COMP narrower than a word";
    assert_eq!(b.mcu.read(COMP, Size::Half), refusal_of("COMP", narrow));
    // COMP2_CSR.
    assert!(b.mcu.read(COMP + 4, Size::Word).is_err());
    b.put(APB3ENR, SYSCFGEN);
    // A register that holds 0 reads as one without the clock too, as ST's HAL
    // has it.
    let clock = "COMP with its clock disabled in RCC_APB3ENR";
    assert_eq!(b.mcu.read(COMP, Size::Word), Ok(0));
    assert_eq!(b.mcu.write(COMP, Size::Word, 0), refusal_of("COMP", clock));
    b.put(APB3ENR, SYSCFGEN | COMPEN);
    b.mcu.write(COMP, Size::Word, PB1 | PB2).unwrap();
    b.put(APB3ENR, SYSCFGEN);
    assert_eq!(b.mcu.read(COMP, Size::Word), refusal_of("COMP", clock));
}

/// Section 37.4.3: LOCK "causes the whole COMPx_CSR register to become
/// read-only", and "can only be reset by an MCU reset".
#[test]
fn lock_makes_the_register_read_only() {
    let mut b = bench();
    b.put(COMP, PINS | LOCK).put(COMP, 0);
    assert_eq!(b.get(COMP), PINS | LOCK);
    let what = "a reset by RCC_APB3RSTR of a comparator that is locked";
    let fault = b.put(APB3RSTR, COMPEN).fault(Time::from_us(1));
    assert_eq!(Err::<(), _>(fault), refusal_of("COMP", what));
}

/// Section 37.7.1: the reset value is 0.
#[test]
fn a_reset_by_rcc_clears_the_register() {
    let mut b = bench();
    b.volts("PB1", 1.0).volts("PB2", 1.5).on(PINS);
    assert_eq!(b.output(), Level::High);
    b.put(APB3RSTR, COMPEN).put(APB3RSTR, 0).after(Time::from_us(1));
    assert_eq!(b.get(COMP), 0);
    assert_eq!(b.output(), Level::Low);
}

/// Figure 38 has no clock of the comparator but the bus's, and table 360 no
/// effect of Stop mode, in which that stands.
#[test]
fn the_comparator_works_with_its_bus_clock_off() {
    let mut b = bench();
    b.volts("PB1", 1.0).volts("PB2", 0.5).on(PINS).put(APB3ENR, SYSCFGEN);
    b.volts("PB2", 1.5).after(Time::from_us(1));
    assert_eq!(b.output(), Level::High);
}

/// Section 37.4.2: "The I/Os used as comparators inputs must be configured in
/// analog mode in the GPIOs registers." PB3 has JTAG's function after a reset.
#[test]
fn an_input_that_is_not_in_analog_mode_is_a_fault() {
    let mut b = bench();
    b.volts("PB1", 1.0).volts("PB3", 0.5).put(COMP, 3 << 8 | PB1 | EN);
    let fault = b.fault(Time::from_us(10));
    assert_eq!(fault, faulted(PeripheralFault::Undefined { what: NOT_ANALOG }));
    let mut b = bench();
    b.set(AHB2ENR1, 0b10).put(GPIOB, !(0b11 << 2));
    b.volts("PB1", 1.0).volts("PB2", 0.5).put(COMP, PINS | EN);
    let fault = b.fault(Time::from_us(10));
    assert_eq!(fault, faulted(PeripheralFault::Undefined { what: NOT_ANALOG }));
}

/// Sections 10.4.4 and 10.10.5: VDDA is isolated until ASV is set. DS14216 rev
/// 5 table 118: the comparator needs 1.58 V.
#[test]
fn a_comparator_without_vdda_is_a_fault() {
    let mut b = bench();
    b.volts("PB1", 1.0).volts("PB2", 0.5).put(PWR_SVMCR, 0).put(COMP, PINS | EN);
    let fault = b.fault(Time::from_us(10));
    assert_eq!(fault, faulted(PeripheralFault::Undefined { what: ISOLATED }));
    let mut b = bench();
    b.volts("PB1", 1.0).volts("PB2", 0.5).on(PINS).put(PWR_SVMCR, 0);
    let fault = b.fault(Time::from_us(1));
    assert_eq!(fault, faulted(PeripheralFault::Undefined { what: ISOLATED }));
}

/// The same table, with VDDA on a net of its own: pin 13 of the LQFP64
/// (DS14216 rev 5 figure 11).
#[test]
fn vdda_may_be_on_a_net_of_its_own() {
    let config = Config::new(device()).params(Param::Typical).skip_start_up();
    let mut supply = None;
    let mut mcu = Standalone::wired(config, |sim, rails, chip| {
        let vdda = sim.net_add("VDDA");
        supply = Some(sim.source_add(vdda, rails.gnd, 1.6));
        chip.supply("13", vdda)
    })
    .unwrap();
    mcu.load(&elf_parse(SPIN, EM_ARM).unwrap()).unwrap();
    let mut b = bench_of(mcu);
    b.volts("PB1", 1.0).volts("PB2", 1.5).on(PINS);
    assert!(b.value());
    let now = b.mcu.sim.now();
    b.mcu.nets_mut().source_set(supply.unwrap(), 1.5, now);
    let what = "a comparator on with VDDA below 1.58 V";
    let fault = b.fault(Time::from_us(1));
    assert_eq!(fault, faulted(PeripheralFault::Undefined { what }));
}

/// ES0587 rev 6 section 2.8.1: with ANASWVDD clear, or BOOSTEN set, "COMP does
/// not work properly".
#[test]
fn the_analog_switches_need_vdd() {
    for (cfgr1, expected) in [
        (ON_VDD, vec![]),
        (0, vec![FindingKind::Erratum]),
        (BOOSTER, vec![FindingKind::Erratum]),
        (BOOSTER | ON_VDD, vec![FindingKind::Erratum]),
    ] {
        let mut b = bench();
        b.mcu.sim.allow(FindingKind::Erratum);
        b.volts("PB1", 1.0).volts("PB2", 1.5).put(SYSCFG_CFGR1, cfgr1).on(PINS);
        b.volts("PB2", 0.5).after(Time::from_us(1));
        assert_eq!(b.kinds(), expected, "{cfgr1:#x}");
    }
}

/// An input that nothing drives is a finding, once, and the comparator low.
#[test]
fn a_floating_input_is_a_finding() {
    let mut b = bench();
    b.mcu.sim.allow(FindingKind::FloatingInput);
    b.volts("PB1", 1.0).on(PINS).after(Time::from_us(10));
    b.volts("PB1", 1.1).after(Time::from_us(1));
    assert_eq!(b.kinds(), [FindingKind::FloatingInput]);
    assert_eq!(b.output(), Level::Low);
}

/// DS14216 rev 5 table 28: AF12 of PB0 and PB10 is COMP1_OUT.
#[test]
fn the_output_goes_to_the_pins() {
    let mut b = bench();
    b.set(AHB2ENR1, 0b10).put(GPIOB + 0x20, 12).put(GPIOB + 0x24, 12 << 8);
    let moder = b.get(GPIOB) & !(0b11 | 0b11 << 20);
    b.put(GPIOB, moder | 0b10 | 0b10 << 20);
    b.volts("PB1", 1.0).volts("PB2", 0.5).on(PINS);
    for (volts, level) in [(1.5, Level::High), (0.5, Level::Low)] {
        b.volts("PB2", volts).after(Time::from_us(1));
        for pin in ["PB0", "PB10"] {
            assert_eq!(b.mcu.nets().level(b.mcu.pad(pin).unwrap()), level, "{pin}");
        }
    }
}
