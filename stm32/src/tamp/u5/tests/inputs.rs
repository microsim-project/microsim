//! Tests of the tamper inputs and of the internal tampers, with the bench of
//! the RTC's tests: the LSE as RTCCLK, and DBP set.

use microsim_core::FindingKind;
use microsim_core::sim::Stop;
use microsim_core::sim::net::Level;

use super::super::super::TAMPPUDIS;
use super::*;
use crate::rtc::testing::{FAST, dr, tr};
use crate::rtc::u5_tests::{Bench, bench, unclocked};
use crate::rtc::{DR_RESET, reg as rtc_reg};

/// The vector TAMP, RM0456 rev 7 table 186.
const IRQ: u32 = 4;
const PINS: [&str; 3] = ["PC13", "PA0", "PA1"];
/// The bits of the inputs on them: TAMP_IN1, TAMP_IN2 and TAMP_IN5.
const BITS: [u32; 3] = [1 << 0, 1 << 1, 1 << 4];
const ALL: u32 = BITS[0] | BITS[1] | BITS[2];
const TRG: u32 = 24;
/// TAMPFREQ at 7, a sample every 256 edges, and TAMPFLT at 1, two samples,
/// without precharge.
const FILTER: u32 = 1 << 3 | 7 | TAMPPUDIS;
const GPIOA: u32 = 0x4202_0000;
const RCC_AHB2ENR1: u32 = 0x4602_0C8C;

/// A chip whose tamper inputs are driven from outside.
struct Pins {
    b: Bench,
    drivers: [DriverId; 3],
}

fn pins_on(mut b: Bench, drive: Drive) -> Pins {
    let part = b.mcu.sim.component_add("bench", None);
    b.mcu.sim.rails_set(part, b.mcu.rails);
    let drivers = PINS.map(|pin| {
        let net = b.mcu.pad(pin).unwrap();
        b.mcu.nets_mut().driver_add(net, part, Electrical::PLACEHOLDER)
    });
    let mut pins = Pins { b, drivers };
    for input in 0..3 {
        pins.drive(input, drive);
    }
    pins
}

/// The inputs driven to `drive`, without RTCCLK.
fn pins(drive: Drive) -> Pins {
    pins_on(unclocked(), drive)
}

/// As [`pins`], with the LSE as RTCCLK, which runs.
fn sampled(drive: Drive) -> Pins {
    let mut p = pins_on(bench(), drive);
    p.b.at_edge(2);
    p
}

impl Pins {
    /// Drive the input on `PINS[input]` from outside, and let a few cycles
    /// pass.
    fn drive(&mut self, input: usize, drive: Drive) -> &mut Self {
        self.b.mcu.drive(self.drivers[input], drive);
        self.run()
    }

    fn run(&mut self) -> &mut Self {
        let cycle = self.b.mcu.cycles() + 4;
        self.b.at(cycle);
        self
    }

    fn read(&mut self, offset: u32) -> u32 {
        read(&mut self.b.mcu, offset).unwrap()
    }

    fn write(&mut self, offset: u32, value: u32) -> Result<(), Fault> {
        write(&mut self.b.mcu, offset, value)
    }

    fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.write(offset, value).unwrap();
        self.run()
    }

    fn sr(&mut self) -> u32 {
        self.read(reg::SR)
    }

    /// TAMP_SR and RTC_SR just before RTCCLK edge `k`, and at it.
    fn rises_at(&mut self, k: u64) -> [(u32, u32); 2] {
        [self.b.edge(k) - 1, self.b.edge(k)].map(|cycle| {
            self.b.at(cycle);
            (self.sr(), self.b.sr())
        })
    }
}

/// DS14216 rev 5 table 27: TAMP_IN1 is on PC13, TAMP_IN2 on PA0 and TAMP_IN5 on
/// PA1. The LQFP64 package with the SMPS has no pin for the others.
#[test]
fn the_package_has_pins_for_three_inputs() {
    let pads = crate::stm32u545::device().tamper_inputs.clone();
    let pads: Vec<_> = pads.iter().map(|pad| pad.as_deref()).collect();
    let expected = [Some("PC13"), Some("PA0"), None, None, Some("PA1"), None, None, None];
    assert_eq!(pads, expected);
    let what = "a tamper input without a pin on the part's package (TAMP_CR1 TAMPxE)";
    for bit in [2, 3, 5, 6, 7] {
        assert_eq!(pins(Drive::Low).write(reg::CR1, 1 << bit), refusal(what), "{bit}");
    }
}

/// RM0456 rev 7 section 64.4.11: with TAMPFLT at 0, "either a rising edge or a
/// falling edge is observed depending on the corresponding TAMPxTRG bit".
/// Section 64.4.2: "external tampers inputs edge detection are functional
/// without requiring any kernel clock."
#[test]
fn an_edge_sets_the_flag_of_its_input() {
    let levels = [Drive::Low, Drive::High];
    for falling in [false, true] {
        for (input, bit) in BITS.into_iter().enumerate() {
            let [rest, active] = if falling { [levels[1], levels[0]] } else { levels };
            let mut p = pins(rest);
            // Only this input is after its active level's edge.
            let trg = if falling { ALL } else { 0 };
            p.set(reg::CR2, trg << TRG).set(reg::CR1, ALL);
            assert_eq!(p.sr() & bit, 0);
            p.set(reg::SCR, ALL).drive(input, active);
            assert_eq!(p.sr(), bit, "{input} {falling}");
            // The flag is set by the edge, and not by the level.
            p.set(reg::SCR, bit).drive(input, rest);
            assert_eq!(p.sr(), 0);
        }
    }
}

/// RM0456 rev 7 section 64.4.11, the caution: "a tamper event may be detected
/// by hardware if the tamper input is already at high level before enabling the
/// tamper detection". The model has it as an STM32G071 does, on a
/// NUCLEO-G071RB: not on PC13, which is in the backup domain.
#[test]
fn an_input_enabled_at_high_sets_its_flag_outside_the_backup_domain() {
    let mut p = pins(Drive::High);
    p.set(reg::CR1, ALL);
    assert_eq!(p.sr(), BITS[1] | BITS[2]);
}

/// RM0456 rev 7 sections 64.6 and 64.7.13, and table 186: TAMPxF with TAMPxIE
/// requests interrupt 4 until CTAMPxF clears it.
#[test]
fn a_flag_requests_the_interrupt_with_its_enable_bit() {
    let mut p = pins(Drive::Low);
    p.set(reg::CR1, ALL).drive(1, Drive::High);
    assert_eq!((p.read(reg::MISR), p.b.requests(IRQ)), (0, false));
    p.set(reg::IER, BITS[1] | BITS[2]);
    assert_eq!((p.read(reg::MISR), p.b.requests(IRQ)), (BITS[1], true));
    assert_eq!(p.read(reg::SMISR), 0);
    p.set(reg::SCR, BITS[2]);
    assert_eq!(p.sr(), BITS[1]);
    p.set(reg::SCR, BITS[1]);
    assert_eq!((p.sr(), p.b.requests(IRQ)), (0, false));
    p.drive(2, Drive::High);
    assert_eq!((p.read(reg::MISR), p.b.requests(IRQ)), (BITS[2], true));
}

/// TAMP has the pin of an enabled input, whatever the port's setup: RM0456 rev
/// 7 section 63.3.3 has it so for PC13, and an STM32G071 on a NUCLEO-G071RB on
/// PA0 too.
#[test]
fn the_port_does_not_drive_the_pin_of_an_enabled_input() {
    let mut p = pins(Drive::HighZ);
    let net = p.b.mcu.pad("PA0").unwrap();
    p.b.modify(RCC_AHB2ENR1, 1);
    let moder = p.b.mcu.read(GPIOA, Size::Word).unwrap();
    p.b.mcu.write(GPIOA, Size::Word, moder & !0b11 | 0b01).unwrap();
    p.b.mcu.write(GPIOA + 0x18, Size::Word, 1).unwrap();
    p.run();
    assert_eq!(p.b.mcu.nets().level(net), Level::High);
    // Nothing else drives it, which is a finding.
    let result = p.set(reg::CR2, BITS[1] << TRG).write(reg::CR1, BITS[1]);
    let Err(Fault::Component { fault, .. }) = result else { panic!("{result:?}") };
    let ComponentFault::Finding { kind, by, .. } = fault else { panic!("{fault:?}") };
    assert_eq!((kind, by), (FindingKind::FloatingInput, BY));
    assert_eq!(p.b.mcu.nets().level(net), Level::Floating);
    p.set(reg::CR1, 0);
    assert_eq!(p.b.mcu.nets().level(net), Level::High);
}

/// A power-on reset gives the pin of an input back to the port.
///
/// RM0456 rev 7 section 64.7.1: TAMP_CR1 is 0 after a backup domain reset.
#[test]
fn a_power_on_reset_gives_the_pins_back() {
    let mut p = pins(Drive::High);
    p.set(reg::CR1, BITS[1]);
    p.b.mcu.reset(Reset::PowerOn).unwrap();
    p.b.enable();
    p.b.modify(RCC_AHB2ENR1, 1);
    p.b.mcu.write(GPIOA + 0x18, Size::Word, 1).unwrap();
    let moder = p.b.mcu.read(GPIOA, Size::Word).unwrap();
    p.b.mcu.write(GPIOA, Size::Word, moder & !0b11 | 0b01).unwrap();
    p.drive(1, Drive::HighZ);
    let net = p.b.mcu.pad("PA0").unwrap();
    assert_eq!((p.b.mcu.nets().level(net), p.read(reg::CR1)), (Level::High, 0));
}

/// RM0456 rev 7 sections 64.4.11 and 64.7.4, and ES0587 rev 6 section 2.14.3:
/// after two samples in a row at the active level, high with TAMPxTRG, the flag
/// comes "with a delay of two to three ck_apre clock cycles", even if the input
/// is disabled meanwhile. The first sample is 30 edges after TAMPxE, as on an
/// STM32G071.
#[test]
fn a_filtered_input_flags_after_its_samples_and_three_ticks_of_ck_apre() {
    let mut p = sampled(Drive::Low);
    let from = p.b.start(FAST, 0, DR_RESET);
    p.set(reg::FLTCR, FILTER).set(reg::CR2, ALL << TRG).drive(2, Drive::High);
    p.b.at_edge(from + 4);
    p.set(reg::CR1, ALL);
    let second = from + 4 + 30 + 256;
    assert_eq!(p.rises_at(second + 3), [(0, 0), (BITS[2], 0)]);
}

/// ES0587 rev 6 section 2.14.3: "If tamper is disabled after the tamper event
/// but before the third ck_apre clock cycle, the tamper flag is set despite
/// tamper being disabled." In the model it is so with TAMPTS.
#[test]
fn the_flag_of_a_disabled_input_is_still_set() {
    let mut p = sampled(Drive::Low);
    let from = p.b.start(FAST, 0, DR_RESET);
    p.b.set(rtc_reg::CR, rtc::TAMPTS);
    p.set(reg::CR1, BITS[1]);
    p.b.at_edge(from);
    p.drive(1, Drive::High).set(reg::CR1, 0);
    assert_eq!(p.rises_at(from + 3), [(0, 0), (BITS[1], rtc::TSF)]);
}

/// RM0456 rev 7 section 64.7.2: with TAMPxMSK, "TAMP2F is masked and internally
/// cleared by hardware. The backup registers and device secrets are not
/// erased."
#[test]
fn a_masked_input_sets_no_flag_and_erases_nothing() {
    let mut p = sampled(Drive::Low);
    p.set(reg::BKP0R, 7).set(reg::FLTCR, FILTER).set(reg::CR2, 1 << 17);
    p.set(reg::CR1, BITS[1] | BITS[2]);
    p.b.after(Time::from_ms(40));
    assert_eq!(p.sr(), BITS[2], "TAMP5 has no mask");
    let mut p = sampled(Drive::Low);
    p.set(reg::BKP0R, 7).set(reg::FLTCR, FILTER).set(reg::CR2, 1 << 17).set(reg::CR1, BITS[1]);
    p.b.after(Time::from_ms(40));
    assert_eq!((p.sr(), p.read(reg::BKP0R)), (0, 7));
}

/// With RTC_CR's TAMPTS, a tamper event takes a timestamp, whose TSF comes with
/// the flag: of the calendar two ticks of ck_apre after the event.
///
/// Sources disagree. RM0456 rev 7 section 64.4.11: "TSF is set up to 3 ck_apre
/// cycles after TAMPxF flags." ES0587 rev 6 section 2.14.3 has the flag two to
/// three ck_apre cycles after the event, and an STM32G071 on a NUCLEO-G071RB
/// has both flags at the third.
#[test]
fn with_tampts_a_tamper_event_takes_a_timestamp() {
    let mut p = sampled(Drive::Low);
    let from = p.b.start(FAST, tr(0x12, 0x34, 0x56), dr(0x24, 3, 0x12, 0x25));
    p.b.set(rtc_reg::CR, rtc::TAMPTS);
    p.set(reg::CR1, ALL);
    p.b.at_edge(from);
    p.drive(1, Drive::High);
    assert_eq!(p.rises_at(from + 3), [(0, 0), (BITS[1], rtc::TSF)]);
    let stamp = [rtc_reg::TSTR, rtc_reg::TSDR, rtc_reg::TSSSR].map(|at| p.b.read(at).unwrap());
    assert_eq!(stamp, [tr(0x12, 0x34, 0x56), dr(0, 3, 0x12, 0x25), 1]);
}

/// The timestamp is of the second tick after the event also if the calendar is
/// shifted before the flag's, by a write to RTC_SHIFTR one tick after it.
///
/// RM0456 rev 7 sections 63.3.14 and 63.3.15.
#[test]
fn a_timestamp_is_from_before_a_shift_that_comes_after_it() {
    let mut p = sampled(Drive::Low);
    // PREDIV_A at 0 and PREDIV_S at 0x7FFF.
    let from = p.b.start(0x7FFF, 0, DR_RESET);
    p.b.set(rtc_reg::CR, rtc::TAMPTS);
    p.set(reg::CR1, ALL);
    p.b.at_edge(from + 100);
    p.drive(1, Drive::High);
    p.b.at_edge(from + 101);
    // The shift comes with the second tick after the write, that of the flag.
    p.b.set(rtc_reg::SHIFTR, 1000).at_edge(from + 104);
    assert_eq!(p.b.read(rtc_reg::SSR), Ok(0x7FFF - 104 + 1000));
    assert_eq!((p.sr(), p.b.sr()), (BITS[1], rtc::TSF));
    assert_eq!(p.b.read(rtc_reg::TSSSR), Ok(0x7FFF - 102));
}

/// RM0456 rev 7 section 63.6.7: with TAMPOE, "The tamper flag is routed on
/// TAMPALRM", here on RTC_OUT2, PB2, with OUT2EN.
#[test]
fn a_flag_drives_tampalrm() {
    let mut p = sampled(Drive::Low);
    p.b.unlock().set(rtc_reg::CR, rtc::TAMPOE | 1 << 31);
    let net = p.b.mcu.pad("PB2").unwrap();
    p.set(reg::CR1, BITS[1]);
    assert_eq!(p.b.mcu.nets().level(net), Level::Low);
    p.drive(1, Drive::High);
    assert_eq!(p.b.mcu.nets().level(net), Level::High);
    p.set(reg::SCR, BITS[1]);
    assert_eq!(p.b.mcu.nets().level(net), Level::Low);
}

/// RM0456 rev 7 table 635: an output of the RTC on PC13 comes before TAMP_IN1.
#[test]
fn an_input_on_a_pin_that_the_rtc_drives_is_refused() {
    let mut p = sampled(Drive::Low);
    p.b.unlock().set(rtc_reg::CR, 0b01 << 21);
    p.run();
    let what = "a tamper input on a pin that an output of the RTC drives (TAMP_CR1 TAMPxE)";
    assert_eq!(p.write(reg::CR1, BITS[0]), refusal(what));
    p.write(reg::CR1, BITS[1]).unwrap();
}

/// RM0456 rev 7 table 644: internal tamper 5 is the calendar's overflow, as it
/// reaches 23:59:59 on 31 December 99.
#[test]
fn the_calendars_overflow_is_internal_tamper_5() {
    // ITAMP5NOER, bit 4 of TAMP_CR3, keeps the backup registers.
    for (cr1, cr3, flags) in [(ITAMP5, 0, ITAMP5), (ITAMP5, 1 << 4, ITAMP5), (0, 0, 0)] {
        let mut p = sampled(Drive::Low);
        p.set(reg::CR3, cr3);
        let from = p.b.start(FAST, tr(0x23, 0x59, 0x58), dr(0x99, 4, 0x12, 0x31));
        p.set(reg::BKP0R, 7).set(reg::CR1, cr1).set(reg::IER, ITAMP5);
        assert_eq!(p.rises_at(from + 4), [(0, 0), (flags, 0)]);
        assert_eq!(p.b.requests(IRQ), flags != 0);
        // It rises once, and not again after a system reset.
        p.set(reg::SCR, ITAMP5);
        assert_eq!(p.read(reg::BKP0R), if flags == 0 || cr3 != 0 { 7 } else { 0 });
        p.b.mcu.reset(Reset::External).unwrap();
        p.b.enable();
        p.run();
        assert_eq!(p.sr(), 0);
    }
}

/// RM0456 rev 7 tables 17 and 644: internal tamper 11 is "IWDG reset when
/// tamper flag is set", which has the secrets that a tamper in potential mode
/// had left erased.
#[test]
fn a_reset_by_the_iwdg_with_a_flag_set_is_internal_tamper_11() {
    for (cr1, cause, flagged, expected) in [
        (ITAMP11, Reset::Watchdog, true, BITS[1] | ITAMP11),
        (ITAMP11, Reset::Watchdog, false, 0),
        (ITAMP11, Reset::WindowWatchdog, true, BITS[1]),
        (0, Reset::Watchdog, true, BITS[1]),
    ] {
        let mut p = pins(Drive::Low);
        // TAMP2NOER.
        p.set(reg::BKP0R, 7).set(reg::CR2, BITS[1]).set(reg::CR1, cr1 | BITS[1]);
        if flagged {
            p.drive(1, Drive::High);
        }
        p.b.mcu.reset(cause).unwrap();
        p.b.enable();
        p.run();
        assert_eq!(p.sr(), expected);
        p.set(reg::SCR, expected);
        assert_eq!(p.read(reg::BKP0R), if expected & ITAMP11 == 0 { 7 } else { 0 });
    }
}

/// What the model of the inputs and of TAMPTS does not have is refused.
///
/// RM0456 rev 7 section 64.7.1: the detection mode "must be configured before
/// enabling the tamper detection."
#[test]
fn what_the_inputs_do_not_have_is_refused() {
    let change = "a change of TAMP_FLTCR, or of TAMP_CR2 for an input with filtering, while a \
                  tamper input is enabled";
    let mut p = pins(Drive::Low);
    p.set(reg::CR1, ALL);
    assert_eq!(p.write(reg::FLTCR, FILTER), refusal(change));
    let mut p = pins(Drive::Low);
    p.set(reg::FLTCR, FILTER);
    let what = "level detection with filtering of the tamper inputs without RTCCLK";
    assert_eq!(p.write(reg::CR1, ALL), refusal(what));
    let mut p = sampled(Drive::Low);
    p.set(reg::FLTCR, FILTER).set(reg::CR2, ALL << TRG).set(reg::CR1, ALL);
    assert_eq!(p.write(reg::CR2, BITS[2] << TRG), refusal(change));
    // BKBLOCK is no part of the inputs' setup.
    p.set(reg::CR2, ALL << TRG | BKBLOCK);
    let mut p = pins(Drive::Low);
    p.set(reg::CR2, 1 << 17);
    let what = "TAMP_CR2's TAMPxMSK in edge detection, which only level detection with filtering \
                has";
    assert_eq!(p.write(reg::CR1, ALL), refusal(what));
    let mut p = sampled(Drive::Low);
    p.b.start(FAST, tr(0x23, 0x59, 0x58), dr(0x99, 4, 0x12, 0x31));
    p.b.set(rtc_reg::CR, rtc::TAMPTS);
    p.set(reg::CR1, ITAMP5);
    let what = "the timestamp, with RTC_CR's TAMPTS, of an internal tamper";
    let end = p.b.mcu.sim.now() + Time::from_ms(1);
    assert_eq!(p.b.mcu.advance_to(end), refusal(what).map(|()| Stop::Deadline));
    let mut p = sampled(Drive::Low);
    p.b.start(FAST, 0, DR_RESET);
    p.b.set(rtc_reg::CR, rtc::TAMPTS);
    p.set(reg::FLTCR, FILTER).set(reg::CR2, 1 << 17);
    let what = "the timestamp, with RTC_CR's TAMPTS, of a tamper input with TAMPxMSK set";
    assert_eq!(p.write(reg::CR1, ALL), refusal(what));
}

/// The LSE may not go while an input is sampled, which RCC then refuses.
///
/// RM0456 rev 7 section 64.4.2: the kernel clock "is required only for external
/// tamper inputs level with filtering".
#[test]
fn rcc_keeps_rtcclk_while_an_input_is_sampled() {
    let what = "a change of RTCCLK in RCC_BDCR while the RTC or the TAMP counts it";
    let mut p = sampled(Drive::High);
    let bdcr = p.b.mcu.read(BDCR, Size::Word).unwrap();
    p.set(reg::FLTCR, FILTER).set(reg::CR1, ALL);
    let result = p.b.mcu.write(BDCR, Size::Word, bdcr & !(1 << 15));
    assert_eq!(result, rcc::refusal(what));
    p.set(reg::CR1, 0);
    p.b.mcu.write(BDCR, Size::Word, bdcr & !(1 << 15)).unwrap();
}
