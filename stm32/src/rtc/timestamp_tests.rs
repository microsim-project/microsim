//! Tests of the timestamp of the STM32G071's RTC, with the bench of its tests:
//! the LSI as RTCCLK from cycle 0, whose edge `k` is at cycle `1280 + 500 * k`,
//! and PC13, RTC_TS, driven from outside.
//!
//! With [`FAST`], ck_apre ticks at every RTCCLK edge, and SS counts down from
//! 3 each second.

use microsim_core::sim::net::Level;
use microsim_core::{ComponentFault, Fault, FindingKind};

use super::g0_tests::{bench, refused_by};
use super::testing::{Bench, FAST, dr, tr};
use super::*;

const RCC_IOPENR: u32 = 0x4002_1034;
const GPIOC: u32 = 0x5000_0800;
/// The offsets of MODER, IDR and BSRR. RM0444 rev 6 section 6.4.
const MODER: u32 = 0x00;
const IDR: u32 = 0x10;
const BSRR: u32 = 0x18;
/// The calendar as [`started`] starts it.
const TIME: u32 = 0x0012_3456;
const DATE: u32 = 0x0024_7225;

/// [`bench`] with an outside driver on PC13, at `pc13`.
struct Pin {
    b: Bench,
    driver: DriverId,
}

impl Pin {
    fn drive(&mut self, drive: Drive) -> &mut Self {
        self.b.mcu.drive(self.driver, drive);
        self.run()
    }

    fn run(&mut self) -> &mut Self {
        let cycle = self.b.mcu.cycles() + 4;
        self.b.at(cycle);
        self
    }

    fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.b.set(offset, value);
        self.run()
    }

    fn read(&mut self, offset: u32) -> u32 {
        self.b.read(offset).unwrap()
    }

    /// RTC_SR just before RTCCLK edge `k`, and at it.
    fn rises_at(&mut self, k: u64) -> (u32, u32) {
        let cycle = self.b.edge(k) - 1;
        let before = self.b.at(cycle).read(reg::SR).unwrap();
        let cycle = self.b.edge(k);
        (before, self.b.at(cycle).read(reg::SR).unwrap())
    }

    /// RTC_TSTR, RTC_TSDR and RTC_TSSSR.
    fn stamp(&mut self) -> (u32, u32, u32) {
        (self.read(reg::TSTR), self.read(reg::TSDR), self.read(reg::TSSSR))
    }
}

fn pin(pc13: Drive) -> Pin {
    let mut b = bench();
    let part = b.mcu.sim.component_add("bench", None);
    b.mcu.sim.rails_set(part, b.mcu.rails);
    let net = b.mcu.pad("PC13").unwrap();
    let driver = b.mcu.nets_mut().driver_add(net, part, Electrical::PLACEHOLDER);
    let mut p = Pin { b, driver };
    p.drive(pc13);
    p
}

/// [`pin`], with the calendar at 12:34:56 on Wednesday 24-12-25, counting from
/// RTCCLK edge `from`, which is returned, at PREDIV_A 0 and PREDIV_S 3, and
/// RTC_CR at `cr`.
fn started(pc13: Drive, cr: u32) -> (Pin, u64) {
    let mut p = pin(pc13);
    assert_eq!((tr(0x12, 0x34, 0x56), dr(0x24, 3, 0x12, 0x25)), (TIME, DATE));
    let from = p.b.start(FAST, 0, TIME, DATE);
    p.set(reg::CR, cr);
    (p, from)
}

/// Run to just after RTCCLK edge `k`.
fn after_edge(p: &mut Pin, k: u64) {
    let cycle = p.b.edge(k) + 10;
    p.b.at(cycle);
}

/// RTC_TSDR of [`DATE`], without its year. RM0444 rev 6 section 30.6.12.
const STAMPED_DATE: u32 = DATE & 0xFF3F;

/// A rising edge of RTC_TS with TSE saves the calendar in RTC_TSTR, RTC_TSDR
/// and RTC_TSSSR, and sets TSF, at the second tick of ck_apre after it.
///
/// RM0444 rev 6 section 30.3.14: "TSF is set 2 ck_apre cycles after the
/// timestamp event occurs due to synchronization process." A revision B
/// STM32G071 on a NUCLEO-G071RB has TSF at the second tick, and RTC_TSSSR two
/// less than the SS read before the event.
#[test]
fn a_rising_edge_saves_the_calendar_at_the_second_tick_of_ck_apre() {
    let (mut p, from) = started(Drive::Low, TSE);
    after_edge(&mut p, from);
    p.drive(Drive::High);
    assert_eq!(p.rises_at(from + 2), (0, TSF));
    assert_eq!(p.stamp(), (TIME, STAMPED_DATE, 1));
}

/// The stamp follows the tick of ck_apre, not the RTCCLK edge.
///
/// RM0444 rev 6 section 30.3.14. With PREDIV_A 1, ck_apre ticks at every
/// second edge.
#[test]
fn tsf_rises_at_the_second_tick_of_ck_apre_at_its_phase() {
    let mut p = pin(Drive::Low);
    let from = p.b.start(1 << 16 | 3, 0, TIME, DATE);
    p.set(reg::CR, TSE);
    after_edge(&mut p, from + 1);
    p.drive(Drive::High);
    // Ticks at from + 2 and from + 4.
    assert_eq!(p.rises_at(from + 4), (0, TSF));
    assert_eq!(p.stamp(), (TIME, STAMPED_DATE, 1));
}

/// With TSEDGE, a falling edge is the event.
///
/// RM0444 rev 6 section 30.6.7: "1: RTC_TS input falling edge generates a
/// timestamp event".
#[test]
fn tsedge_makes_the_falling_edge_the_event() {
    let (mut p, from) = started(Drive::High, TSE | TSEDGE);
    after_edge(&mut p, from);
    p.drive(Drive::High);
    assert_eq!(p.read(reg::SR), 0, "no rising edge");
    p.drive(Drive::Low);
    assert_eq!(p.rises_at(from + 2), (0, TSF));
}

/// Enabling TSE with RTC_TS at its active level saves nothing: PC13, in the
/// RTC domain, is seen while TSE is clear too.
///
/// A revision B STM32G071 on a NUCLEO-G071RB, whose button B1 pulls PC13 up,
/// stamps nothing as TSE is set.
#[test]
fn enabling_tse_at_the_active_level_saves_nothing() {
    let (mut p, from) = started(Drive::High, TSE);
    after_edge(&mut p, from + 4);
    assert_eq!(p.read(reg::SR), 0);
}

/// An event while TSF is set or due sets TSOVF at once, and the stamp stays
/// that of the first.
///
/// RM0444 rev 6 section 30.3.14: "There is no delay in the setting of TSOVF",
/// and the timestamp registers "maintain the results of the previous event". A
/// revision B STM32G071 on a NUCLEO-G071RB has TSOVF at once, with TSF still
/// clear, and keeps the first stamp.
#[test]
fn an_event_while_tsf_is_set_or_due_sets_tsovf_at_once() {
    let (mut p, from) = started(Drive::Low, TSE);
    after_edge(&mut p, from);
    p.drive(Drive::High).drive(Drive::Low).drive(Drive::High);
    assert_eq!(p.read(reg::SR), TSOVF);
    assert_eq!(p.rises_at(from + 2), (TSOVF, TSF | TSOVF));
    p.set(reg::SCR, TSOVF);
    after_edge(&mut p, from + 4);
    p.drive(Drive::Low).drive(Drive::High);
    assert_eq!(p.read(reg::SR), TSF | TSOVF);
    after_edge(&mut p, from + 8);
    assert_eq!(p.stamp(), (TIME, STAMPED_DATE, 1));
}

/// Clearing TSF clears RTC_TSTR, RTC_TSDR and RTC_TSSSR, and the next event
/// saves a new stamp.
///
/// RM0444 rev 6 sections 30.6.11 to 30.6.13: "It is cleared when TSF bit is
/// reset." A revision B STM32G071 on a NUCLEO-G071RB has it so.
#[test]
fn clearing_tsf_clears_the_stamp() {
    let (mut p, from) = started(Drive::Low, TSE);
    after_edge(&mut p, from);
    p.drive(Drive::High);
    after_edge(&mut p, from + 2);
    p.set(reg::SCR, TSF);
    assert_eq!((p.read(reg::SR), p.stamp()), (0, (0, 0, 0)));
    // The calendar's next second starts at the tick of edge from + 4.
    after_edge(&mut p, from + 4);
    p.drive(Drive::Low).drive(Drive::High);
    assert_eq!(p.rises_at(from + 6), (0, TSF));
    assert_eq!(p.stamp(), (tr(0x12, 0x34, 0x57), STAMPED_DATE, 1));
}

/// TSF requests the interrupt with TSIE, and TSOVMF is set with TSMF.
///
/// RM0444 rev 6 sections 30.6.7 and 30.6.19.
#[test]
fn tsf_requests_the_interrupt_with_tsie() {
    let (mut p, from) = started(Drive::Low, TSE | TSIE);
    after_edge(&mut p, from);
    p.drive(Drive::High).drive(Drive::Low).drive(Drive::High);
    assert_eq!((p.read(reg::MISR), p.b.requested()), (0, false), "TSOVF alone");
    after_edge(&mut p, from + 2);
    assert_eq!((p.read(reg::MISR), p.b.requested()), (TSF | TSOVF, true));
    p.set(reg::SCR, TSF | TSOVF);
    assert_eq!((p.read(reg::MISR), p.b.requested()), (0, false));
}

/// While TSE is set, the RTC has RTC_TS's pin: the port's output does not
/// drive it, and IDR still reads it. Clearing TSE gives it back.
///
/// RM0444 rev 6 section 30.3.3 and table 153 give PC13 "RTC_TS input
/// floating", "whatever the GPIO configuration". A revision B STM32G071 on a
/// NUCLEO-G071RB lets go of PC13, driven low by its GPIO, as TSE is set.
#[test]
fn the_rtc_has_the_pin_of_rtc_ts_while_tse_is_set() {
    let (mut p, _) = started(Drive::HighZ, 0);
    p.b.mcu.sim.allow(FindingKind::FloatingInput);
    p.b.mcu.write(RCC_IOPENR, Size::Word, 1 << 2).unwrap();
    let moder = p.b.mcu.read(GPIOC + MODER, Size::Word).unwrap();
    p.b.mcu.write(GPIOC + MODER, Size::Word, moder & !(0b11 << 26) | 0b01 << 26).unwrap();
    p.b.mcu.write(GPIOC + BSRR, Size::Word, 1 << 13).unwrap();
    p.run();
    let pc13 = p.b.mcu.pad("PC13").unwrap();
    assert_eq!(p.b.mcu.nets().level(pc13), Level::High);
    p.set(reg::CR, TSE);
    assert_eq!(p.b.mcu.nets().level(pc13), Level::Floating);
    p.drive(Drive::High);
    assert_eq!(p.b.mcu.read(GPIOC + IDR, Size::Word).unwrap() >> 13 & 1, 1);
    p.drive(Drive::HighZ).set(reg::CR, 0);
    assert_eq!(p.b.mcu.nets().level(pc13), Level::High);
}

/// A floating RTC_TS is a finding while TSE is set.
#[test]
fn a_floating_timestamp_input_is_a_finding() {
    let (mut p, _) = started(Drive::HighZ, 0);
    let Err(Fault::Component { fault: ComponentFault::Finding { kind, .. }, .. }) =
        p.b.write(reg::CR, TSE)
    else {
        panic!("no finding")
    };
    assert_eq!(kind, FindingKind::FloatingInput);
}

/// What the model of the timestamp does not have is refused: TSE or TAMPTS
/// while the calendar does not count, a change of TSEDGE while TSE is set,
/// which section 30.6.7 rules out, initialisation mode while TSE is set, and
/// the timestamp of the switch to VBAT.
#[test]
fn what_the_timestamp_does_not_have_is_refused() {
    let mut p = pin(Drive::Low);
    p.b.unlock();
    let refused = refused_by::<()>("RTC", "the RTC's timestamp while the calendar does not count");
    assert_eq!(p.b.write(reg::CR, TSE), refused);
    assert_eq!(p.b.write(reg::CR, TAMPTS), refused);
    let (mut p, _) = started(Drive::Low, TSE);
    let refused = refused_by("RTC", "a change of RTC_CR's TSEDGE while TSE is set");
    assert_eq!(p.b.write(reg::CR, TSE | TSEDGE), refused);
    let refused =
        refused_by("RTC", "the RTC's initialisation mode while its timestamp is enabled or due");
    assert_eq!(p.b.write(reg::ICSR, INIT), refused);
    let refused = refused_by("RTC", "the RTC's timestamp of the switch to VBAT (RTC_CR ITSE)");
    assert_eq!(p.b.write(reg::CR, TSE | ITSE), refused);
    p.set(reg::CR, 0).set(reg::CR, TSEDGE).set(reg::CR, TSEDGE | TSE);
    assert_eq!(p.read(reg::CR), TSEDGE | TSE, "TSEDGE changes while TSE is clear");
}
