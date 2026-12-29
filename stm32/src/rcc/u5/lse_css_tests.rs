//! Tests of the clock security system of the LSE on the STM32U545, on the whole
//! chip: RM0456 rev 7 sections 11.4.12 and 11.8.49.

use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical};
use microsim_core::{Fault, Lines};

use super::backup::*;
use super::backup_tests::{bdcr_write, clock, unlocked, with_clock};
use super::tests::{chip, pass, read, refusal, write};
use super::*;
use crate::stm32u545::Standalone;
use crate::testing::crystal_place;

/// The LSE, ready, for the RTC and the peripherals, with LSECSSON.
const WATCHED: u32 = LSEON | RTCSEL_LSE | LSESYSEN | LSECSSON;
const READY: u32 = LSERDY | LSESYSRDY;
/// RCC_CR after a reset, with MSIS and MSIK on and ready.
const CR: u32 = 0x35;

/// The chip with a crystal on the LSE, and U2, which can short one of its pins
/// to ground, or whose clock on OSC32_IN can stop.
struct Failing {
    mcu: Standalone,
    driver: DriverId,
}

impl Failing {
    /// With U2 on `pin`, and the LSE off.
    fn off(pin: &str) -> Failing {
        let mut mcu = unlocked(chip());
        crystal_place(&mut mcu, ["PC14", "PC15"], 32_768, Time::from_ms(1));
        let (rails, net) = (mcu.rails, mcu.pad(pin).unwrap());
        let mut u2 = mcu.sim.component_build("U2", None).on(rails);
        let driver = u2.driver_add(net, Electrical::PLACEHOLDER);
        Failing { mcu, driver }
    }

    /// With U2 on PC14, and `bdcr` in RCC_BDCR once the LSE is ready.
    #[track_caller]
    fn running(bdcr: u32) -> Failing {
        let mut s = Failing::off("PC14");
        s.start(bdcr);
        s
    }

    /// Switch the LSE on, and write `bdcr` to RCC_BDCR once it is ready.
    #[track_caller]
    fn start(&mut self, bdcr: u32) {
        self.write(LSEON).unwrap();
        self.pass(1100);
        self.write(bdcr).unwrap();
        self.pass(100);
    }

    #[track_caller]
    fn pass(&mut self, us: u64) {
        pass(&mut self.mcu, Time::from_us(us));
    }

    fn read(&mut self) -> u32 {
        read(&mut self.mcu, reg::BDCR)
    }

    fn write(&mut self, bdcr: u32) -> Result<(), Fault> {
        bdcr_write(&mut self.mcu, bdcr)
    }

    /// Short the pin to ground, and let 10 µs pass.
    #[track_caller]
    fn fail(&mut self) {
        self.mcu.sim.drive(self.driver, Drive::Low);
        self.pass(10);
    }

    /// The fault as the pin is shorted to ground.
    #[track_caller]
    fn fault(&mut self) -> String {
        self.mcu.sim.drive(self.driver, Drive::Low);
        let until = self.mcu.sim.now() + Time::from_us(1);
        self.mcu.advance_to(until).unwrap_err().to_string()
    }
}

/// RM0456 rev 7 section 11.4.12: "LSECSSON must be written after LSE is enabled
/// (LSEON enabled) and ready (LSERDY set by hardware), and after the RTC clock
/// has been selected by RTCSEL."
#[test]
fn lsecsson_needs_lserdy_and_rtcsel() {
    let what = "setting RCC_BDCR's LSECSSON before LSERDY and RTCSEL are set (RM0456 rev 7 \
                section 11.4.12)";
    let mut s = Failing::off("PC14");
    assert_eq!(s.write(RTCSEL_LSE | LSECSSON), refusal(what));
    s.write(LSEON | RTCSEL_LSE).unwrap();
    assert_eq!(s.write(LSEON | RTCSEL_LSE | LSECSSON), refusal(what));
    let mut s = Failing::running(LSEON);
    assert_eq!(s.write(LSEON | LSECSSON), refusal(what));
    // RTCSEL may be any clock.
    s.write(LSEON | RTCSEL_LSI | LSECSSON).unwrap();
    assert_eq!(s.read(), LSEON | LSERDY | RTCSEL_LSI | LSECSSON);
}

/// RM0456 rev 7 section 11.8.49: "Once enabled, this bit cannot be disabled,
/// except after a LSE failure detection (LSECSSD = 1)". Section 11.4.12: it
/// "works also under system reset (excluding power-on reset)".
#[test]
fn lsecsson_stays_set_over_a_system_reset() {
    let mut s = Failing::running(WATCHED);
    s.write(WATCHED & !LSECSSON).unwrap();
    assert_eq!(s.read(), WATCHED | READY);
    let what = "switching off the LSE while RCC_BDCR's LSECSSON has it watched";
    assert_eq!(s.write(RTCSEL_LSE | LSECSSON), refusal(what));
    s.mcu.reset(Reset::Software).unwrap();
    s.mcu = unlocked(s.mcu);
    s.fail();
    assert_eq!(s.read(), WATCHED | READY | LSECSSD);
    s.mcu.reset(Reset::PowerOn).unwrap();
    s.mcu = unlocked(s.mcu);
    assert_eq!(s.read(), 0);
}

/// RM0456 rev 7 section 11.4.12: "the LSE clock is no longer supplied to the
/// RTC, but no hardware action is made to the registers."
#[test]
fn a_failed_lse_sets_lsecssd_and_clocks_nothing() {
    for pin in ["PC14", "PC15"] {
        let mut s = Failing::off(pin);
        s.start(WATCHED | RTCEN);
        assert_eq!(s.read(), WATCHED | RTCEN | READY);
        s.fail();
        assert_eq!(s.read(), WATCHED | RTCEN | READY | LSECSSD, "{pin}");
        // USART3 on the LSE.
        write(&mut s.mcu, reg::CCIPR1, 0b11 << 4).unwrap();
        let what = "the clock of a peripheral whose kernel clock (RCC_CCIPR) is off or not ready";
        assert_eq!(write(&mut s.mcu, reg::APB1ENR1, 1 << 18), refusal(what));
    }
}

/// RM0456 rev 7 section 11.8.49: RTCSEL "cannot be changed anymore unless the
/// backup domain is reset, or unless a failure is detected on LSE (LSECSSD is
/// set)". Section 11.4.12 has firmware clear LSECSSON and then LSEON first.
#[test]
fn rtcsel_may_change_after_a_failure() {
    let mut s = Failing::running(WATCHED);
    s.fail();
    s.write(RTCSEL_LSE).unwrap();
    assert_eq!(s.read(), RTCSEL_LSE | LSECSSD);
    s.write(RTCSEL_LSI | RTCEN | LSION).unwrap();
    s.pass(1000);
    assert_eq!(s.read(), RTCSEL_LSI | RTCEN | LSION | LSIRDY | LSECSSD);
}

/// The LSE can run again after a failure, but the clock security system only
/// after a reset of the backup domain, which clears LSECSSD.
#[test]
fn a_backup_domain_reset_ends_a_failure() {
    let mut s = Failing::running(WATCHED);
    s.fail();
    let what = "the LSE on again after a failure, before RCC_BDCR's LSECSSON is cleared";
    s.write(RTCSEL_LSE | LSECSSON).unwrap();
    assert_eq!(s.write(LSEON | RTCSEL_LSE | LSECSSON), refusal(what));
    s.write(RTCSEL_LSE).unwrap();
    s.mcu.sim.drive(s.driver, Drive::HighZ);
    s.write(LSEON | RTCSEL_LSE).unwrap();
    assert_eq!(s.read(), LSEON | RTCSEL_LSE | LSECSSD);
    s.pass(1100);
    assert_eq!(s.read(), LSEON | LSERDY | RTCSEL_LSE | LSECSSD);
    let what = "setting RCC_BDCR's LSECSSON after a failure, before a backup domain reset";
    assert_eq!(s.write(LSEON | RTCSEL_LSE | LSECSSON), refusal(what));
    s.write(RTCSEL_LSE).unwrap();
    s.pass(200);
    s.write(BDRST).unwrap();
    assert_eq!(s.read(), BDRST);
    s.write(0).unwrap();
    s.start(WATCHED);
    s.fail();
    assert_eq!(s.read(), WATCHED | READY | LSECSSD);
}

/// RM0456 rev 7 section 11.4.12: "If the MSI was in PLL-mode, this mode is
/// disabled." Section 11.8.1: MSIPLLEN is cleared by hardware "when LSE is
/// disabled (LSEON = 0) or when the CSS on LSE detects a LSE failure".
#[test]
fn a_failed_lse_ends_the_msis_pll_mode() {
    let mut s = Failing::running(WATCHED);
    write(&mut s.mcu, reg::CR, CR | MSIPLLEN | MSIPLLSEL).unwrap();
    assert_eq!(s.mcu.chip.clock().hz(), 3_997_696);
    s.fail();
    assert_eq!(read(&mut s.mcu, reg::CR), CR | MSIPLLSEL);
    assert_eq!(s.mcu.chip.clock().hz(), 4_000_000);
}

/// RM0456 rev 7 section 11.4.7: a clock on OSC32_IN is the LSE too. One that
/// stops is a failure, and one that changes is refused, as nothing says what is
/// detected then.
#[test]
fn a_bypassed_lse_fails_as_its_clock_stops() {
    let bypassed = |bdcr| {
        let (mcu, driver) = with_clock(32_768);
        let mut s = Failing { mcu, driver };
        s.write(LSEBYP | LSEON).unwrap();
        s.pass(100);
        s.write(LSEBYP | bdcr).unwrap();
        s.pass(100);
        s
    };
    let mut s = bypassed(WATCHED);
    s.fail();
    assert_eq!(s.read(), LSEBYP | WATCHED | READY | LSECSSD);
    let what = "a change of the clock on the LSE's pin";
    let mut s = bypassed(WATCHED);
    s.mcu.sim.drive(s.driver, clock(40_000));
    let until = s.mcu.sim.now() + Time::from_us(1);
    let fault = s.mcu.advance_to(until).unwrap_err().to_string();
    assert!(fault.contains(what), "{fault}");
}

/// No document says what an LSE that stops does to the chip without the clock
/// security system.
#[test]
fn an_lse_that_stops_unwatched_is_a_fault() {
    let what = "an LSE crystal that something stops, without the clock security system";
    assert!(Failing::running(LSEON | RTCSEL_LSE).fault().contains(what));
    let mut s = Failing::off("PC14");
    s.write(LSEON).unwrap();
    s.pass(900);
    assert!(s.fault().contains(what));
    // One that is off is nothing.
    let mut s = Failing::running(LSEON);
    s.write(0).unwrap();
    s.fail();
}

/// The peripherals and outputs cannot follow an LSE that stops, nor the RTC.
#[test]
fn a_failure_of_an_lse_that_something_uses_is_a_fault() {
    let used = "a failure of the LSE while a peripheral, MCO or LSCO runs from it";
    let mut s = Failing::running(WATCHED);
    write(&mut s.mcu, reg::CFGR1, outputs::LSE << 24).unwrap();
    assert!(s.fault().contains(used));
    let mut s = Failing::running(WATCHED);
    s.write(WATCHED | LSCOEN | LSCOSEL).unwrap();
    assert!(s.fault().contains(used));
    // LSCO of the LSI goes on.
    let mut s = Failing::running(WATCHED);
    s.write(WATCHED | LSION).unwrap();
    s.pass(1000);
    s.write(WATCHED | LSION | LSCOEN).unwrap();
    s.fail();
    // USART3 on the LSE.
    let mut s = Failing::running(WATCHED);
    write(&mut s.mcu, reg::CCIPR1, 0b11 << 4).unwrap();
    write(&mut s.mcu, reg::APB1ENR1, 1 << 18).unwrap();
    assert!(s.fault().contains(used));
}

/// With Stop 3 mode selected, but the chip in Run mode, before it or after
/// another Stop mode.
#[test]
fn a_failure_in_run_mode_does_not_mind_which_stop_mode_is_selected() {
    let mut s = Failing::running(WATCHED);
    // PWR_CR1's LPMS.
    s.mcu.write(0x4602_0800, Size::Word, 0b011).unwrap();
    s.fail();
    assert_ne!(s.read() & LSECSSD, 0);
}

/// The wakeup timer and the calendar cannot follow a loss of RTCCLK, unless it
/// is the LSI.
#[test]
fn a_failure_of_an_lse_that_the_rtc_counts_is_a_fault() {
    const RTC: u32 = 0x4600_7800;
    let counting = |rtcsel| {
        let mut s = Failing::running(LSEON | LSION);
        s.pass(1000);
        s.write(LSEON | LSION | RTCEN | rtcsel | LSECSSON).unwrap();
        write(&mut s.mcu, reg::APB3ENR, 1 << 21).unwrap();
        // RTC_WPR's keys, and RTC_CR's WUTE.
        for (offset, value) in [(0x24, 0xCA), (0x24, 0x53), (0x18, 1 << 10)] {
            s.mcu.write(RTC + offset, Size::Word, value).unwrap();
        }
        s
    };
    assert!(counting(RTCSEL_LSE).fault().contains("a failure of the LSE while the RTC counts it"));
    counting(RTCSEL_LSI).fail();
}

/// RM0456 rev 7 section 64.7.1: ITAMP3E enables "internal tamper 3" on the
/// "LSE monitoring", which erases the backup registers. A reset of the backup
/// domain clears it.
#[test]
fn a_failure_with_internal_tamper_3_enabled_is_a_fault() {
    const TAMP_CR1: u32 = 0x4600_7C00;
    let what = "a failure of the LSE with internal tamper 3 enabled (TAMP_CR1 ITAMP3E)";
    let enabled = |cr1| {
        let mut s = Failing::running(WATCHED);
        write(&mut s.mcu, reg::APB3ENR, 1 << 21).unwrap();
        s.mcu.write(TAMP_CR1, Size::Word, cr1).unwrap();
        s
    };
    assert!(enabled(1 << 18).fault().contains(what));
    enabled(1 << 16).fail();
    let mut s = enabled(1 << 18);
    s.mcu.write(TAMP_CR1, Size::Word, 0).unwrap();
    s.fail();
    // A reset of the backup domain, for which the LSE has to be off.
    let mut s = Failing::running(LSEON | RTCSEL_LSE);
    write(&mut s.mcu, reg::APB3ENR, 1 << 21).unwrap();
    s.mcu.write(TAMP_CR1, Size::Word, 1 << 18).unwrap();
    s.write(RTCSEL_LSE).unwrap();
    s.pass(200);
    s.write(BDRST).unwrap();
    s.write(0).unwrap();
    s.start(WATCHED);
    s.fail();
    // Over a system reset it stays enabled.
    let mut s = enabled(1 << 18);
    s.mcu.reset(Reset::Software).unwrap();
    assert!(s.fault().contains(what));
}

/// RM0456 rev 7 section 11.4.12: "the CSS on LSE detection event is also
/// connected to an EXTI line", line 24 by table 189, with vector 125 by table
/// 186.
#[test]
fn a_failed_lse_is_a_rising_edge_on_exti_line_24() {
    const EXTI: u32 = 0x4602_2000;
    let [rtsr, ftsr, rpr, fpr, imr] = [0x00, 0x04, 0x0C, 0x10, 0x80].map(|offset| EXTI + offset);
    for (edges, pending, requests) in
        [(rtsr, [1 << 24, 0], Lines::line(125)), (ftsr, [0, 0], Lines::NONE)]
    {
        let mut s = Failing::running(WATCHED);
        s.mcu.write(edges, Size::Word, 1 << 24).unwrap();
        s.mcu.write(imr, Size::Word, 1 << 24).unwrap();
        s.pass(10);
        assert_eq!(*s.mcu.chip.io.interrupts(s.mcu.cycles()), Lines::NONE);
        s.fail();
        assert_eq!([rpr, fpr].map(|reg| s.mcu.read(reg, Size::Word).unwrap()), pending);
        assert_eq!(*s.mcu.chip.io.interrupts(s.mcu.cycles()), requests);
        // LSECSSD drops with the reset of the backup domain.
        s.mcu.write(rpr, Size::Word, 1 << 24).unwrap();
        s.write(0).unwrap();
        s.write(BDRST).unwrap();
        s.pass(10);
        let expected = [0, if edges == ftsr { 1 << 24 } else { 0 }];
        assert_eq!([rpr, fpr].map(|reg| s.mcu.read(reg, Size::Word).unwrap()), expected);
    }
}
