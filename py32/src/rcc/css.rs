//! The clock security systems of the HSE and the LSE, which RCC_CR's CSSON and
//! RCC_BDCR's LSECSSON switch on, and what stops either: sections 8.3, 8.6.1 to
//! 8.6.8 and 8.6.18.
//!
//! The HSE fails as the board stops its clock: something drives a pin of the
//! crystal, such as a short to ground, or the clock on a bypassed OSC_IN stops.
//! Without CSSON, or before the HSE is ready, that is a fault, as no document
//! says what the chip does.
//!
//! With CSSON the hardware turns the HSE off, and the PLL if that runs from it.
//! If either was the system clock, HSISYS is from then on, and the hardware
//! switches the HSI on if it was off: the chip stands still until it is ready.
//! CSSF is set and requests the NMI until CSSC clears it, and is a break of the
//! timers for as long ([`FAILURE`]). CSSON stays set until a reset, and watches
//! the HSE again once firmware has switched it on.
//!
//! An HSE that fails while it clocks the RTC is a fault, with CSSON too.
//!
//! The LSE fails in the same way, and has LSECSSON, LSECSSF and LSECSSC in
//! place of those. LSECSSON takes a 1 once the LSE is ready, and a 0 only after
//! a failure, which LSECSSD tells. The hardware turns the LSE off, and the LSI
//! goes on in its place, switched on if it was off:
//!
//! - as the system clock, but on the PY32F030, whose manual does not say so
//! - for the RTC on the PY32F040 and the PY32F07x, where RTCSEL then selects
//!   the LSI
//!
//! Anything else that runs from the LSE as it fails is a fault, with LSECSSON
//! too. So is switching the LSE on again before LSECSSON was cleared.
//!
//! In Stop mode a failure of the LSE wakes the chip (table 6-1), and one of the
//! HSE cannot happen, as it is off.
// TODO: measure on hardware: how long the detection takes (the model: until the
// next edge of HCLK), whether the break lasts until CSSC (the model: yes) or is
// a pulse, and what a clock does that changes and does not stop, which the
// model refuses. Also whether RTCSEL reads as the LSI after the RTC goes on
// with it (the model: yes), and what clears LSECSSD (the model: clearing
// LSECSSON).

use microsim_arm::mcu::NMI_LINE;
use microsim_core::PeripheralFault;
use microsim_core::chip::oscillator::crystal_circuit;
use microsim_core::peripheral::{BusCx, WaitFor, WaitRequest};
use microsim_core::sim::net::Drive;
use microsim_stm32::Shared;
use microsim_stm32::crystal::CrystalPins;
use microsim_stm32::oscillator::Requester;
use microsim_stm32::rcc::RtcClock;

use super::{
    CSSC, CSSON, HSE, HSEON, HSERDYF, HSION, HSISYS, LPTIM_LSE, LSCOSEL, LSE, LSECSSC, LSECSSD,
    LSECSSON, LSEON, LSERDY, LSERDYF, LSI, LSION, LseFailure, PLL, PLLON, PllSource, RTCSEL,
    RTCSEL_LSI, Rcc, Tree, refused,
};

/// The signal of a clock failure, to the breaks of the timers.
pub(crate) const FAILURE: &str = "RCC_CSS";

/// The flags of RCC_CIFR that request the NMI, at the bits that clear them in
/// RCC_CICR.
pub(super) const FAILURES: u32 = CSSC | LSECSSC;

/// RCC's numbers for its waits for the two pins of the HSE's crystal.
const HSE_WAITS: u64 = 16;
/// The same for the LSE's crystal, and its wait for the clock of its bypass.
const LSE_WAITS: u64 = 18;
const LSE_BYPASS_WAIT: u64 = 20;

/// Whether the crystal between `pins` still has nothing else on it.
fn runs(pins: Option<&CrystalPins>, cx: &BusCx) -> bool {
    pins.is_some_and(|pins| matches!(crystal_circuit(cx.nets, pins.nets), Ok(Some(_))))
}

/// Have the chip poll RCC, as its waits from `first` on, when a pin of the
/// crystal changes.
fn watch(pins: Option<&CrystalPins>, first: u64, waker: &std::task::Waker, cx: &mut BusCx) {
    let nets = pins.map(|pins| [pins.nets.input, pins.nets.output]);
    for (id, net) in (first..).zip(nets.into_iter().flatten()) {
        cx.wait(WaitRequest::Cancel(id, WaitFor::Wave(net)));
        cx.wait(WaitRequest::Wait(id, WaitFor::Wave(net), waker.clone()));
    }
}

impl Rcc {
    /// Have the chip poll RCC when the clock of the HSE changes, while HSEON is
    /// set.
    pub(super) fn watch_hse(&self, cx: &mut BusCx) {
        let (true, Some(waker)) = (self.tree.cr & HSEON != 0, &self.waker) else { return };
        match self.bypass {
            Some(bypass) => bypass.watch(2, waker, cx),
            None => {
                let pins = cx.shared::<Shared>().hse_pins.clone();
                watch(pins.as_ref(), HSE_WAITS, waker, cx);
            }
        }
    }

    /// Notice an HSE whose clock has stopped, while HSEON is set.
    pub(super) fn check_hse(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.tree.cr & HSEON == 0 {
            return Ok(());
        }
        let now = cx.clock.time_of_edge(cx.cycle);
        let ready = self.ready_at(HSERDYF, cx.shared::<Shared>()).is_some_and(|at| now >= at);
        let watched = self.tree.cr & CSSON != 0 && ready;
        match self.bypass {
            Some(bypass) if watched && bypass.has_stopped(cx.nets) => self.fail_hse(cx),
            Some(bypass) => bypass.check(cx.nets),
            None if runs(cx.shared::<Shared>().hse_pins.as_ref(), cx) => Ok(()),
            None if watched => self.fail_hse(cx),
            None => refused(
                "an HSE crystal that something stops, without the clock security system \
                 (RCC_CR CSSON) or before HSERDY",
            ),
        }
    }

    /// The clock security system has found that the HSE failed.
    fn fail_hse(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.hse_clocks_rtc() {
            return refused("a failure of the HSE while it clocks the RTC");
        }
        let now = cx.clock.time_of_edge(cx.cycle);
        let from_hse = self.pll_on(PllSource::Hse, self.tree.cr);
        let was_sysclk = self.tree.sws == HSE || self.tree.sws == PLL && from_hse;
        let mut tree = Tree { cr: self.tree.cr & !HSEON, ..self.tree };
        if from_hse {
            tree.cr &= !PLLON;
            self.pll_since = None;
        }
        // The edges start once the HSI does, if it was off.
        let mut start = None;
        if was_sysclk {
            (tree.cr, tree.sws, self.sw) = (tree.cr | HSION, HSISYS, HSISYS);
            let ready = *self.hsi_ready_at.get_or_insert(now + self.hsi.start_up);
            start = (ready > now).then_some(ready);
        }
        self.switch_at(tree, start, cx)?;
        self.give_hse_pins(false, cx);
        (self.hse, self.bypass) = (None, None);
        self.cifr |= CSSC;
        Ok(())
    }

    /// RCC_BDCR with `value` written, as the security system of the LSE lets it
    /// be: LSECSSD is read-only, and LSECSSON stays set until a failure.
    pub(super) fn lse_security(&self, value: u32, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let (failed, on) = (self.bdcr & LSECSSD != 0, self.bdcr & LSECSSON != 0);
        if value & LSECSSON != 0 && !on && self.ready(LSERDYF, LSERDY, cx) == 0 {
            return refused("setting RCC_BDCR's LSECSSON before LSERDY");
        }
        let on = value & LSECSSON != 0 || on && !failed;
        if failed && on && value & LSEON != 0 {
            return refused(
                "the LSE switched on after a failure, before RCC_BDCR's LSECSSON is cleared",
            );
        }
        let bits = if on { LSECSSON | self.bdcr & LSECSSD } else { 0 };
        Ok(value & !(LSECSSON | LSECSSD) | bits)
    }

    /// Have the chip poll RCC when the clock of the LSE changes, while LSEON is
    /// set.
    pub(super) fn watch_lse(&self, cx: &mut BusCx) {
        let (true, Some(waker)) = (self.bdcr & LSEON != 0, &self.waker) else { return };
        match self.lse_bypass {
            Some(bypass) => bypass.watch(LSE_BYPASS_WAIT, waker, cx),
            None => {
                let pins = cx.shared::<Shared>().lse_pins.clone();
                watch(pins.as_ref(), LSE_WAITS, waker, cx);
            }
        }
    }

    /// Notice an LSE whose clock has stopped, while LSEON is set.
    pub(super) fn check_lse(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.bdcr & LSEON == 0 {
            return Ok(());
        }
        // It is ready, as LSECSSON is set.
        let watched = self.bdcr & LSECSSON != 0;
        match self.lse_bypass {
            Some(bypass) if watched && bypass.has_stopped(cx.nets) => self.fail_lse(cx),
            Some(bypass) => bypass.check(cx.nets),
            None if runs(cx.shared::<Shared>().lse_pins.as_ref(), cx) => Ok(()),
            None if watched => self.fail_lse(cx),
            None => refused(
                "an LSE crystal that something stops, without its clock security system \
                 (RCC_BDCR LSECSSON)",
            ),
        }
    }

    /// The clock security system has found that the LSE failed.
    fn fail_lse(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let now = cx.clock.time_of_edge(cx.cycle);
        let follows = self.traits.lse_failure;
        let clocks_rtc = Rcc::rtc_clock(self.bdcr) == Some(RtcClock::Lse);
        if clocks_rtc && follows != LseFailure::SysClkAndRtc {
            return refused(
                "a failure of the LSE while it clocks the RTC, which this chip's manual does not \
                 describe",
            );
        }
        if self.clocks_lptim(LPTIM_LSE, cx) {
            return refused("a failure of the LSE while it clocks the LPTIM");
        }
        if self.bdcr & LSCOSEL != 0 && self.lsc_clocks(cx) {
            return refused(
                "a failure of the LSE while it clocks a comparator, the voltage detector or the \
                 LCD controller",
            );
        }
        if self.tree.sws == LSE {
            if follows == LseFailure::Nothing {
                return refused(
                    "a failure of the LSE while it clocks SYSCLK, which this chip's manual does \
                     not describe",
                );
            }
            let lsi = &mut cx.shared_mut::<Shared>().lsi;
            lsi.request(Requester::Rcc, true, now);
            let start = lsi.ready_at().filter(|&ready| ready > now);
            (self.csr, self.sw) = (self.csr | LSION, LSI);
            self.switch_at(Tree { sws: LSI, ..self.tree }, start, cx)?;
        }
        self.give_lse_pins(false, cx);
        (self.lse, self.lse_bypass) = (None, None);
        cx.shared_mut::<Shared>().lse = None;
        self.bdcr = self.bdcr & !LSEON | LSECSSD;
        if clocks_rtc {
            self.bdcr = self.bdcr & !RTCSEL | RTCSEL_LSI;
            self.rtc_enabled_at = now;
            self.publish_rtc(cx);
        }
        self.cifr |= LSECSSC;
        Ok(())
    }

    /// Pass a failure on to the timers' breaks while its flag is set.
    pub(super) fn signal_failure(&mut self, cx: &mut BusCx) {
        let failed = self.cifr & FAILURES != 0;
        self.failure.set(if failed { Drive::High } else { Drive::Low }, cx);
    }

    /// The interrupt lines that RCC_CIFR requests.
    pub(super) fn requests(&self) -> u64 {
        let nmi = u64::from(self.cifr & FAILURES != 0) << NMI_LINE;
        nmi | u64::from(self.cifr & !FAILURES != 0) << self.irq
    }
}
