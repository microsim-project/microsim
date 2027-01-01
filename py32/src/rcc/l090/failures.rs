//! The clock security systems of the HSE and the LSE: PY32L090 Reference Manual
//! (Chinese) V0.2 section 6.3.3. They do what [`crate::rcc::css`] says, but
//! that the RTC goes on from the LSI when the LSE fails. Section 6.3.3.2 says
//! so of the LPTIMs and the IWDG too, where the model refuses it.

use microsim_arm::mcu::NMI_LINE;
use microsim_core::PeripheralFault;
use microsim_core::peripheral::BusCx;
use microsim_core::sim::net::Drive;
use microsim_stm32::Shared;
use microsim_stm32::crystal::CrystalPins;
use microsim_stm32::oscillator::Requester;
use microsim_stm32::rcc::RtcClock;

use super::super::css::FAILURES;
use super::{
    CSSC, CSSON, HSE, HSE_BYPASS_WAIT, HSE_WAITS, HSEON, HSERDYF, HSION, HSISYS, LSE,
    LSE_BYPASS_WAIT, LSE_WAITS, LSECSSC, LSECSSD, LSECSSON, LSEEN, LSEEN_OFF, LSI, LSION, PLL,
    PLLON, RTCSEL, RTCSEL_LSI, Rcc, Tree, refused,
};

/// Whether the crystal between `pins` still has nothing else on it.
fn runs(pins: Option<&CrystalPins>, cx: &BusCx) -> bool {
    pins.is_some_and(|pins| pins.runs(cx.nets))
}

impl Rcc {
    /// Have the chip poll RCC when the clock of the HSE or the LSE changes,
    /// while it is on.
    pub(super) fn oscillators_watch(&self, cx: &mut BusCx) {
        let Some(waker) = &self.waker else { return };
        if self.tree.cr & HSEON != 0 {
            match self.hse_bypass {
                Some(bypass) => bypass.watch(HSE_BYPASS_WAIT, waker, cx),
                None => {
                    let pins = cx.shared::<Shared>().hse_pins.clone();
                    pins.iter().for_each(|pins| pins.watch(HSE_WAITS, waker, cx));
                }
            }
        }
        if Rcc::lse_is_on(self.bdcr) {
            match self.lse_bypass {
                Some(bypass) => bypass.watch(LSE_BYPASS_WAIT, waker, cx),
                None => {
                    let pins = cx.shared::<Shared>().lse_pins.clone();
                    pins.iter().for_each(|pins| pins.watch(LSE_WAITS, waker, cx));
                }
            }
        }
    }

    /// Notice an HSE whose clock has stopped, while HSEON is set.
    pub(super) fn hse_check(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.tree.cr & HSEON == 0 {
            return Ok(());
        }
        let now = cx.clock.time_of_edge(cx.cycle);
        let ready = self.ready_at(HSERDYF, cx.shared::<Shared>()).is_some_and(|at| now >= at);
        let watched = self.tree.cr & CSSON != 0 && ready;
        match self.hse_bypass {
            Some(bypass) if watched && bypass.has_stopped(cx.nets) => self.hse_fail(cx),
            Some(bypass) => bypass.check(cx.nets),
            None if runs(cx.shared::<Shared>().hse_pins.as_ref(), cx) => Ok(()),
            None if watched => self.hse_fail(cx),
            None => refused(
                "an HSE crystal that something stops, without the clock security system \
                 (RCC_CR CSSON) or before HSERDY",
            ),
        }
    }

    /// The clock security system has found that the HSE failed: section
    /// 6.3.3.1. The HSE and the PLL that runs from it go off, and HSISYS is the
    /// system clock if either was.
    fn hse_fail(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.hse_clocks_rtc() {
            return refused("a failure of the HSE while it clocks the RTC");
        }
        let now = cx.clock.time_of_edge(cx.cycle);
        let from_hse = self.pll_on(true, self.tree.cr);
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
        self.hse_pins_give(false, cx);
        (self.hse, self.hse_bypass) = (None, None);
        self.cifr |= CSSC;
        Ok(())
    }

    /// Notice an LSE whose clock has stopped, while it is on.
    pub(super) fn lse_check(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !Rcc::lse_is_on(self.bdcr) {
            return Ok(());
        }
        // It is ready, as LSECSSON is set.
        let watched = self.bdcr & LSECSSON != 0;
        match self.lse_bypass {
            Some(bypass) if watched && bypass.has_stopped(cx.nets) => self.lse_fail(cx),
            Some(bypass) => bypass.check(cx.nets),
            None if runs(cx.shared::<Shared>().lse_pins.as_ref(), cx) => Ok(()),
            None if watched => self.lse_fail(cx),
            None => refused(
                "an LSE crystal that something stops, without its clock security system \
                 (RCC_BDCR LSECSSON)",
            ),
        }
    }

    /// The clock security system has found that the LSE failed.
    fn lse_fail(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let now = cx.clock.time_of_edge(cx.cycle);
        if self.tree.sws == LSE {
            let lsi = &mut cx.shared_mut::<Shared>().lsi;
            lsi.request(Requester::Rcc, true, now);
            let start = lsi.ready_at().filter(|&ready| ready > now);
            (self.bdcr, self.sw) = (self.bdcr | LSION, LSI);
            self.switch_at(Tree { sws: LSI, ..self.tree }, start, cx)?;
        }
        // Refuses the peripherals that run from the LSE but the RTC.
        self.low_speed_check(true, cx)?;
        self.lse_pins_give(false, cx);
        (self.lse, self.lse_bypass) = (None, None);
        cx.shared_mut::<Shared>().lse = None;
        let clocks_rtc = Rcc::rtc_clock(self.bdcr) == Some(RtcClock::Lse);
        self.bdcr = self.bdcr & !LSEEN | LSEEN_OFF | LSECSSD;
        if clocks_rtc {
            self.bdcr = self.bdcr & !RTCSEL | RTCSEL_LSI;
            self.rtc_enabled_at = now;
            self.rtc_publish(cx);
        }
        self.cifr |= LSECSSC;
        Ok(())
    }

    /// Pass a failure on to the timers' breaks while its flag is set.
    pub(super) fn failure_signal(&mut self, cx: &mut BusCx) {
        let failed = self.cifr & FAILURES != 0;
        self.failure.set(if failed { Drive::High } else { Drive::Low }, cx);
    }

    /// The interrupt lines that RCC_CIFR requests.
    pub(super) fn requests(&self) -> u64 {
        let nmi = u64::from(self.cifr & FAILURES != 0) << NMI_LINE;
        nmi | u64::from(self.cifr & !FAILURES != 0) << self.irq
    }
}
