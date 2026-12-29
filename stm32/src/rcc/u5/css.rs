//! The clock security systems of the HSE and the LSE on the STM32U5, which
//! RCC_CR's CSSON and RCC_BDCR's LSECSSON switch on: RM0456 rev 7 sections
//! 11.4.11, 11.4.12, 11.8.1 and 11.8.49.
//!
//! The HSE fails as the board stops its clock: something drives a pin of the
//! crystal, such as a short to ground, or the clock on a bypassed OSC_IN stops.
//! Without CSSON, or before the HSE is ready, that is a fault, as no document
//! says what the chip does.
//!
//! With CSSON the hardware switches the HSE off. If it was SYSCLK, or clocked
//! PLL1 as SYSCLK, that PLL goes off too, and SYSCLK is the MSIS from then on,
//! or the HSI16 with RCC_CFGR1's STOPWUCK. The hardware switches on the
//! oscillators that it does as the chip wakes from Stop mode, and the chip
//! stands still until the new SYSCLK is ready. CSSON stays set until a reset,
//! and watches the HSE again once firmware has switched it on.
//!
//! CSSF requests the NMI until CSSC clears it, and is a break of the timers for
//! as long (tables 543 and 582).
//!
//! The manual does not say what a PLL does that is not SYSCLK and loses the
//! HSE, so that is a fault. So is MCO of a clock that stops with the failure.
//!
//! The LSE fails in the same way, and without LSECSSON that is a fault too.
//! LSECSSON takes a 1 once LSERDY and RTCSEL are set, and a 0 only after a
//! failure, which LSECSSD tells until the backup domain's reset. A failure
//! clears MSIPLLEN, and the LSE clocks nothing any more, though LSEON and
//! LSERDY stay set. Then RTCSEL may change. The system goes on over every reset
//! but a power-on reset.
//!
//! The RTC cannot follow a loss of its clock: a failure of the LSE while the
//! RTC counts it is a fault. So is one of an LSE that clocks anything else, and
//! one with internal tamper 3 enabled (TAMP_CR1 ITAMP3E), which erases the
//! device's secrets.
// TODO: measure on hardware: how long the detection takes (the model: until the
// next edge of HCLK), whether the break lasts until CSSC (the model: yes) or is
// a pulse, and what a clock does that changes and does not stop, which the
// model refuses. Of the LSE: what clears LSECSSD (the model: a reset of the
// backup domain alone, as RTCSEL may only change while it is set, which section
// 11.4.12 has firmware do after it has cleared LSECSSON), and whether LSERDY
// drops as it fails (the model: with LSEON, as section 11.4.12 has "no hardware
// action" on the registers).

use std::task::Waker;

use microsim_arm::nvic::NMI_LINE;
use microsim_core::PeripheralFault;
use microsim_core::peripheral::{
    BusCx, MemoryMapped, Peripheral, Reset, Size, WaitFor, WaitRequest,
};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};

use super::backup::{Backup, LSCOEN, LSCOSEL, LSECSSON, LSEON, RTCSEL, RTCSEL_LSE};
use super::hse::Hse;
use super::kernels::Source;
use super::pll::{FROM_HSE, PLLS, SRC};
use super::{
    CSSF, CSSON, HSE, HSEON, HSION, MSIKON, MSIPLLEN, MSISON, PLL1, PLL1ON, Rcc, STOPWUCK, SW,
    Tree, outputs, refused,
};
use crate::oscillator::{Oscillator, Requester};
use crate::timer::internal_break_of;
use crate::{Context, Shared};

/// The signal that is high while CSSF is set.
const FAILURE: &str = "RCC_CSS";

/// The timers with a break input.
const TIMERS: [&str; 5] = ["TIM1", "TIM8", "TIM15", "TIM16", "TIM17"];

/// RCC's waits for a change of the clock on OSC32_IN, and for one on a pin of
/// the LSE's crystal.
const LSE_WAIT: u64 = 5;
const LSE_CRYSTAL_WAITS: [u64; 2] = [LSE_WAIT, 7];

/// Where CSSF goes: the NMI and the breaks of the timers.
pub struct Failure {
    drivers: Vec<DriverId>,
    /// What they drive, from when RCC is first polled.
    driven: Option<bool>,
}

impl Failure {
    /// The signals, and the peripheral that requests the NMI.
    pub fn new(cx: &mut Context) -> Failure {
        let net = cx.signal(FAILURE);
        let nmi = cx.builder.unmapped("RCC_NMI", Nmi { failure: net, high: false, waker: None });
        cx.builder.lines_place(nmi, NMI_LINE);
        let nets = TIMERS.map(|timer| cx.signal(&internal_break_of(timer)));
        let nets = std::iter::once(net).chain(nets);
        let drivers = nets.map(|net| cx.sim.driver_add(net, Electrical::PLACEHOLDER)).collect();
        Failure { drivers, driven: None }
    }
}

/// What requests the NMI while [`FAILURE`] is high. RCC's own lines do not
/// reach [`NMI_LINE`].
struct Nmi {
    failure: NetId,
    high: bool,
    waker: Option<Waker>,
}

impl MemoryMapped for Nmi {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        unreachable!("the NMI has no registers")
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        unreachable!("the NMI has no registers")
    }
}

impl Peripheral for Nmi {
    fn poll(&mut self, cx: &mut BusCx) {
        self.high = cx.nets.level(self.failure) == Level::High;
        if let Some(waker) = &self.waker {
            cx.wait(WaitRequest::Cancel(0, WaitFor::Net(self.failure)));
            cx.wait(WaitRequest::Wait(0, WaitFor::Net(self.failure), waker.clone()));
        }
    }

    fn interrupts(&self, _: u64) -> u64 {
        u64::from(self.high)
    }

    fn waker_set(&mut self, waker: Waker) {
        self.waker = Some(waker);
    }

    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        self.high = false;
        Ok(())
    }
}

impl Backup {
    /// Whether the LSE runs, as far as RCC knows.
    fn is_running(&self) -> bool {
        self.bdcr & LSEON != 0 && self.lse.is_some()
    }

    /// Have the chip poll RCC when what the LSE runs from changes.
    pub fn lse_watch(&self, waker: Option<&Waker>, cx: &mut BusCx) {
        let (true, Some(waker)) = (self.is_running(), waker) else { return };
        match self.bypass {
            Some(bypass) => bypass.watch(LSE_WAIT, waker, cx),
            None => {
                let pins = cx.shared::<Shared>().lse_pins.clone();
                pins.iter().for_each(|pins| pins.watch(LSE_CRYSTAL_WAITS, waker, cx));
            }
        }
    }

    /// Whether the clock security system finds that the LSE failed. A clock
    /// that changes and does not stop is a fault, and so is an LSE that stops
    /// without LSECSSON.
    fn has_failed(&self, cx: &BusCx) -> Result<bool, PeripheralFault> {
        if !self.is_running() {
            return Ok(false);
        }
        // The LSE is ready, as LSECSSON is set.
        let is_watched = self.bdcr & LSECSSON != 0;
        match self.bypass {
            Some(bypass) if is_watched && bypass.has_stopped(cx.nets) => Ok(true),
            Some(bypass) => bypass.check(cx.nets).map(|()| false),
            None => {
                let pins = cx.shared::<Shared>().lse_pins.as_ref();
                match pins.is_some_and(|pins| pins.runs(cx.nets)) {
                    true => Ok(false),
                    false if is_watched => Ok(true),
                    false => refused(
                        "an LSE crystal that something stops, without the clock security system \
                         (RCC_BDCR LSECSSON)",
                    ),
                }
            }
        }
    }

    /// The bits that a write of `value` gives RCC_BDCR at `now`, by the rules
    /// for LSECSSON.
    pub fn security_check(&self, value: u32, now: Time) -> Result<u32, PeripheralFault> {
        let is_set = value & LSECSSON != 0;
        if self.bdcr & LSECSSON == 0 {
            if is_set && self.failed {
                return refused(
                    "setting RCC_BDCR's LSECSSON after a failure, before a backup domain reset",
                );
            }
            if is_set && (value & LSEON == 0 || !self.lse_ready(now) || value & RTCSEL == 0) {
                return refused(
                    "setting RCC_BDCR's LSECSSON before LSERDY and RTCSEL are set (RM0456 rev 7 \
                     section 11.4.12)",
                );
            }
            return Ok(value);
        }
        if self.failed {
            if is_set && value & !self.bdcr & LSEON != 0 {
                return refused(
                    "the LSE on again after a failure, before RCC_BDCR's LSECSSON is cleared",
                );
            }
            return Ok(value);
        }
        if value & LSEON == 0 {
            return refused("switching off the LSE while RCC_BDCR's LSECSSON has it watched");
        }
        // "Once enabled, this bit cannot be disabled, except after a LSE
        // failure detection".
        Ok(value | LSECSSON)
    }
}

impl Rcc {
    /// Notice an LSE whose clock has stopped, while LSEON is set.
    pub(super) fn lse_check(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.backup.has_failed(cx)? { self.lse_fail(cx) } else { Ok(()) }
    }

    /// The clock security system has found that the LSE failed.
    fn lse_fail(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let is_output = self.mcosel() == outputs::LSE || self.backup.lsco() == LSCOEN | LSCOSEL;
        if is_output || self.kernels.is_used(Source::Lse, &self.ccipr, cx) {
            return refused("a failure of the LSE while a peripheral, MCO or LSCO runs from it");
        }
        let shared = cx.shared::<Shared>();
        let is_counted = shared.rtc_needs_clock || shared.tamp_needs_clock;
        if is_counted && self.backup.bdcr & RTCSEL == RTCSEL_LSE {
            return refused(
                "a failure of the LSE while the RTC counts it, which the RTC's model cannot follow",
            );
        }
        if shared.lse_tamper {
            return refused(
                "a failure of the LSE with internal tamper 3 enabled (TAMP_CR1 ITAMP3E)",
            );
        }
        let locks = self.tree.cr & MSIPLLEN != 0;
        if locks {
            self.msik_lptims_check(Tree { cr: self.tree.cr & !MSIPLLEN, ..self.tree }, cx)?;
        }
        (self.backup.lse, self.backup.failed) = (None, true);
        let shared = cx.shared_mut::<Shared>();
        shared.lse = None;
        self.backup.lse_publish(shared);
        if locks { self.msi_pll_end(cx) } else { Ok(()) }
    }

    /// Notice an HSE whose clock has stopped, while HSEON is set.
    pub(super) fn hse_check(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.hse.has_failed(self.tree.cr, cx)? { self.hse_fail(cx) } else { Ok(()) }
    }

    /// The clock security system has found that the HSE failed.
    fn hse_fail(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let now = cx.clock.time_of_edge(cx.cycle);
        let mut tree = self.tree;
        tree.cr &= !HSEON;
        let is_pll1 = tree.sws == PLL1 && tree.plls[0].cfgr & SRC == FROM_HSE;
        if is_pll1 {
            tree.cr &= !PLL1ON;
            tree.plls[0] = tree.plls[0].stopped();
        }
        let runs = std::iter::zip(&PLLS, tree.plls)
            .any(|(registers, pll)| tree.cr & registers.on != 0 && pll.cfgr & SRC == FROM_HSE);
        if runs {
            return refused(
                "a failure of the HSE while it clocks a PLL that is not SYSCLK, which RM0456 does \
                 not describe",
            );
        }
        let (starts, sws) = self.backup();
        tree.cr |= starts;
        let starts = tree.cr & !self.tree.cr;
        let msi = self.msi.in_mode(tree);
        let [msis, msik] = tree.msi_ranges().map(|range| msi.oscillator(range));
        let hsi16 = self.hsi16_off();
        for (on, clock, off) in [
            (MSISON, &mut self.msis, msis),
            (MSIKON, &mut self.msik, msik),
            (HSION, &mut self.hsi16, hsi16),
        ] {
            if starts & on != 0 {
                *clock = off;
                clock.request(Requester::Rcc, true, now);
            }
        }
        // The edges start once the new SYSCLK does, if it was off.
        let mut start = None;
        if is_pll1 || tree.sws == HSE || self.sw == HSE {
            (tree.sws, self.sw) = (sws, sws);
            start = self.source(sws).and_then(Oscillator::ready_at).filter(|&ready| ready > now);
        }
        self.switch_at(tree, start, cx)?;
        self.hse.switch(false, None, cx);
        self.hse = Hse::default();
        if is_pll1 {
            self.plls[0].request(Requester::Rcc, false, now);
        }
        self.cifr |= CSSF;
        self.counted_publish(cx.shared_mut::<Shared>());
        self.kernels_follow(cx);
        self.publish(cx);
        Ok(())
    }

    /// Refuse a change of STOPWUCK by a write of `value` to RCC_CFGR1 that the
    /// clock security system rules out.
    ///
    /// Section 11.8.6: it "must not be modified when the CSS is enabled by
    /// CSSON in RCC_CR, and the system clock is HSE (SWS = 10) or a switch on
    /// HSE is requested (SW = 10)".
    pub(super) fn stop_wake_up_check(&self, value: u32) -> Result<(), PeripheralFault> {
        let is_hse = [self.tree.sws, self.sw, value & SW].contains(&HSE);
        if is_hse && self.tree.cr & CSSON != 0 && (value ^ self.stop_wake_up) & STOPWUCK != 0 {
            return refused(
                "a change of RCC_CFGR1's STOPWUCK with RCC_CR's CSSON set and the HSE as SYSCLK",
            );
        }
        Ok(())
    }

    /// Have the signals of CSSF follow it.
    pub(super) fn failure_signal(&mut self, cx: &mut BusCx) {
        let failed = self.cifr & CSSF != 0;
        if self.failure.driven != Some(failed) {
            self.failure.driven = Some(failed);
            for &driver in &self.failure.drivers {
                cx.drive(driver, if failed { Drive::High } else { Drive::Low });
            }
        }
    }
}
