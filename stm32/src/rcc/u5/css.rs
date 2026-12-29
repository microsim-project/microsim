//! The clock security system of the HSE on the STM32U5, which RCC_CR's CSSON
//! switches on: RM0456 rev 7 sections 11.4.11 and 11.8.1.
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
// TODO: measure on hardware: how long the detection takes (the model: until the
// next edge of HCLK), whether the break lasts until CSSC (the model: yes) or is
// a pulse, and what a clock does that changes and does not stop, which the
// model refuses.

use std::task::Waker;

use microsim_arm::nvic::NMI_LINE;
use microsim_core::PeripheralFault;
use microsim_core::peripheral::{
    BusCx, MemoryMapped, Peripheral, Reset, Size, WaitFor, WaitRequest,
};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};

use super::hse::Hse;
use super::pll::{FROM_HSE, PLLS, SRC};
use super::{
    CSSF, CSSON, HSE, HSEON, HSION, MSIKON, MSISON, PLL1, PLL1ON, Rcc, STOPWUCK, SW, refused,
};
use crate::oscillator::{Oscillator, Requester};
use crate::timer::internal_break_of;
use crate::{Context, Shared};

/// The signal that is high while CSSF is set.
const FAILURE: &str = "RCC_CSS";

/// The timers with a break input.
const TIMERS: [&str; 5] = ["TIM1", "TIM8", "TIM15", "TIM16", "TIM17"];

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

impl Rcc {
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
