//! The clock security system of the HSE, which RCC_CR's CSSON switches on, and
//! what stops the HSE: sections 8.3 and 8.6.1 to 8.6.8.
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
// TODO: measure on hardware: how long the detection takes (the model: until the
// next edge of HCLK), whether the break lasts until CSSC (the model: yes) or is
// a pulse, and what a clock does that changes and does not stop, which the
// model refuses.

use microsim_arm::mcu::NMI_LINE;
use microsim_core::PeripheralFault;
use microsim_core::chip::oscillator::crystal_circuit;
use microsim_core::peripheral::{BusCx, WaitFor, WaitRequest};
use microsim_core::sim::net::Drive;
use microsim_stm32::Shared;
use microsim_stm32::crystal::CrystalPins;

use super::{
    CSSC, CSSON, HSE, HSEON, HSERDYF, HSION, HSISYS, PLL, PLLON, PllSource, Rcc, Tree, refused,
};

/// The signal of a clock failure, to the breaks of the timers.
pub(crate) const FAILURE: &str = "RCC_CSS";

/// The flags of RCC_CIFR that request the NMI, at the bits that clear them in
/// RCC_CICR.
pub(super) const FAILURES: u32 = CSSC;

/// RCC's numbers for its waits for the two pins of the HSE's crystal.
const HSE_WAITS: u64 = 16;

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
