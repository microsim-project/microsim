//! The Stop modes of the STM32U5: RM0456 rev 7 sections 10.7.4 to 10.7.8 and
//! 11.6, with the wake-up times of DS14216 rev 5 tables 74 and 75.
//!
//! Deep sleep with PWR_CR1's LPMS at 0 to 2 is Stop 0, Stop 1 or Stop 2. HCLK
//! and the PCLKs stop, and with them the core, SysTick and the peripherals of
//! [`stops`], which hold where they were. The LSI and the LSE run on, and so do
//! the IWDG and the RTC on them. The pins and the SRAMs stay as they are. RCC
//! stops the other oscillators: see [`crate::rcc::u5`]. PWR_SR's STOPF is set,
//! and the booster is off.
//!
//! An interrupt from a line of EXTI, or the RTC's, wakes the chip, and so does
//! an event of a line if WFE entered the mode. HCLK runs again, and the core
//! with it, the wake-up time after that. The datasheet has the time for MSIS at
//! 24 MHz and at 1 MHz, and for the HSI16. The model takes a part of it for
//! cycles of MSIS, which a line through both gives, and so has the time for its
//! other ranges.
//!
//! From Stop 2, the chip wakes in voltage range 4 (section 10.7.8), whatever
//! range it was in.
// TODO: measure on hardware: the wake-up times at other ranges of MSIS, with an
// AHB prescaler, from the SRAMs, for which tables 74 and 75 have others, and
// with FSTEN clear, for which they have none (the model: the same time).
//!
//! Not modelled, and a fault:
//!
//! - Stop 0 and Stop 1 in voltage range 1 to 3. Section 10.7.6 has the
//!   regulator remain "in the same range as in Run mode", and section 10.5.2
//!   has the chip leave Stop mode in range 4.
// TODO: measure on hardware: the range after Stop 0 and Stop 1.
//! - Stop 3, Standby and Shutdown mode
//! - a peripheral at work that Stop 0 to 2 may clock on its request (section
//!   10.7.2): a U(S)ART, an SPI, an I2C, an LPTIM, the GPDMA or the LPDMA
//! - a mode entered while the voltage or the regulator changes

use microsim_core::PeripheralFault;
use microsim_core::chip::DomainId;
use microsim_core::peripheral::{BusCx, WaitFor, WaitRequest};
use microsim_core::sim::Time;

use super::{LPMS, Pwr, refused};
use crate::gate::{self, Gate};
use crate::{Context, Description, Shared, ramcfg};

/// LPMS of Stop 2, the last mode that the model has.
const STOP_2: u32 = 0b010;

/// The voltage range after a reset, and after Stop 2.
const RANGE_4: usize = 4;

/// Whether a peripheral of `kind` runs on HCLK or a PCLK, so that Stop mode
/// freezes it: those of [`crate::pwr::stops`], and the GPDMA and the LPDMA.
pub fn stops(kind: &str) -> bool {
    crate::pwr::stops(kind) || matches!(kind, "gpdma" | "lpdma")
}

/// Whether a peripheral of `kind` may ask for its clocks in Stop mode. RM0456
/// rev 7 table 116. An LPTIM refuses the mode itself.
fn is_autonomous(kind: &str) -> bool {
    matches!(kind, "usart" | "lpuart" | "spi" | "i2c" | "gpdma" | "lpdma")
}

/// The gates of the chip's peripherals that may ask for their clocks in Stop
/// mode.
pub fn autonomous(chip: &Description, cx: &Context) -> Vec<Gate> {
    let peripherals = chip.peripherals.iter().filter(|it| is_autonomous(&it.kind));
    peripherals.map(|peripheral| cx.gate(&peripheral.name)).collect()
}

/// How long the chip takes to wake from a Stop mode, by the clock it wakes on.
#[derive(Clone, Copy, Debug)]
pub struct WakeUpTimes {
    /// On MSIS at 24 MHz and at 1 MHz.
    msis: [Time; 2],
    hsi16: Time,
}

impl WakeUpTimes {
    /// Those of Stop 0 to Stop 2, on the LDO and on the SMPS.
    pub fn new(cx: &Context) -> [[WakeUpTimes; 3]; 2] {
        ["LDO", "SMPS"].map(|regulator| {
            [0, 1, 2].map(|mode| {
                let time = |clock| cx.time(&format!("twu({regulator},Stop{mode},{clock})"));
                WakeUpTimes { msis: [time("MSI24"), time("MSI1")], hsi16: time("HSI16") }
            })
        })
    }

    /// The time on MSIS at `msis_hz`, or on the HSI16 without it.
    ///
    /// With `a` a time and `n` a number of cycles, `a + n / 24 MHz` and `a + n
    /// / 1 MHz` are the datasheet's times.
    fn on(self, msis_hz: Option<u64>) -> Time {
        let Some(hz) = msis_hz else { return self.hsi16 };
        let [fast, slow] = self.msis.map(|time| i128::from(time.as_ps()));
        let hz = i128::from(hz);
        let time = fast + (slow - fast) * (24_000_000 - hz) / (23 * hz);
        Time::from_ps(u64::try_from(time).expect("a slower clock takes longer"))
    }
}

impl Pwr {
    /// Go into the Stop mode that LPMS selects, at `cx.cycle`.
    pub(super) fn stop_enter(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let mode = self.cr1 & LPMS;
        if mode > STOP_2 {
            return refused("Stop 3, Standby or Shutdown mode (PWR_CR1 LPMS)");
        }
        let now = cx.clock.time_of_edge(cx.cycle);
        let changes_regulator = self.changes_regulator(now);
        let shared = cx.shared_mut::<Shared>();
        shared.clocks.settle(now)?;
        if shared.clocks.is_rising() || changes_regulator {
            return refused("Stop mode while the voltage or the regulator still changes");
        }
        if mode != STOP_2 && shared.clocks.range() != RANGE_4 {
            return refused(
                "Stop 0 or Stop 1 mode in voltage range 1 to 3, as RM0456 rev 7 sections 10.5.2 \
                 and 10.7.6 disagree on the range after it",
            );
        }
        if self.autonomous.iter().any(|&gate| shared.gates.is_held(gate)) {
            return refused(
                "Stop mode with a U(S)ART, an SPI, an I2C or a DMA at work, which may ask for its \
                 clock there",
            );
        }
        shared.booster.ready_at = None;
        self.stopf = true;
        cx.gate(Pwr::stopped(cx), false);
        gate::oscillators_stop(true, cx);
        Ok(())
    }

    /// Wake from Stop mode at `cx.cycle`, on the clock that RCC selected on the
    /// way in.
    pub(super) fn stop_wake(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let mode = self.cr1 & LPMS;
        if mode == STOP_2 {
            cx.shared_mut::<Shared>().clocks.range_set(RANGE_4)?;
            self.vos = 0;
            ramcfg::check(cx);
        }
        let shared = cx.shared::<Shared>();
        let msis_hz = (!shared.wakes_on_hsi16).then_some(shared.booster.sysclk_hz);
        let time = self.wake_up_times[usize::from(self.smps)][mode as usize].on(msis_hz);
        let ps = u128::from(time.as_ps()) * u128::from(shared.clocks.rate().hz);
        let cycles = ps.div_ceil(1_000_000_000_000) as u64;
        cx.core_halt(cycles);
        // A domain runs from the edge after the one that opens it.
        self.starts = Some(cx.cycle + cycles - 1);
        Ok(())
    }

    /// Start HCLK again once the chip has woken, or have the chip poll PWR when
    /// it will have.
    pub(super) fn stop_follow(&mut self, cx: &mut BusCx) {
        let Some(cycle) = self.starts else { return };
        if cx.cycle >= cycle {
            self.starts = None;
            cx.gate(Pwr::stopped(cx), true);
            gate::oscillators_stop(false, cx);
        } else if let Some(waker) = &self.waker {
            cx.wait(WaitRequest::Cancel(0, WaitFor::Cycle(cycle)));
            cx.wait(WaitRequest::Wait(0, WaitFor::Cycle(cycle), waker.clone()));
        }
    }

    /// The domain of what Stop mode stops.
    fn stopped(cx: &BusCx) -> DomainId {
        cx.shared::<Shared>().stopped.expect("a chip with a PWR has the domain")
    }
}

#[cfg(test)]
mod tests;
