//! Standby and Shutdown mode of the STM32U5: RM0456 rev 7 sections 10.7.10 and
//! 10.7.11, with the wake-up times of DS14216 rev 5 tables 74 and 75.
//!
//! Deep sleep with PWR_CR1's LPMS at 4 or 5 is Standby, and at 6 or 7 Shutdown.
//! The core domain has no supply, so the chip leaves either through a reset.
//! The pins are in analog mode, with the pulls of PWR_PUCRx and PWR_PDCRx while
//! APC is set. The LSE, and the RTC and the TAMP on it, run on.
//!
//! In Standby, the LSI and the IWDG run on too. The SRAMs lose what they hold,
//! but the pages of SRAM2 that PWR_CR1's RRSB1, for the first 8 Kbytes, and
//! RRSB2, for the other 56, select. PWR_SR's SBF is set. PWR_CR1, PWR_CR3,
//! PWR_WUCRx, PWR_WUSR, PWR_APCR and the pull registers are kept, as their
//! descriptions have it, each "not affected when exiting Standby mode".
//! Section 10.7.10 disagrees: "All registers are reset after wake-up from
//! Standby except for PWR control register 3".
// TODO: measure on hardware which registers Standby keeps.
//!
//! Shutdown takes all SRAMs, and the registers as a power-on reset does. The
//! pulls last until the wake-up.
//!
//! A flag of PWR_WUSR wakes the chip, as do NRST and, from Standby, the IWDG.
//! The chip runs the wake-up time after that. From Standby, the datasheet has
//! it for MSIS at 4 MHz and at 1 MHz, and for FSTEN clear at 4 MHz only. The
//! model takes a part of it for cycles of MSIS, as for Stop mode, and with
//! FSTEN clear adds what 4 MHz takes longer.
// TODO: measure on hardware: the wake-up times at other ranges of MSIS, and with
// FSTEN clear. ES0587 rev 6 section 2.2.7 has the MSI run up to 25% slower for
// up to 200 µs after Standby, which the model does not.
//!
//! Not modelled, and a fault: a mode entered with a flag of PWR_WUSR set, which
//! the chip leaves at once, with a U(S)ART, an SPI, an I2C or a DMA at work, or
//! while the voltage or the regulator changes, and Shutdown with the LSI on,
//! which stops there.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryRequest, Reset};
use microsim_core::sim::Time;
use microsim_core::sim::net::Drive;

use super::{LPMS, Pwr, RRSB, refused};
use crate::pwr::Standby;
use crate::{Context, Description, Shared};

/// The size of SRAM2's first page, which RRSB1 is for (section 10.10.1). RRSB2
/// is for the rest.
pub const SRAM2_PAGE_1: u32 = 0x2000;

/// How long the chip takes to wake from Standby.
#[derive(Clone, Copy, Debug)]
struct StandbyTimes {
    /// On MSIS at 4 MHz and at 1 MHz, with FSTEN set.
    msis: [Time; 2],
    /// On MSIS at 4 MHz, with FSTEN clear.
    slow: Time,
}

impl StandbyTimes {
    /// The time on MSIS at `msis_hz`, with or without FSTEN.
    ///
    /// With `a` a time and `n` a number of cycles, `a + n / 4 MHz` and `a + n /
    /// 1 MHz` are the datasheet's times.
    fn on(self, msis_hz: u64, fsten: bool) -> Time {
        let [fast, slow] = self.msis.map(|time| i128::from(time.as_ps()));
        let from = if fsten { fast } else { i128::from(self.slow.as_ps()) };
        let hz = i128::from(msis_hz);
        let time = from + (slow - fast) * (4_000_000 - hz) / (3 * hz);
        Time::from_ps(u64::try_from(time).expect("a slower clock takes longer"))
    }
}

/// The wake-up times of Standby and Shutdown.
#[derive(Clone, Copy, Debug)]
pub struct WakeUpTimes {
    /// By regulator, without SRAM2 and with it.
    standby: [[StandbyTimes; 2]; 2],
    shutdown: Time,
}

impl WakeUpTimes {
    pub fn new(cx: &Context) -> WakeUpTimes {
        let standby = ["LDO", "SMPS"].map(|regulator| {
            ["Standby", "StandbySRAM2"].map(|mode| {
                let time = |on| cx.time(&format!("twu({regulator},{mode},{on})"));
                StandbyTimes { msis: [time("MSI4"), time("MSI1")], slow: time("MSI4,FSTEN0") }
            })
        });
        WakeUpTimes { standby, shutdown: cx.time("twu(Shutdown)") }
    }
}

/// The addresses of the SRAMs that lose their supply, with the bits of PWR_CR1
/// that keep it in Standby.
pub fn srams(chip: &Description) -> Vec<(u32, u32)> {
    let sram4 = chip.sram4.map(|(base, _)| (base, 0));
    let (sram2, _) = chip.sram2.expect("a U5 has SRAM2");
    let pages = [(sram2, 1 << 5), (sram2 + SRAM2_PAGE_1, 1 << 6)];
    [(chip.ram.0, 0)].into_iter().chain(sram4).chain(pages).collect()
}

/// The reset that the mode `cr1` selects is left by, if it is Standby or
/// Shutdown.
pub fn mode(cr1: u32) -> Option<Reset> {
    match cr1 & LPMS {
        0b100 | 0b101 => Some(Reset::Standby),
        0b110 | 0b111 => Some(Reset::Shutdown),
        _ => None,
    }
}

impl Pwr {
    /// Go into Standby or Shutdown, which the chip leaves by a reset after
    /// `cause`.
    pub(super) fn standby_enter(
        &mut self,
        cause: Reset,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.wake_up.read(cx);
        if self.wake_up.status(cx) != 0 {
            return refused(
                "Standby or Shutdown mode with a flag of PWR_WUSR set, which the chip leaves at \
                 once",
            );
        }
        if self.is_changing(cx)? {
            return refused("Standby or Shutdown while the voltage or the regulator still changes");
        }
        if self.is_autonomous_at_work(cx) {
            return refused(
                "Standby or Shutdown mode with a U(S)ART, an SPI, an I2C or a DMA at work",
            );
        }
        cx.hold_in_reset(cause);
        Ok(())
    }

    /// While the chip is in Standby or Shutdown, take the supply from the
    /// SRAMs, and wake the chip once PWR_WUSR has a flag.
    pub(super) fn standby_follow(&mut self, cx: &mut BusCx) {
        if self.standby == Standby::Entering {
            self.standby = Standby::Asleep;
            let kept = if self.shutdown { 0 } else { self.cr1 & RRSB };
            for &(sram, _) in self.srams.iter().filter(|&&(_, keeps)| kept & keeps == 0) {
                cx.memory(MemoryRequest::PowerOff(sram));
            }
        }
        if self.standby != Standby::Asleep || self.wake_up.status(cx) == 0 {
            return;
        }
        self.standby = Standby::No;
        let time = if self.shutdown {
            self.kept_clear(cx);
            self.standby_times.shutdown
        } else {
            let with_sram2 = usize::from(self.cr1 & RRSB != 0);
            let times = self.standby_times.standby[usize::from(self.smps)][with_sram2];
            times.on(cx.shared::<Shared>().booster.sysclk_hz, self.fsten)
        };
        cx.shared_mut::<Shared>().woken_until = Some(cx.clock.time_of_edge(cx.cycle) + time);
        let (driver, high) = &mut self.woken;
        *high = !*high;
        cx.drive(*driver, if *high { Drive::High } else { Drive::Low });
    }
}

#[cfg(test)]
mod tests;
