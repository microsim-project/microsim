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
//! RRSB2, for the other 56, select. Either keeps the backup SRAM too, as does
//! PWR_BDCR1's BREN (section 10.10.9). PWR_SR's SBF is set. PWR_CR1, PWR_CR3,
//! PWR_WUCRx, PWR_WUSR, PWR_APCR and the pull registers are kept, as their
//! descriptions have it, each "not affected when exiting Standby mode".
//! Section 10.7.10 disagrees: "All registers are reset after wake-up from
//! Standby except for PWR control register 3".
// TODO: measure on hardware which registers Standby keeps.
//!
//! With BREN set, LPMS at 6 or 7 is Standby too. Shutdown takes all SRAMs, and
//! the registers as a power-on reset does. The pulls last until the wake-up.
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
use microsim_core::peripheral::{BusCx, Reset};
use microsim_core::sim::Time;
use microsim_core::sim::net::Drive;

use super::{LPMS, Pwr, RRSB, refused};
use crate::memory_map::{SRAM1_PAGE, SRAM2_PAGE_1, sram3_pages, sram5_pages};
use crate::pwr::Standby;
use crate::ramcfg::ecc;
use crate::{Context, Description, Shared};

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

/// A page of an SRAM, or SRAM4, with a supply of its own.
#[derive(Clone, Copy, Debug)]
pub struct Sram {
    pub base: u32,
    /// The bit of PWR_CR2, or 32 places above it of PWR_CR4, that switches its
    /// supply off in Stop mode.
    pub stop_off: u64,
    /// The bit of PWR_CR1 that keeps its supply in Standby and in Stop 3, if it
    /// is a page of SRAM2.
    pub standby_on: u32,
}

/// The bit of a page for [`Sram::stop_off`], in a memory whose first `count`
/// pages have theirs in PWR_CR2 from `low` up, and the others in PWR_CR4 from
/// `high` up: sections 10.10.2 and 10.10.41.
fn page_bit(page: usize, count: usize, low: usize, high: usize) -> u64 {
    1 << if page < count { low + page } else { 32 + high + page - count }
}

/// The SRAMs that may lose their supply.
pub fn srams(chip: &Description) -> Vec<Sram> {
    let (sram1, size) = chip.ram;
    let sram1 = (sram1..sram1 + size).step_by(SRAM1_PAGE as usize).enumerate();
    let sram1 =
        sram1.map(|(page, base)| Sram { base, stop_off: page_bit(page, 3, 0, 0), standby_on: 0 });
    let (sram2, _) = chip.sram2.expect("a U5 has SRAM2");
    let sram2 = [
        Sram { base: sram2, stop_off: 1 << 4, standby_on: 1 << 5 },
        Sram { base: sram2 + SRAM2_PAGE_1, stop_off: 1 << 5, standby_on: 1 << 6 },
    ];
    let sram3 = sram3_pages(chip).enumerate();
    let sram3 = sram3.map(|(page, (_, base))| Sram {
        base,
        stop_off: page_bit(page, 8, 16, 10),
        standby_on: 0,
    });
    let sram5 = sram5_pages(chip).enumerate();
    let sram5 =
        sram5.map(|(page, (_, base))| Sram { base, stop_off: 1 << (48 + page), standby_on: 0 });
    let sram4 = chip.sram4.map(|(base, _)| Sram { base, stop_off: 1 << 6, standby_on: 0 });
    sram1.chain(sram2).chain(sram3).chain(sram4).chain(sram5).collect()
}

/// The reset that the mode `cr1` selects is left by, if it is Standby or
/// Shutdown.
///
/// Section 10.7.11: "If BREN = 1, the Standby mode is entered instead of
/// Shutdown mode."
pub fn mode(cr1: u32, bren: bool) -> Option<Reset> {
    match cr1 & LPMS {
        0b110 | 0b111 if bren => Some(Reset::Standby),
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
            for sram in self.srams.iter().filter(|sram| kept & sram.standby_on == 0) {
                ecc::power_off(sram.base, cx);
            }
            if let Some((base, _)) = self.backup_sram.filter(|_| kept == 0 && !self.bren) {
                ecc::power_off(base, cx);
            }
        }
        if self.standby != Standby::Asleep || self.wake_up.status(cx) == 0 {
            return;
        }
        self.standby = Standby::No;
        self.usb_pads_follow(false, cx);
        let time = if self.shutdown {
            self.kept_clear(cx);
            self.standby_times.shutdown
        } else {
            let with_sram2 = usize::from(self.cr1 & RRSB != 0);
            let times = self.standby_times.standby[usize::from(self.smps)][with_sram2];
            times.on(cx.shared::<Shared>().u5.booster.sysclk_hz, self.fsten)
        };
        cx.shared_mut::<Shared>().woken_until = Some(cx.clock.time_of_edge(cx.cycle) + time);
        let (driver, high) = &mut self.woken;
        *high = !*high;
        cx.drive(*driver, if *high { Drive::High } else { Drive::Low });
    }
}

#[cfg(test)]
mod tests;
