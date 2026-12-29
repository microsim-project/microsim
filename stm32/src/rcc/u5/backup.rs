//! RCC_BDCR of the STM32U5, with the low-speed clocks LSE and LSI: RM0456 rev 7
//! sections 11.4.7, 11.4.8 and 11.8.49, and DS14216 rev 5 tables 81 and 86.
//!
//! The register is in the backup domain. PWR_DBPR's DBP lets writes through,
//! and "Any internal or external reset does not have any effect" on it. The LSE
//! and the LSI run on over such a reset. BDRST resets it, but for LSESYSEN,
//! which a power-on reset clears.
//!
//! The independent watchdog has the LSI run without LSION (section 11.4.16).
//!
//! LSESYSEN gives the LSE to the peripherals but the RTC and the TAMP.
//! LSESYSRDY rises two cycles of the LSE after both run.
// TODO: measure on hardware when LSESYSRDY drops. The model drops it at once
// after LSESYSEN or LSEON clears.
// TODO: ES0587 rev 6 section 2.2.1: on LQFP and UFQFPN packages, transitions on
// PC13 may disturb the LSE from a crystal. The model does not report them.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::BusCx;
use microsim_core::sim::Time;

use super::{RESERVED, refused};
use crate::Shared;
use crate::crystal::{self, Accepts};
use crate::oscillator::{Oscillator, Requester};

pub const LSEON: u32 = 1 << 0;
pub const LSERDY: u32 = 1 << 1;
pub const LSEBYP: u32 = 1 << 2;
pub const LSEDRV: u32 = 0b11 << 3;
pub const LSECSSON: u32 = 1 << 5;
const LSECSSD: u32 = 1 << 6;
pub const LSESYSEN: u32 = 1 << 7;
pub const RTCSEL: u32 = 0b11 << 8;
pub const LSESYSRDY: u32 = 1 << 11;
pub const LSEGFON: u32 = 1 << 12;
pub const RTCEN: u32 = 1 << 15;
pub const BDRST: u32 = 1 << 16;
pub const LSCOEN: u32 = 1 << 24;
pub const LSCOSEL: u32 = 1 << 25;
pub const LSION: u32 = 1 << 26;
pub const LSIRDY: u32 = 1 << 27;
pub const LSIPREDIV: u32 = 1 << 28;
/// The bits that the model keeps.
const KEPT: u32 = LSEON | LSEDRV | LSESYSEN | BDRST | LSION;
const READ_ONLY: u32 = LSERDY | LSECSSD | LSESYSRDY | LSIRDY;

/// The LSE. DS14216 rev 5 table 81 has tSU(LSE) 2 s, typical, as
/// [`crystal::LSE`] does.
const CRYSTAL: Accepts = crystal::LSE;

/// RCC_BDCR and its clocks.
#[derive(Default)]
pub struct Backup {
    /// The register, but its read-only bits.
    bdcr: u32,
    /// The LSE, from when LSEON is first set.
    lse: Option<Oscillator>,
    /// When LSION started the LSI, while it is set.
    lsi_since: Option<Time>,
    /// When LSESYSEN was last set.
    lse_sys_since: Time,
}

impl Backup {
    /// When the LSE is, or was, ready, while it runs.
    pub fn lse_ready_at(&self) -> Option<Time> {
        self.lse.as_ref().and_then(Oscillator::ready_at)
    }

    fn lse_ready(&self, now: Time) -> bool {
        self.lse.as_ref().is_some_and(|lse| lse.ready(now))
    }

    /// When LSESYSRDY is set: once the LSE has been ready with LSESYSEN set for
    /// two of its cycles.
    fn lse_sys_ready_at(&self) -> Option<Time> {
        let cycles = Time::from_ps(2 * 1_000_000_000_000 / crystal::LSE_HZ);
        let since = self.lse_ready_at().filter(|_| self.bdcr & LSESYSEN != 0);
        since.map(|at| at.max(self.lse_sys_since) + cycles)
    }

    fn is_lse_sys_ready(&self, now: Time) -> bool {
        self.lse_sys_ready_at().is_some_and(|at| now >= at)
    }

    /// The LSE as the peripherals get it, once LSESYSRDY is set.
    pub fn lse_sys(&self, now: Time) -> Option<&Oscillator> {
        self.lse.as_ref().filter(|_| self.is_lse_sys_ready(now))
    }

    /// RCC_BDCR as it reads at `now`.
    pub fn read(&self, now: Time, shared: &Shared) -> u32 {
        let flags = [
            (LSERDY, self.lse_ready(now)),
            (LSESYSRDY, self.is_lse_sys_ready(now)),
            (LSIRDY, shared.lsi.ready(now)),
        ];
        flags.iter().filter(|(_, is_set)| *is_set).fold(self.bdcr, |bdcr, (flag, _)| bdcr | flag)
    }

    /// Take a new RCC_BDCR, with DBP set. `used` tells whether peripherals have
    /// the LSE and the LSI as their kernel clocks.
    pub fn write(
        &mut self,
        value: u32,
        used: (bool, bool),
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        for (bits, what) in [
            (LSEBYP, "the LSE bypass, a clock on OSC32_IN (RCC_BDCR LSEBYP)"),
            (LSECSSON, "the clock security system on the LSE (RCC_BDCR LSECSSON)"),
            (LSEGFON, "the glitch filter of the LSE (RCC_BDCR LSEGFON)"),
            (RTCSEL | RTCEN, "the clock of the RTC and the TAMP (RCC_BDCR RTCSEL or RTCEN)"),
            (LSCOEN | LSCOSEL, "the clock output LSCO (RCC_BDCR LSCOEN or LSCOSEL)"),
            (LSIPREDIV, "the LSI divided by 128 (RCC_BDCR LSIPREDIV)"),
            (!(KEPT | READ_ONLY), RESERVED),
        ] {
            if value & bits != 0 {
                return refused(what);
            }
        }
        let now = cx.clock.time_of_edge(cx.cycle);
        let mut value = value & KEPT;
        if value & BDRST != 0 {
            if self.bdcr & LSEON != 0 || self.lse_ready(now) {
                return refused("a backup domain reset while the LSE runs or LSERDY is set");
            }
            if cx.shared::<Shared>().lsi.runs_watchdog() {
                return refused(
                    "a backup domain reset while the IWDG runs, which stops its LSI (ES0587 rev 6 \
                     section 2.13.1)",
                );
            }
            // Whatever the write has for the bits that the reset clears.
            value = value & LSESYSEN | BDRST;
        }
        let (starts, stops) = (value & !self.bdcr, self.bdcr & !value);
        // The watchdog keeps the LSI on.
        if used.1 && stops & LSION != 0 && !cx.shared::<Shared>().lsi.runs_watchdog() {
            return refused("switching off the LSI while an LPTIM runs from it");
        }
        if used.0 && stops & (LSEON | LSESYSEN) != 0 {
            return refused(
                "switching off the LSE while a peripheral with it as kernel clock is clocked in \
                 RCC",
            );
        }
        let lse_is_off = self.bdcr & LSEON == 0 && !self.lse_ready(now);
        if (value ^ self.bdcr) & LSEDRV != 0 && !lse_is_off {
            return refused("a change of RCC_BDCR's LSEDRV before LSEON and LSERDY are clear");
        }
        if starts & LSESYSEN != 0 && (value & LSEON == 0 || !self.lse_ready(now)) {
            return refused("setting RCC_BDCR's LSESYSEN before LSERDY is set");
        }
        let lsi = &cx.shared::<Shared>().lsi;
        if starts & LSEON != 0 && self.lse_ready(now)
            || starts & LSION != 0 && lsi.started().is_none() && lsi.ready(now)
        {
            // TODO: measure on hardware: whether an oscillator starts again
            // from the beginning when it is switched on before its ready flag
            // drops.
            return refused("switching the LSE or the LSI on again before its ready flag drops");
        }
        if starts & LSEON != 0 {
            let pins = cx.shared::<Shared>().lse_pins.as_ref();
            let (lse, findings) = CRYSTAL.find(pins, cx.nets, now)?;
            findings.into_iter().for_each(|finding| cx.report(finding));
            self.lse = Some(lse);
        }
        let shared = cx.shared_mut::<Shared>();
        if let (true, Some(lse)) = ((starts | stops) & LSEON != 0, &mut self.lse) {
            lse.request(Requester::Rcc, value & LSEON != 0, now);
            shared.lse = Some(lse.clone());
            shared.lse_pins_give(value & LSEON != 0);
        }
        if (starts | stops) & LSION != 0 {
            shared.lsi.request(Requester::Rcc, value & LSION != 0, now);
            self.lsi_since = shared.lsi.started().filter(|_| value & LSION != 0);
        }
        if starts & LSESYSEN != 0 {
            self.lse_sys_since = now;
        }
        self.bdcr = value;
        self.lse_publish(shared);
        Ok(())
    }

    /// Tell the LPTIMs of the LSE.
    fn lse_publish(&self, shared: &mut Shared) {
        shared.counted.lse = self.lse.clone().zip(self.lse_sys_ready_at());
    }

    /// Have the clocks run on over a reset that is no power-on reset, which
    /// put the shared state back.
    pub fn resume(&self, shared: &mut Shared) {
        shared.lse.clone_from(&self.lse);
        self.lse_publish(shared);
        shared.lse_pins_give(self.bdcr & LSEON != 0);
        if let Some(since) = self.lsi_since {
            shared.lsi.resume(Requester::Rcc, since);
        }
    }
}
