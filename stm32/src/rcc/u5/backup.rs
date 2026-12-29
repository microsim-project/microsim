//! RCC_BDCR of the STM32U5, with the low-speed clocks LSE and LSI: RM0456 rev 7
//! sections 11.4.7, 11.4.8 and 11.8.49, and DS14216 rev 5 tables 81 and 86.
//!
//! The register is in the backup domain. PWR_DBPR's DBP lets writes through,
//! and "Any internal or external reset does not have any effect" on it. The LSE
//! and the LSI run on over such a reset. BDRST resets it, but for LSESYSEN,
//! LSCOEN and LSCOSEL, which a power-on reset clears.
//!
//! The independent watchdog has the LSI run without LSION (section 11.4.16),
//! and so does the RTC with the LSI as its clock: LSIRDY "is set when the LSI
//! is used by IWDG or RTC, even if LSION = 0".
//!
//! RTCSEL gives the RTC and the TAMP the LSE or the LSI as RTCCLK, and RTCEN
//! switches it on. Once set, RTCSEL only changes with a backup domain reset.
//! The RTC tells whether it needs RTCCLK's edges, and a change of RTCCLK then
//! is a fault, as its model cannot follow one.
//!
//! With LSEBYP, the LSE is the clock on OSC32_IN: see [`crate::bypass`]. It
//! goes on over a reset too, and a change of the clock while LSEON is set is a
//! fault. LSEGFON has no effect, as no clock of the model has glitches.
//!
//! LSIPREDIV divides the LSI by 128 for all that it clocks. LSIRDY goes by the
//! cycles before the divider.
//!
//! LSESYSEN gives the LSE to the peripherals but the RTC and the TAMP.
//! LSESYSRDY rises two cycles of the LSE after both run.
// TODO: measure on hardware when LSESYSRDY drops. The model drops it at once
// after LSESYSEN or LSEON clears.
// TODO: measure on hardware when LSERDY rises with LSEBYP set, and whether
// LSIRDY drops after three cycles of the LSI before or after LSIPREDIV's
// divider. The model has LSERDY rise with the first rising edge.
// TODO: ES0587 rev 6 section 2.2.1: on LQFP and UFQFPN packages, transitions on
// PC13 may disturb the LSE from a crystal. The model does not report them.

use std::ops::RangeInclusive;
use std::task::Waker;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::BusCx;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical};

use super::{RESERVED, refused};
use crate::bypass::{self, Bypass};
use crate::crystal::{self, Accepts};
use crate::oscillator::{Oscillator, Requester};
use crate::rcc::lsco::lsco_pin_give;
use crate::rcc::{RTC_DOMAIN_RESET, RtcClock, RtcDomain};
use crate::{Context, Shared};

pub const LSEON: u32 = 1 << 0;
pub const LSERDY: u32 = 1 << 1;
pub const LSEBYP: u32 = 1 << 2;
pub const LSEDRV: u32 = 0b11 << 3;
pub const LSECSSON: u32 = 1 << 5;
const LSECSSD: u32 = 1 << 6;
pub const LSESYSEN: u32 = 1 << 7;
pub const RTCSEL: u32 = 0b11 << 8;
pub const RTCSEL_LSE: u32 = 0b01 << 8;
pub const RTCSEL_LSI: u32 = 0b10 << 8;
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
const KEPT: u32 = LSEON
    | LSEBYP
    | LSEDRV
    | LSESYSEN
    | RTCSEL
    | LSEGFON
    | RTCEN
    | BDRST
    | LSCOEN
    | LSCOSEL
    | LSION
    | LSIPREDIV;
const READ_ONLY: u32 = LSERDY | LSECSSD | LSESYSRDY | LSIRDY;

/// The LSE. DS14216 rev 5 table 81 has tSU(LSE) 2 s, typical, as
/// [`crystal::LSE`] does.
const CRYSTAL: Accepts = crystal::LSE;

/// fLSE_ext: DS14216 rev 5 table 79.
const BYPASS_HZ: RangeInclusive<u64> = 5_000..=40_000;

/// RCC's wait for a change of the clock on OSC32_IN.
const BYPASS_WAIT: u64 = 5;

/// RCC_BDCR and its clocks.
#[derive(Default)]
pub struct Backup {
    /// The register, but its read-only bits.
    pub(super) bdcr: u32,
    /// The LSE, from when LSEON is first set.
    lse: Option<Oscillator>,
    /// The clock on OSC32_IN that the LSE runs from, if it is bypassed.
    bypass: Option<Bypass>,
    /// When LSION started the LSI, while it is set.
    lsi_since: Option<Time>,
    /// When LSESYSEN was last set.
    lse_sys_since: Time,
    /// When the LSI started, while it is RTCCLK.
    rtc_lsi_since: Option<Time>,
    /// When RTCEN was last set.
    rtc_enabled_at: Time,
    /// When the backup domain was last reset.
    reset_at: Time,
    /// The driver of [`RTC_DOMAIN_RESET`], and whether it is high.
    reset: Option<(DriverId, bool)>,
}

/// RTCCLK, as RTCSEL and RTCEN in `bdcr` give it.
fn rtc_clock(bdcr: u32) -> Option<RtcClock> {
    match bdcr & RTCSEL {
        _ if bdcr & RTCEN == 0 => None,
        RTCSEL_LSE => Some(RtcClock::Lse),
        RTCSEL_LSI => Some(RtcClock::Lsi),
        _ => None,
    }
}

/// Refuse a value of RCC_BDCR that the model does not have.
fn unmodelled_check(value: u32) -> Result<(), PeripheralFault> {
    for (bits, what) in [
        (LSECSSON, "the clock security system on the LSE (RCC_BDCR LSECSSON)"),
        (!(KEPT | READ_ONLY), RESERVED),
    ] {
        if value & bits != 0 {
            return refused(what);
        }
    }
    Ok(())
}

impl Backup {
    /// The register with the signal of its domain's reset.
    pub fn new(cx: &mut Context) -> Self {
        let net = cx.signal(RTC_DOMAIN_RESET);
        let driver = cx.sim.driver_add(net, Electrical::PLACEHOLDER);
        Backup { reset: Some((driver, false)), ..Backup::default() }
    }

    /// Reset the register at power-on, and the backup domain with it.
    pub fn power_on(&mut self, now: Time) {
        *self = Backup { reset: self.reset, reset_at: now, ..Backup::default() };
    }

    /// The RTC domain as the register sets it.
    fn rtc_domain(&self) -> RtcDomain {
        RtcDomain {
            source: rtc_clock(self.bdcr | RTCEN),
            enabled: self.bdcr & RTCEN != 0,
            enabled_at: self.rtc_enabled_at,
            held: self.bdcr & BDRST != 0,
            reset_at: self.reset_at,
        }
    }

    /// Whether RCC_BDCR has the LSI on, by LSION or as RTCCLK.
    pub fn has_lsi_on(&self) -> bool {
        self.lsi_since.is_some() || self.rtc_lsi_since.is_some()
    }

    /// When the LSE is, or was, ready, while it runs.
    pub fn lse_ready_at(&self) -> Option<Time> {
        self.lse.as_ref().and_then(Oscillator::ready_at)
    }

    pub fn lse_ready(&self, now: Time) -> bool {
        self.lse.as_ref().is_some_and(|lse| lse.ready(now))
    }

    /// When LSESYSRDY is set: once the LSE has been ready with LSESYSEN set for
    /// two of its cycles.
    fn lse_sys_ready_at(&self) -> Option<Time> {
        let lse = self.lse.as_ref().filter(|_| self.bdcr & LSESYSEN != 0)?;
        let cycles = Time::from_ps(2 * 1_000_000_000_000 / lse.hz());
        Some(lse.ready_at()?.max(self.lse_sys_since) + cycles)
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
        unmodelled_check(value)?;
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
            value = value & (LSESYSEN | LSCOEN | LSCOSEL) | BDRST;
        } else {
            self.rtc_check(value, cx.shared::<Shared>())?;
            self.settings_check(value, now, cx.shared::<Shared>())?;
        }
        let (starts, stops) = (value & !self.bdcr, self.bdcr & !value);
        let on_lsi = rtc_clock(value) == Some(RtcClock::Lsi);
        // The RTC and the watchdog keep the LSI on.
        let lsi_runs = value & LSION != 0 || on_lsi || cx.shared::<Shared>().lsi.runs_watchdog();
        if used.1 && !lsi_runs {
            return refused("switching off the LSI while an LPTIM runs from it or MCO carries it");
        }
        if used.0 && stops & (LSEON | LSESYSEN) != 0 {
            return refused(
                "switching off the LSE while a peripheral with it as kernel clock is clocked in \
                 RCC, or MCO carries it",
            );
        }
        // An LSE that is ready stays so, but for a write that switches it off.
        let has_lse = stops & (LSEON | LSESYSEN) == 0 && self.is_lse_sys_ready(now);
        let has_clock = if value & LSCOSEL == 0 { lsi_runs } else { has_lse };
        if value & LSCOEN != 0 && !has_clock {
            return refused(
                "the clock output LSCO (RCC_BDCR LSCOEN) of the LSI while it is off, or of the \
                 LSE without LSESYSRDY",
            );
        }
        if value & LSCOEN != 0 && cx.shared::<Shared>().lsco.is_none() {
            return refused("the clock output LSCO (RCC_BDCR LSCOEN) on a part without its pin");
        }
        if starts & LSESYSEN != 0 && (value & LSEON == 0 || !self.lse_ready(now)) {
            return refused("setting RCC_BDCR's LSESYSEN before LSERDY is set");
        }
        let lsi = &cx.shared::<Shared>().lsi;
        if starts & LSEON != 0 && self.lse_ready(now)
            || lsi_runs && lsi.started().is_none() && lsi.ready(now)
        {
            // TODO: measure on hardware: whether an oscillator starts again
            // from the beginning when it is switched on before its ready flag
            // drops.
            return refused("switching the LSE or the LSI on again before its ready flag drops");
        }
        if starts & LSEON != 0 {
            self.lse_find(value, now, cx)?;
        }
        let shared = cx.shared_mut::<Shared>();
        if let (true, Some(lse)) = ((starts | stops) & LSEON != 0, &mut self.lse) {
            lse.request(Requester::Rcc, value & LSEON != 0, now);
            shared.lse = Some(lse.clone());
            self.lse_pins_give(value & LSEON != 0, shared);
        }
        if (starts | stops) & LSION != 0 {
            shared.lsi.request(Requester::Rcc, value & LSION != 0, now);
            self.lsi_since = shared.lsi.started().filter(|_| value & LSION != 0);
        }
        if starts & LSESYSEN != 0 {
            self.lse_sys_since = now;
        }
        self.bdcr = value;
        shared.lsi.divider_set(self.lsi_divider());
        self.lse_publish(shared);
        if (starts | stops) & LSCOEN != 0 {
            lsco_pin_give(value & LSCOEN != 0, cx);
        }
        self.rtc_publish(starts, now, cx);
        Ok(())
    }

    /// Refuse a change by `value` of a setting of an oscillator that runs or is
    /// ready at `now`.
    fn settings_check(
        &self,
        value: u32,
        now: Time,
        shared: &Shared,
    ) -> Result<(), PeripheralFault> {
        let changed = value ^ self.bdcr;
        let lse_is_off = self.bdcr & LSEON == 0 && !self.lse_ready(now);
        if changed & (LSEBYP | LSEDRV | LSEGFON) != 0 && !lse_is_off {
            return refused(
                "a change of RCC_BDCR's LSEBYP, LSEDRV or LSEGFON before LSEON and LSERDY are \
                 clear",
            );
        }
        let lsi_is_off = shared.lsi.started().is_none() && !shared.lsi.ready(now);
        if changed & LSIPREDIV != 0 && !lsi_is_off {
            return refused("a change of RCC_BDCR's LSIPREDIV before the LSI and LSIRDY are off");
        }
        Ok(())
    }

    /// What LSIPREDIV divides the LSI by.
    fn lsi_divider(&self) -> u64 {
        if self.bdcr & LSIPREDIV != 0 { 128 } else { 1 }
    }

    /// Take what the LSE runs from, for a `value` of RCC_BDCR that switches it
    /// on at `now`.
    fn lse_find(&mut self, value: u32, now: Time, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let shared = cx.shared::<Shared>();
        if value & LSEBYP != 0 {
            let pin = shared.lse_input.as_ref();
            let (clock, lse, finding) =
                bypass::lse_find(pin, &shared.inputs, cx.nets, (&BYPASS_HZ, 1), now)?;
            finding.into_iter().for_each(|finding| cx.report(finding));
            (self.lse, self.bypass) = (Some(lse), Some(clock));
        } else {
            let (lse, findings) = CRYSTAL.find(shared.lse_pins.as_ref(), cx.nets, now)?;
            findings.into_iter().for_each(|finding| cx.report(finding));
            (self.lse, self.bypass) = (Some(lse), None);
        }
        Ok(())
    }

    /// Give the LSE its pins, or only OSC32_IN while it is bypassed, or give
    /// them back to the port.
    fn lse_pins_give(&self, to_oscillator: bool, shared: &mut Shared) {
        match self.bypass {
            Some(_) => shared.lse_input_give(to_oscillator),
            None => shared.lse_pins_give(to_oscillator),
        }
    }

    /// The clock on OSC32_IN, while the LSE runs from it.
    fn running_bypass(&self) -> Option<Bypass> {
        self.bypass.filter(|_| self.bdcr & LSEON != 0)
    }

    /// Have the chip poll RCC when the clock on OSC32_IN changes, while the LSE
    /// runs from it.
    pub fn bypass_watch(&self, waker: Option<&Waker>, cx: &mut BusCx) {
        if let (Some(bypass), Some(waker)) = (self.running_bypass(), waker) {
            bypass.watch(BYPASS_WAIT, waker, cx);
        }
    }

    /// Refuse a change of the clock on OSC32_IN while the LSE runs from it.
    pub fn bypass_check(&self, cx: &BusCx) -> Result<(), PeripheralFault> {
        self.running_bypass().map_or(Ok(()), |bypass| bypass.check(cx.nets))
    }

    /// Tell the peripherals of the backup domain of RTCCLK and of its reset,
    /// after a write that set `starts` at `now`, and ask for the LSI while it
    /// is RTCCLK.
    fn rtc_publish(&mut self, starts: u32, now: Time, cx: &mut BusCx) {
        if starts & RTCEN != 0 {
            self.rtc_enabled_at = now;
        }
        if starts & BDRST != 0 {
            self.reset_at = now;
        }
        let shared = cx.shared_mut::<Shared>();
        let on_lsi = rtc_clock(self.bdcr) == Some(RtcClock::Lsi);
        shared.lsi.request(Requester::Rtc, on_lsi, now);
        self.rtc_lsi_since = shared.lsi.started().filter(|_| on_lsi);
        shared.rtc = self.rtc_domain();
        // The signal wakes them to see the reset.
        if let (true, Some((driver, high))) = (starts & BDRST != 0, &mut self.reset) {
            *high = !*high;
            cx.drive(*driver, if *high { Drive::High } else { Drive::Low });
        }
    }

    /// Refuse a `value` whose RTCCLK the model does not have, or that changes
    /// RTCCLK where the manual or the RTC's model rules it out.
    fn rtc_check(&self, value: u32, shared: &Shared) -> Result<(), PeripheralFault> {
        let selected = self.bdcr & RTCSEL;
        if selected != 0 && value & RTCSEL != selected {
            return refused(
                "a change of RCC_BDCR's RTCSEL once set, which only a backup domain reset allows",
            );
        }
        if value & RTCSEL == RTCSEL {
            return refused("HSE / 32 as the clock of the RTC and the TAMP (RCC_BDCR RTCSEL)");
        }
        let clock = rtc_clock(value);
        let changes = clock != rtc_clock(self.bdcr)
            || clock == Some(RtcClock::Lse) && (value ^ self.bdcr) & LSEON != 0;
        if (shared.rtc_needs_clock || shared.tamp_needs_clock) && changes {
            return refused("a change of RTCCLK in RCC_BDCR while the RTC or the TAMP counts it");
        }
        Ok(())
    }

    /// Tell the LPTIMs of the LSE.
    fn lse_publish(&self, shared: &mut Shared) {
        shared.counted.lse = self.lse.clone().zip(self.lse_sys_ready_at());
    }

    /// Have the clocks run on over a reset that is no power-on reset, which
    /// put the shared state back.
    pub fn resume(&self, shared: &mut Shared) {
        shared.rtc = self.rtc_domain();
        shared.lse.clone_from(&self.lse);
        self.lse_publish(shared);
        self.lse_pins_give(self.bdcr & LSEON != 0, shared);
        shared.lsi.divider_set(self.lsi_divider());
        if let Some(since) = self.lsi_since {
            shared.lsi.resume(Requester::Rcc, since);
        }
        if let Some(since) = self.rtc_lsi_since {
            shared.lsi.resume(Requester::Rtc, since);
        }
    }
}
