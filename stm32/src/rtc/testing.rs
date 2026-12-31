//! What the RTC's tests share, of the chips whose RTC is at 0x4000_2800 with
//! the registers of the STM32C0's: the bench, and values for the registers of
//! all.

#[cfg(feature = "armv6m")]
use microsim_arm::mcu::Standalone;
use microsim_asm::thumb_asm;
#[cfg(feature = "armv6m")]
use microsim_core::Fault;
#[cfg(feature = "armv6m")]
use microsim_core::sim::Stop;

#[cfg(feature = "armv6m")]
use super::*;

pub(super) const RTC: u32 = 0x4000_2800;
pub(crate) const RCC_APBENR1: u32 = 0x4002_103C;
/// RCC_APBENR1's RTCAPBEN. RM0490 rev 6 section 6.4.14.
pub(super) const RTCAPBEN: u32 = 1 << 10;
/// The RTC's interrupt. RM0490 rev 6 table 56.
const IRQ: u64 = 1 << 2;

/// PREDIV_A = 0 and PREDIV_S = 3: a tick of ck_apre at each RTCCLK edge, and
/// a second every four.
pub(crate) const FAST: u32 = 0x0000_0003;

/// RTC_TR for a time given in BCD.
pub(crate) fn tr(hours: u32, minutes: u32, seconds: u32) -> u32 {
    hours << 16 | minutes << 8 | seconds
}

/// RTC_DR for a date given in BCD, and a week day from 1 for Monday.
pub(crate) fn dr(year: u32, weekday: u32, month: u32, date: u32) -> u32 {
    year << 16 | weekday << 13 | month << 8 | date
}

/// Sleeps in a WFI loop.
pub(crate) const SLEEP: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        wfi
        b main
    "
);

#[cfg(feature = "armv6m")]
pub(crate) struct Bench {
    pub mcu: Standalone,
    /// The first edge of RTCCLK, and its period, in cycles.
    pub ready: u64,
    pub period: u64,
    /// The edges from the one after INIT is cleared to the one from which the
    /// calendar counts.
    pub counts_after: u64,
}

#[cfg(feature = "armv6m")]
impl Bench {
    /// Enable the RTC's bus clock, which a reset disables.
    pub fn enable(&mut self) {
        let apbenr1 = self.mcu.read(RCC_APBENR1, Size::Word).unwrap();
        self.mcu.write(RCC_APBENR1, Size::Word, apbenr1 | RTCAPBEN).unwrap();
    }

    /// Let the chip run up to `cycle`.
    pub fn at(&mut self, cycle: u64) -> &mut Self {
        let time = self.mcu.time_of_cycle(cycle);
        assert_eq!(self.mcu.advance_to(time), Ok(Stop::Deadline));
        assert_eq!(self.mcu.cycles(), cycle, "the core sleeps, so it is exactly there");
        self
    }

    pub fn read(&mut self, offset: u32) -> Result<u32, Fault> {
        self.mcu.read(RTC + offset, Size::Word)
    }

    pub fn write(&mut self, offset: u32, value: u32) -> Result<(), Fault> {
        self.mcu.write(RTC + offset, Size::Word, value)
    }

    pub fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.write(offset, value).unwrap();
        self
    }

    pub fn icsr(&mut self) -> u32 {
        self.read(reg::ICSR).unwrap()
    }

    /// RTC_TR and RTC_DR, read as firmware does: RTC_TR first.
    pub fn time(&mut self) -> (u32, u32) {
        (self.read(reg::TR).unwrap(), self.read(reg::DR).unwrap())
    }

    pub fn unlock(&mut self) -> &mut Self {
        self.set(reg::WPR, KEY1).set(reg::WPR, KEY2)
    }

    /// The cycle of RTCCLK edge `k`.
    pub fn edge(&self, k: u64) -> u64 {
        self.ready + self.period * k
    }

    /// The first RTCCLK edge after the cycle the chip is at.
    pub fn next_edge(&self) -> u64 {
        self.mcu.cycles().checked_sub(self.ready).map_or(0, |cycle| cycle / self.period + 1)
    }

    /// Unlock the registers, set INIT, and run to INITF: the second RTCCLK
    /// edge after the write.
    pub fn init_enter(&mut self) -> &mut Self {
        self.unlock().set(reg::ICSR, INIT);
        let initf = self.next_edge() + 1;
        self.at(self.edge(initf))
    }

    /// Set the calendar with RTC_PRER `prer` and RTC_CR `cr` in initialisation
    /// mode, and leave it. The edge from which the calendar counts: the
    /// fourth after INIT is cleared, or on the G0 the second.
    pub fn start(&mut self, prer: u32, cr: u32, time: u32, date: u32) -> u64 {
        self.init_enter().set(reg::PRER, prer).set(reg::CR, cr);
        self.set(reg::TR, time).set(reg::DR, date);
        let from = self.next_edge() + self.counts_after;
        self.set(reg::ICSR, 0);
        from
    }

    /// Whether the RTC requests its interrupt.
    pub fn requested(&self) -> bool {
        self.mcu.chip.io.interrupts(self.mcu.cycles()).low() & IRQ != 0
    }
}
