//! The clock recovery system (CRS) of the STM32U5: RM0456 rev 7 chapter 12.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the registers
//! are [`Regs`], and the function waits for what comes next, the counter's
//! events and the synchronisation signal's edges.
//!
//! The frequency error counter counts the HSI48 from one SYNC event to the
//! next. With AUTOTRIMEN the CRS trims the HSI48 by what it finds, and without
//! it firmware does, by TRIM in CRS_CR. RCC has the HSI48 follow at once. A
//! step is a ratio of the HSI48's frequency, by DS14216 rev 5 table 84.
//!
//! SYNCSRC selects the synchronisation signal: the pin CRS_SYNC, the LSE, once
//! LSESYSRDY in RCC_BDCR is set, or the start of a frame on the USB. A majority
//! of the last three samples, taken with the HSI48, filters it (section
//! 12.4.3). SYNCDIV divides its edges. SWSYNC is a SYNC event of its own.
//!
//! The counter is reloaded with the first cycle after a SYNC event, so that one
//! after (RELOAD + 1) cycles finds it at zero: "This value is decreased by 1,
//! to reach the expected synchronization on the zero value" (section 12.4.6).
//!
//! While the HSI48 is off, as in Stop mode and after it, the counter stands
//! still and hears no SYNC event.
// TODO: measure on hardware where the counter and the divider start as CEN is
// set. The model has them start as a SYNC event does, so that the first one
// after that is measured from CEN.
//!
//! Not modelled, and a fault:
//!
//! - SWSYNC with CEN clear or the HSI48 off
//! - accesses narrower than a word: "The peripheral registers can be accessed
//!   only by words" (section 12.7)
//! - switching off the clock of the CRS in RCC while CEN is set.

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{Level, NetId, Square, Wave};
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, PeripheralFault};

use crate::gate::{Gate, Hold};
use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription, Shared, mco};

pub mod reg {
    pub const CR: u32 = 0x00;
    pub const CFGR: u32 = 0x04;
    pub const ISR: u32 = 0x08;
    pub const ICR: u32 = 0x0C;
}

// CRS_CR, section 12.7.1.
pub const TRIM: u32 = 0x7F << 8;
pub const SWSYNC: u32 = 1 << 7;
pub const AUTOTRIMEN: u32 = 1 << 6;
pub const CEN: u32 = 1 << 5;

// CRS_CFGR, section 12.7.2.
pub const SYNCPOL: u32 = 1 << 31;
pub const SYNCSRC: u32 = 0b11 << 28;
pub const SYNCDIV: u32 = 0b111 << 24;
pub const FELIM: u32 = 0xFF << 16;
pub const RELOAD: u32 = 0xFFFF;

// CRS_ISR, section 12.7.3. The first four have their enables in CRS_CR and
// their clears in CRS_ICR at the same places.
pub const SYNCOKF: u32 = 1 << 0;
pub const SYNCWARNF: u32 = 1 << 1;
pub const ERRF: u32 = 1 << 2;
pub const ESYNCF: u32 = 1 << 3;
pub const SYNCERR: u32 = 1 << 8;
pub const SYNCMISS: u32 = 1 << 9;
pub const TRIMOVF: u32 = 1 << 10;
pub const FEDIR: u32 = 1 << 15;

const FLAGS: u32 = SYNCOKF | SYNCWARNF | ERRF | ESYNCF;
const ERRORS: u32 = SYNCERR | SYNCMISS | TRIMOVF;

const CR_RESET: u32 = 0x0000_4000;
const CFGR_RESET: u32 = 0x2022_BB7F;

/// The signal that is high at the start of each frame on the USB.
pub const SOF: &str = "USB_SOF";

const RESERVED: &str = "a reserved bit or value of a CRS register";

/// The registers of the CRS, with the reset values of section 12.7.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR", offset: reg::CR, reset: Some(CR_RESET) },
    ModelledRegister { name: "CFGR", offset: reg::CFGR, reset: Some(CFGR_RESET) },
    ModelledRegister { name: "ISR", offset: reg::ISR, reset: Some(0) },
    ModelledRegister { name: "ICR", offset: reg::ICR, reset: Some(0) },
];

/// Add the CRS.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let &[irq] = description.interrupts.as_slice() else { panic!("the CRS has one interrupt") };
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        irq,
        hsi48: cx.signal(mco::HSI48),
        // Table 122.
        sources: ["CRS_SYNC", mco::LSE, SOF].map(|signal| cx.signal(signal)),
        cr: CR_RESET,
        cfgr: CFGR_RESET,
        isr: 0,
        until: Time::ZERO,
        elapsed: 0,
        divided: 0,
        filter: Filter::default(),
        is_unclear: false,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

/// Wait for what comes next, and take it.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        cx.access(Regs::settle);
        let next = cx.access(Regs::next);
        let (hsi48, source) = cx.regs(|regs| (regs.hsi48, regs.source()));
        let changes = [cx.written(), cx.clock_changed(), cx.wave_changed(hsi48)];
        let source = cx.wave_changed(source);
        first(changes.into_iter().chain([source]).chain(next.map(|next| cx.until(next)))).await;
    }
}

/// The filter of the synchronisation signal: "2 out of 3 majority votes"
/// (section 12.4.3).
#[derive(Clone, Copy, Debug, Default)]
struct Filter {
    /// The last two samples, the older one first: whether the signal was at its
    /// active level.
    samples: [bool; 2],
    is_active: bool,
}

impl Filter {
    /// How many samples of the level `is_active` it takes to change what the
    /// filter gives, if they do.
    fn samples_to(self, is_active: bool) -> Option<u64> {
        let after_one = self.samples.contains(&is_active);
        (self.is_active != is_active).then_some(if after_one { 1 } else { 2 })
    }

    /// Take `count` samples of the level `is_active`.
    fn sample(&mut self, is_active: bool, count: u64) {
        if self.samples_to(is_active).is_some_and(|needed| count >= needed) {
            self.is_active = is_active;
        }
        match count {
            0 => {}
            1 => self.samples = [self.samples[1], is_active],
            _ => self.samples = [is_active; 2],
        }
    }

    /// The signal has been at the level `is_active` for a while.
    fn steady(is_active: bool) -> Filter {
        Filter { samples: [is_active; 2], is_active }
    }
}

#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    irq: u32,
    /// The net of the HSI48.
    hsi48: NetId,
    /// Those of the synchronisation signals, by SYNCSRC.
    sources: [NetId; 3],
    cr: u32,
    cfgr: u32,
    /// CRS_ISR, but for ERRF.
    isr: u32,
    /// Up to when the counter and the filter are followed.
    until: Time,
    /// The cycles of the HSI48 since the last SYNC event, up to where the
    /// counter stops.
    elapsed: u64,
    /// The edges of the synchronisation signal since the divider's last.
    divided: u64,
    filter: Filter,
    /// The signal is at no clear level, which has been reported.
    is_unclear: bool,
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

/// The time of the `n`-th rising edge of `clock` after `time`.
fn rise(clock: Square, time: Time, n: u64) -> Option<Time> {
    clock.rises().nth_after(time, n)
}

impl Regs {
    /// The net of the synchronisation signal.
    fn source(&self) -> NetId {
        self.sources[(self.cfgr & SYNCSRC) as usize >> SYNCSRC.trailing_zeros()]
    }

    fn reload(&self) -> u64 {
        u64::from(self.cfgr & RELOAD)
    }

    fn felim(&self) -> u64 {
        u64::from((self.cfgr & FELIM) >> FELIM.trailing_zeros())
    }

    /// How many edges the divider passes one of.
    fn divider(&self) -> u64 {
        1 << ((self.cfgr & SYNCDIV) >> SYNCDIV.trailing_zeros())
    }

    /// The level of the signal at which a SYNC event starts.
    fn active(&self) -> Level {
        if self.cfgr & SYNCPOL == 0 { Level::High } else { Level::Low }
    }

    /// The cycles since a SYNC event at which the counter is at zero, and at
    /// which it stops at the OUTRANGE limit.
    fn events(&self) -> [(u64, u32); 2] {
        let expected = self.reload() + 1;
        [(expected, ESYNCF), (expected + 128 * self.felim(), SYNCMISS)]
    }

    /// Count `cycles` of the HSI48.
    fn count(&mut self, cycles: u64) {
        let [_, (stops, _)] = self.events();
        let elapsed = (self.elapsed + cycles).min(stops);
        for (at, flag) in self.events() {
            if self.elapsed < at && at <= elapsed {
                self.isr |= flag;
            }
        }
        self.elapsed = elapsed;
    }

    /// A SYNC event: sections 12.4.4 and 12.4.5.
    fn sync(&mut self, cx: &mut BusCx) {
        let [(expected, _), (stops, _)] = self.events();
        let is_down = self.elapsed < expected;
        let error = expected.abs_diff(self.elapsed.max(1));
        let felim = self.felim();
        self.isr &= FLAGS | ERRORS;
        self.isr |= (error as u32) << 16 | if is_down { FEDIR } else { 0 };
        let steps = match error {
            // SYNCMISS is set already.
            _ if self.elapsed == stops => 0,
            _ if error < felim => 0,
            _ if error < 3 * felim => 1,
            _ if error < 128 * felim => 2,
            _ => 0,
        };
        self.isr |= match error {
            _ if self.elapsed == stops => 0,
            _ if error < 3 * felim => SYNCOKF,
            _ if error < 128 * felim => SYNCWARNF,
            _ => SYNCERR,
        };
        if self.cr & AUTOTRIMEN != 0 && steps != 0 {
            let trim = (self.cr & TRIM) >> TRIM.trailing_zeros();
            let limit = TRIM >> TRIM.trailing_zeros();
            let wanted = if is_down { trim + steps } else { trim.saturating_sub(steps) };
            if wanted > limit || !is_down && trim < steps {
                self.isr |= TRIMOVF;
            }
            self.trim_set(wanted.min(limit) << TRIM.trailing_zeros(), cx);
        }
        self.elapsed = 0;
    }

    /// Take `trim` as TRIM of CRS_CR, and have RCC trim the HSI48.
    fn trim_set(&mut self, trim: u32, cx: &mut BusCx) {
        self.cr = self.cr & !TRIM | trim;
        cx.shared_mut::<Shared>().u5.hsi48_trim = trim >> TRIM.trailing_zeros();
    }

    /// The time after `until` at which the synchronisation signal, which is
    /// `wave`, has the divider pass an edge.
    fn sync_next(&self, hsi48: Square, wave: Wave) -> Option<Time> {
        let left = self.divider() - self.divided;
        if let Wave::Steady(level) = wave {
            let is_active = level.bit()? == (self.active() == Level::High);
            let samples = self.filter.samples_to(is_active).filter(|_| is_active && left == 1)?;
            return rise(hsi48, self.until, samples);
        }
        wave.edges_to(self.active())?.nth_after(self.until, left)
    }

    /// Follow the counter and the filter up to `to`, while the HSI48 is `hsi48`
    /// and the synchronisation signal is `wave`.
    fn follow(&mut self, hsi48: Square, wave: Wave, to: Time, cx: &mut BusCx) {
        while self.until < to {
            let sync = self.sync_next(hsi48, wave).filter(|&sync| sync <= to);
            let end = sync.unwrap_or(to);
            let cycles = hsi48.rises().between(self.until, end);
            self.count(cycles);
            match wave {
                Wave::Steady(level) => {
                    if let Some(level) = level.bit() {
                        let is_active = level == (self.active() == Level::High);
                        let was_active = self.filter.is_active;
                        self.filter.sample(is_active, cycles);
                        self.divided += u64::from(self.filter.is_active && !was_active);
                    }
                }
                // The LSE, which is far slower than the filter. A pin gives
                // levels.
                Wave::Clock { .. } => {
                    let edges = wave.edges_to(self.active());
                    self.divided += edges.map_or(0, |edges| edges.between(self.until, end));
                    self.filter = Filter::steady(wave.at(end) == self.active());
                }
            }
            self.until = end;
            if sync.is_some() {
                self.divided = 0;
                self.sync(cx);
            }
        }
    }

    /// Bring the counter up to now.
    fn settle(&mut self, cx: &mut BusCx) {
        let now = cx.time();
        while self.cr & CEN != 0 && self.until < now {
            let (during, hsi48) = cx.nets.wave_at(self.hsi48, self.until);
            let (source_during, wave) = cx.nets.wave_at(self.source(), self.until);
            let to = now.min(during.end).min(source_during.end);
            if let Some(hsi48) = hsi48.clock() {
                self.source_check(wave, cx);
                self.follow(hsi48, wave, to, cx);
            }
            self.until = to;
        }
        self.until = now;
    }

    /// Report a pin CRS_SYNC at no clear level.
    fn source_check(&mut self, wave: Wave, cx: &mut BusCx) {
        const BY: &str = "CRS_SYNC";
        let level = wave.at(self.until);
        let is_unclear = self.source() == self.sources[0] && level.bit().is_none();
        if is_unclear && !self.is_unclear {
            let finding = Finding::unclear_input(level, self.source(), self.until, BY);
            finding.into_iter().for_each(|finding| cx.report(finding));
        }
        self.is_unclear = is_unclear;
    }

    /// The cycle at which the counter or the filter next does something, as
    /// things are.
    fn next(&mut self, cx: &mut BusCx) -> Option<u64> {
        let hsi48 = cx.nets.wave(self.hsi48).clock().filter(|_| self.cr & CEN != 0)?;
        let wave = cx.nets.wave(self.source());
        let events = self.events().into_iter().filter_map(|(at, _)| at.checked_sub(self.elapsed));
        let event = events.filter(|&left| left > 0).min();
        let event = event.and_then(|left| rise(hsi48, self.until, left));
        let next = event.into_iter().chain(self.sync_next(hsi48, wave)).min();
        next.map(|next| cx.clock.edge_at_or_after(next))
    }

    fn cr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !(TRIM | SWSYNC | AUTOTRIMEN | CEN | FLAGS) != 0 {
            return refused(RESERVED);
        }
        if value & SWSYNC != 0 {
            if value & CEN == 0 {
                return refused("a SYNC event by SWSYNC of CRS_CR with CEN clear");
            }
            if cx.nets.wave(self.hsi48).clock().is_none_or(|hsi48| hsi48.from() > cx.time()) {
                return refused("a SYNC event by SWSYNC of CRS_CR with the HSI48 off");
            }
        }
        let old = self.cr;
        self.cr = value & !(SWSYNC | TRIM) | old & TRIM;
        // Section 12.7.1: "If this bit is set, the TRIM bits are read-only."
        if old & AUTOTRIMEN == 0 && value & TRIM != old & TRIM {
            self.trim_set(value & TRIM, cx);
        }
        if (old ^ value) & CEN != 0 {
            let counts = value & CEN != 0;
            let hold = Hold::Unstoppable("stopping the clock of the CRS while CEN is set");
            let hold = if counts { hold } else { Hold::Idle };
            cx.shared_mut::<Shared>().gates.hold_set(self.gate, hold);
            let is_active = cx.nets.wave(self.source()).at(cx.time()) == self.active();
            (self.elapsed, self.divided, self.is_unclear) = (0, 0, false);
            self.filter = Filter::steady(is_active);
        }
        if value & SWSYNC != 0 {
            self.sync(cx);
        }
        Ok(())
    }

    fn cfgr_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        // Section 12.7.1: with CEN set "the CRS_CFGR register is
        // write-protected and cannot be modified".
        if self.cr & CEN != 0 {
            return Ok(());
        }
        let is_reserved = value & SYNCSRC == SYNCSRC;
        if is_reserved || value & !(SYNCPOL | SYNCSRC | SYNCDIV | FELIM | RELOAD) != 0 {
            return refused(RESERVED);
        }
        self.cfgr = value;
        Ok(())
    }

    /// CRS_ISR.
    fn status(&self) -> u32 {
        self.isr | if self.isr & ERRORS == 0 { 0 } else { ERRF }
    }
}

fn size_check(size: Size) -> Result<(), PeripheralFault> {
    match size {
        Size::Word => Ok(()),
        _ => refused("an access to a register of the CRS that is not of a word"),
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        size_check(size)?;
        self.settle(cx);
        Ok(match addr - self.base {
            reg::CR => self.cr,
            reg::CFGR => self.cfgr,
            reg::ISR => self.status(),
            reg::ICR => 0,
            offset => return Err(self.names.no_model(offset)),
        })
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        size_check(size)?;
        self.settle(cx);
        match addr - self.base {
            reg::CR => self.cr_write(value, cx)?,
            reg::CFGR => self.cfgr_write(value)?,
            // Read-only.
            reg::ISR => {}
            reg::ICR if value & !FLAGS != 0 => return refused(RESERVED),
            reg::ICR => {
                let errors = if value & ERRF == 0 { 0 } else { ERRORS };
                self.isr &= !(value | errors);
            }
            offset => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }
}

impl Registers for Regs {
    fn interrupts(&self, _: u64) -> u64 {
        if self.status() & self.cr & FLAGS != 0 { 1 << self.irq } else { 0 }
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.clone_from(initial);
        let shared = cx.shared_mut::<Shared>();
        shared.u5.hsi48_trim = HSI48_TRIM_RESET;
        shared.gates.hold_set(self.gate, Hold::Idle);
        Ok(())
    }
}

/// TRIM of CRS_CR after reset, with which the HSI48 has the frequency of its
/// factory calibration.
pub const HSI48_TRIM_RESET: u32 = 64;

#[cfg(test)]
mod tests;
