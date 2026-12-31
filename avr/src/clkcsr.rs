//! CLKCSR and CLKSELR, the dynamic clock switch of the ATtiny87 and ATtiny167:
//! DS40002167A sections 4.3 and 4.5.
//!
//! CLKSELR names a clock source and its start-up time, as the fuses do from a
//! reset on. A write to CLKCSR then commands what to do with it, within four
//! cycles of one that sets only CLKCCE: enable or disable the source, count its
//! cycles until CLKRDY tells that it runs, have the system clock come from it,
//! or put the system clock's source in CLKSELR.
//!
//! The [`System`](crate::system::System) model holds it. A crystal or a clock on
//! XTAL1 has to be on the board as a command enables it, and has its pins from
//! then until one disables it. The clock output and the watchdog's automatic
//! reload fault.
//!
//! Of the errata, DS80000850A:
//!
//! - The command to disable a source goes on (section 2.2.2). It disables each
//!   source that CLKSELR names, until a write of 0x80 to CLKCSR.
//! - CLKSELR sets the gain of a crystal oscillator that runs (section 2.2.1),
//!   not only as it is enabled. The errata sheet has the firmware put it back
//!   "as soon as possible", and does not say what the oscillator does until
//!   then. The model has it run on, and a gain for crystals of another
//!   frequency is a finding while the oscillator is the system clock. That is
//!   so also for firmware with the workaround, as each command to another
//!   source needs CLKSELR.
//! - The command to recover the source returns CSEL3 alone for that oscillator
//!   (section 2.2.1).
//!
//! The change of the system clock takes effect at the edge after the command.
//! The section has the firmware wait for it, and does not say for how long.
// TODO: measure on hardware how long the change of the clock takes.

use microsim_core::peripheral::BusCx;
use microsim_core::sim::net::Square;
use microsim_core::sim::{Rate, Time};
use microsim_core::{Finding, FindingKind, PeripheralFault};

use crate::clock_switch::{Fused, start_time};
use crate::fuses::{self, Source, StartUp};
use crate::layout::ModelledRegister;
use crate::xtal1::OnXtal1;

pub(crate) const CLKCSR: u16 = 0x62;
pub(crate) const CLKSELR: u16 = 0x63;

/// The registers. CLKSELR starts as the fuses select.
pub(crate) const REGISTERS: [ModelledRegister; 2] = [
    ModelledRegister { name: "CLKCSR", bytes: &[CLKCSR], reset: Some(0) },
    ModelledRegister { name: "CLKSELR", bytes: &[CLKSELR], reset: None },
];

// CLKCSR
const CLKCCE: u8 = 1 << 7;
const CLKRDY: u8 = 1 << 4;
const CLKC: u8 = 0b1111;
/// Cycles for which CLKCCE stays set after it is written.
const CLKCCE_CYCLES: u64 = 4;

// The commands, table 4-11. The others do nothing.
const DISABLE: u8 = 0b0001;
const ENABLE: u8 = 0b0010;
const REQUEST: u8 = 0b0011;
const SWITCH: u8 = 0b0100;
const RECOVER: u8 = 0b0101;
const RELOAD: u8 = 0b0110;
const CKOUT: u8 = 0b0111;

// CLKSELR
const COUT: u8 = 1 << 6;
const CSUT: u8 = 0b11 << 4;
const CSEL: u8 = 0b1111;
/// CSEL3, which the ranges of the crystal oscillator have set.
const CSEL3: u8 = 1 << 3;
/// CSEL2 to CSEL0, the gain of the crystal oscillator.
const GAIN: u8 = 0b111;

/// A clock source that is on.
#[derive(Clone, Copy, Debug)]
struct On {
    /// From when it runs.
    from: Time,
    /// CSUT as it was enabled, or SUT.
    sut: u8,
    /// The source, if it is on XTAL1.
    on_xtal1: Option<OnXtal1>,
}

/// The dynamic clock switch.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Clkcsr {
    fused: Fused,
    /// The frequency of the watchdog oscillator.
    watchdog: Rate,
    /// The frequency of the RC oscillator, as OSCCAL trims it.
    rc: Rate,
    clkselr: u8,
    /// CLKC as last written.
    command: u8,
    /// While CLKCCE is set: the last cycle for a command.
    open_until: Option<u64>,
    /// CSEL of the system clock.
    selected: u8,
    /// The sources that are on, by CSEL.
    enabled: [Option<On>; 16],
    /// When the last count of a source's cycles ends, if it does.
    ready: Option<Time>,
}

impl Clkcsr {
    /// The registers after a reset, with the clock the fuses select.
    pub fn new(fused: Fused, watchdog: Rate) -> Self {
        let mut enabled = [None; 16];
        enabled[usize::from(fused.cksel)] =
            Some(On { from: Time::ZERO, sut: fused.sut, on_xtal1: OnXtal1::of_fuses(&fused) });
        Clkcsr {
            fused,
            watchdog,
            rc: fused.rc,
            clkselr: fused.sut << 4 | fused.cksel,
            command: 0,
            open_until: None,
            selected: fused.cksel,
            enabled,
            ready: None,
        }
    }

    /// The registers as after a reset, with what `fused` selects.
    pub fn with_fused(self, fused: Fused) -> Self {
        Clkcsr::new(fused, self.watchdog)
    }

    pub fn fused(&self) -> Fused {
        self.fused
    }

    fn source_of(&self, csel: u8) -> Source {
        self.fused.clocks.sources[usize::from(csel)]
    }

    /// Whether the system clock comes from the RC oscillator.
    pub fn selects_rc(&self) -> bool {
        self.source_of(self.selected) == Source::Rc
    }

    /// The frequency of the oscillator on the chip that `csel` selects, if it
    /// is one.
    fn oscillator(&self, csel: u8) -> Option<Rate> {
        match self.source_of(csel) {
            Source::Rc => Some(self.rc),
            Source::Rc128k => Some(self.watchdog),
            _ => None,
        }
    }

    /// The frequency of the system clock's source.
    pub fn source(&self) -> Rate {
        self.rate(self.selected).expect("the system clock's source is on")
    }

    /// The frequency of the source of `csel`, if it is on the chip or on.
    fn rate(&self, csel: u8) -> Option<Rate> {
        self.oscillator(csel).or_else(|| self.on_xtal1(csel).map(|source| source.rate))
    }

    /// The source of `csel`, if it is on XTAL1 and on.
    fn on_xtal1(&self, csel: u8) -> Option<OnXtal1> {
        self.enabled[usize::from(csel)].and_then(|on| on.on_xtal1)
    }

    /// The clock from outside that is the system clock, if it is one.
    pub fn external_selected(&self) -> Option<Square> {
        self.on_xtal1(self.selected).and_then(|source| source.external)
    }

    /// The sources on XTAL1 that are on.
    fn all_on_xtal1(&self) -> impl Iterator<Item = OnXtal1> {
        self.enabled.iter().flatten().filter_map(|on| on.on_xtal1)
    }

    /// The clock from outside that is on.
    pub fn external(&self) -> Option<Square> {
        self.all_on_xtal1().find_map(|source| source.external)
    }

    /// The clock on XTAL1 is now `to`, of `rate`.
    pub fn external_replace(&mut self, to: Square, rate: Rate) {
        self.fused.external_replace(to, rate);
        for source in self.enabled.iter_mut().flatten().filter_map(|on| on.on_xtal1.as_mut()) {
            source.external_replace(to, rate);
        }
    }

    /// Which of XTAL1 and XTAL2 the port does not have.
    pub fn pins(&self) -> [bool; 2] {
        let mut pins = [false; 2];
        for source in self.all_on_xtal1() {
            pins = [pins[0] || source.pins[0], pins[1] || source.pins[1]];
        }
        pins
    }

    /// How long the crystal that the system clock comes from takes to
    /// oscillate, if it is one.
    pub fn crystal_start(&self) -> Time {
        self.on_xtal1(self.selected).map_or(Time::ZERO, |source| source.crystal_start)
    }

    /// The start-up time from power-down with the clock selected now.
    pub fn start_up(&self) -> StartUp {
        // Section 4.3.3: "the selected configuration is latched at clock source
        // level".
        let on = self.enabled[usize::from(self.selected)];
        let sut = on.expect("the system clock's source is on").sut;
        fuses::start_up(&self.fused.clocks, self.selected, sut)
    }

    /// OSCCAL trims the RC oscillator to `rate`.
    pub fn rc_trim(&mut self, rate: Rate) {
        self.rc = rate;
    }

    pub fn read(&self, addr: u16, cycle: u64, now: Time) -> u8 {
        if addr == CLKSELR {
            return self.clkselr;
        }
        let is_open = self.open_until.is_some_and(|until| cycle < until);
        let is_ready = self.ready.is_some_and(|ready| ready <= now);
        (u8::from(is_open) * CLKCCE) | (u8::from(is_ready) * CLKRDY) | self.command
    }

    /// Write a register. The system clock may change, which
    /// [`Clkcsr::source`] then gives.
    pub fn write(&mut self, addr: u16, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let cycle = cx.cycle;
        if addr == CLKSELR {
            return self.clkselr_write(value & (COUT | CSUT | CSEL), cx);
        }
        let is_open = self.open_until.is_some_and(|until| cycle <= until);
        if value == CLKCCE {
            // "Rewriting the CLKCCE bit within this time-out period does
            // neither extend the time-out period, nor clear the CLKCCE bit."
            if !is_open {
                self.open_until = Some(cycle + CLKCCE_CYCLES);
            }
            self.command = 0;
        } else if is_open && value & CLKCCE == 0 {
            self.open_until = None;
            self.command = value & CLKC;
            return self.command_run(cx);
        }
        Ok(())
    }

    fn clkselr_write(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let now = cx.time();
        let changed = value ^ self.clkselr;
        if changed & (CSUT | CSEL) != 0 && self.ready.is_some_and(|ready| ready > now) {
            return Err(PeripheralFault::Undefined {
                what: "a change of CLKSELR while the cycles of a clock source are counted",
            });
        }
        if changed & GAIN != 0 && self.source_of(self.selected) == Source::Crystal {
            let oscillator = fuses::crystal_oscillator(&self.fused.clocks, CSEL3 | value & GAIN);
            let (low, high) = oscillator.expect("CSEL3 selects the crystal oscillator").range;
            if !(low..=high).contains(&self.source().hz) {
                cx.report(Finding {
                    kind: FindingKind::Erratum,
                    net: None,
                    time: now,
                    by: "the crystal oscillator, whose gain CLKSELR changes while the chip runs from it",
                    component: (),
                });
            }
        }
        self.clkselr = value;
        if self.command == DISABLE {
            self.source_disable();
        }
        Ok(())
    }

    fn csel(&self) -> u8 {
        self.clkselr & CSEL
    }

    /// "If the clock source indicated is currently the one that is used to
    /// drive the system clock, the command is not executed."
    fn source_disable(&mut self) {
        if self.csel() != self.selected {
            self.enabled[usize::from(self.csel())] = None;
        }
    }

    fn command_run(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let now = cx.time();
        let csel = self.csel();
        match self.command {
            DISABLE => {
                self.source_disable();
                if self.ready.is_some_and(|ready| ready > now) && csel != self.selected {
                    self.ready = None;
                }
            }
            ENABLE | REQUEST => {
                let sut = self.count_check()?;
                let is_on = self.enabled[usize::from(csel)].is_some();
                self.ready = if self.command == ENABLE && !is_on {
                    let on_xtal1 = OnXtal1::start(&self.fused, csel, cx)?;
                    let on = On { from: Time::ZERO, sut, on_xtal1 };
                    Some(self.start(csel, on, now))
                } else {
                    // A source that is off has no cycles to count.
                    is_on.then(|| now + self.count(csel, sut))
                };
            }
            SWITCH if csel != self.selected => {
                if self.source_of(csel) == Source::Reserved {
                    return Err(RESERVED);
                }
                if self.enabled[usize::from(csel)].is_none_or(|on| on.from > now) {
                    return Err(PeripheralFault::Undefined {
                        what: "a switch to a clock source that does not run (CLKCSR, CLKSELR)",
                    });
                }
                self.selected = csel;
            }
            // DS80000850A section 2.2.1: it "does not return the CSEL[2:0]
            // bits" of the crystal oscillator.
            RECOVER if self.source_of(self.selected) == Source::Crystal => self.clkselr |= CSEL3,
            RECOVER => self.clkselr = self.clkselr & !CSEL | self.selected,
            RELOAD => {
                return Err(PeripheralFault::Unmodelled {
                    what: "the watchdog's automatic reload mode (CLKCSR CLKC)",
                });
            }
            CKOUT if self.clkselr & COUT != 0 => {
                return Err(PeripheralFault::Unmodelled {
                    what: "the clock output (CLKCSR CLKC, CLKSELR COUT)",
                });
            }
            _ => {}
        }
        Ok(())
    }

    /// CSUT, if it is not reserved for the source that CLKSELR names.
    fn count_check(&self) -> Result<u8, PeripheralFault> {
        let (source, sut) = (self.source_of(self.csel()), (self.clkselr & CSUT) >> 4);
        // Tables 4-4, 4-5, 4-8 and 4-9. All values are the crystal oscillator's
        // in table 4-7.
        if source == Source::Reserved || sut == 0b11 && source != Source::Crystal {
            return Err(RESERVED);
        }
        Ok(sut)
    }

    /// The time in which the source of `csel`, which is on, goes through as
    /// many cycles as `sut` has it start up in.
    fn count(&self, csel: u8, sut: u8) -> Time {
        let rate = self.rate(csel).expect("the source is on");
        start_time(fuses::start_up(&self.fused.clocks, csel, sut).ck, rate.hz)
    }

    /// Have the source of `csel` start at `now` as `on` says, and return from
    /// when it runs.
    fn start(&mut self, csel: u8, on: On, now: Time) -> Time {
        self.enabled[usize::from(csel)] = Some(on);
        let crystal_start = on.on_xtal1.map_or(Time::ZERO, |source| source.crystal_start);
        let from = now + crystal_start + self.count(csel, on.sut);
        self.enabled[usize::from(csel)] = Some(On { from, ..on });
        from
    }

    /// The chip wakes from a sleep mode that stopped the oscillators, by a
    /// request at `woken`: those that are not the system clock run after their
    /// start-up time.
    pub fn restart(&mut self, woken: Time) {
        let selected = self.selected;
        for csel in (0..16).filter(|&csel| csel != selected) {
            if let Some(on) = self.enabled[usize::from(csel)] {
                self.start(csel, on, woken);
            }
        }
    }
}

const RESERVED: PeripheralFault = PeripheralFault::Undefined {
    what: "a reserved clock source or start-up time (CLKSELR CSEL, CSUT)",
};

#[cfg(test)]
mod tests {
    use microsim_core::sim::{Clock, Sim};

    use super::*;
    use crate::attiny167;
    use crate::fuses::RC_HZ;
    use crate::testing::crystal_board;

    const RC: u8 = 0b0010;
    const WATCHDOG: u8 = 0b0011;
    const WATCHDOG_HZ: u64 = 128_000;

    /// Section 4.5.1: OSCCAL trims the RC oscillator, whatever runs from it.
    /// The descriptions have no curve for it, so firmware does not get here.
    #[test]
    fn the_rc_oscillator_stays_trimmed_through_a_switch() {
        let rc = Rate::from(RC_HZ);
        let clocks = attiny167::device().clocks;
        let (_, xtal) = crystal_board(RC_HZ);
        let mut switch = Clkcsr::new(
            Fused {
                cksel: RC,
                sut: 0b10,
                source: rc,
                rc,
                ulp: None,
                watchdog: Rate::from(128_000),
                clocks,
                external: None,
                xtal1: None,
                xtal,
                crystal_start: Time::ZERO,
                timer: [None; 2],
            },
            WATCHDOG_HZ.into(),
        );
        let trimmed = Rate { hz: RC_HZ + 40_000, ..rc };
        switch.rc_trim(trimmed);
        assert_eq!(switch.source(), trimmed);

        let (sim, clock) = (Sim::new(), Clock::new(RC_HZ));
        let write = |switch: &mut Clkcsr, addr, value, ms| {
            let (cycle, mut effects) = (ms * RC_HZ / 1_000, Vec::new());
            let mut cx = BusCx::new(cycle, sim.nets(), &clock, &mut effects);
            switch.write(addr, value, &mut cx).unwrap();
        };
        let command = |switch: &mut Clkcsr, value, ms| {
            write(switch, CLKCSR, CLKCCE, ms);
            write(switch, CLKCSR, value, ms);
        };
        write(&mut switch, CLKSELR, (0b10 << 4) | WATCHDOG, 0);
        command(&mut switch, ENABLE, 0);
        command(&mut switch, SWITCH, 1);
        assert_eq!(switch.source(), WATCHDOG_HZ.into());
        write(&mut switch, CLKSELR, (0b10 << 4) | RC, 1);
        command(&mut switch, SWITCH, 1);
        assert_eq!(switch.source(), trimmed);
    }
}
