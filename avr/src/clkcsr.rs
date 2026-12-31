//! CLKCSR and CLKSELR, the dynamic clock switch of the ATtiny87 and ATtiny167:
//! DS40002167A sections 4.3 and 4.5.
//!
//! CLKSELR names a clock source and its start-up time, as the fuses do from a
//! reset on. A write to CLKCSR then commands what to do with it, within four
//! cycles of one that sets only CLKCCE: enable or disable the source, count its
//! cycles until CLKRDY tells that it runs, have the system clock come from it,
//! or put the system clock's source in CLKSELR.
//!
//! The [`System`](crate::system::System) model holds it. The model changes
//! between the two oscillators on the chip, and faults where the change is to
//! or from what XTAL1 and XTAL2 have, as the port loses or gets its pins then.
//! The clock output and the watchdog's automatic reload fault too.
//!
//! Of the errata, DS80000850A:
//!
//! - The command to disable a source goes on (section 2.2.2). It disables each
//!   source that CLKSELR names, until a write of 0x80 to CLKCSR.
//! - CLKSELR sets the gain of a crystal oscillator that runs (section 2.2.1). A
//!   change of it is a fault then.
//!
//! The change of the system clock takes effect at the edge after the command.
//! The section has the firmware wait for it, and does not say for how long.
// TODO: measure on hardware how long the change of the clock takes.

use microsim_core::PeripheralFault;
use microsim_core::sim::{Rate, Time};

use crate::clock_switch::{Fused, start_time};
use crate::fuses::{self, Source, StartUp};
use crate::layout::ModelledRegister;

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
    /// From when each source that is on runs, by CSEL.
    enabled: [Option<Time>; 16],
    /// When the last count of a source's cycles ends, if it does.
    ready: Option<Time>,
}

impl Clkcsr {
    /// The registers after a reset, with the clock the fuses select.
    pub fn new(fused: Fused, watchdog: Rate) -> Self {
        let mut enabled = [None; 16];
        enabled[usize::from(fused.cksel)] = Some(Time::ZERO);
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
        self.oscillator(self.selected).unwrap_or(self.fused.source)
    }

    /// The start-up time from power-down with the clock selected now.
    pub fn start_up(&self) -> StartUp {
        // Tables 4-4 and 4-5 have the oscillators on the chip start in 6 CK
        // whatever CSUT is, and only the fuses select another source.
        fuses::start_up(&self.fused.clocks, self.selected, self.fused.sut)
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
    pub fn write(
        &mut self,
        addr: u16,
        value: u8,
        cycle: u64,
        now: Time,
    ) -> Result<(), PeripheralFault> {
        if addr == CLKSELR {
            return self.clkselr_write(value & (COUT | CSUT | CSEL), now);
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
            return self.command_run(now);
        }
        Ok(())
    }

    fn clkselr_write(&mut self, value: u8, now: Time) -> Result<(), PeripheralFault> {
        let changed = value ^ self.clkselr;
        if changed & (CSUT | CSEL) != 0 && self.ready.is_some_and(|ready| ready > now) {
            return Err(PeripheralFault::Undefined {
                what: "a change of CLKSELR while the cycles of a clock source are counted",
            });
        }
        if changed & 0b111 != 0 && self.source_of(self.selected) == Source::Crystal {
            return Err(PeripheralFault::Unmodelled {
                what: "a change of the crystal oscillator's gain while it runs (CLKSELR CSEL)",
            });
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

    fn command_run(&mut self, now: Time) -> Result<(), PeripheralFault> {
        let csel = self.csel();
        match self.command {
            DISABLE => {
                self.source_disable();
                if self.ready.is_some_and(|ready| ready > now) && csel != self.selected {
                    self.ready = None;
                }
            }
            ENABLE | REQUEST => {
                let count = self.count()?;
                let runs_from = &mut self.enabled[usize::from(csel)];
                if self.command == ENABLE {
                    runs_from.get_or_insert(now + count);
                }
                // A source that is off has no cycles to count.
                self.ready = runs_from.map(|_| now + count);
            }
            SWITCH if csel != self.selected => {
                self.rate(csel)?;
                if self.oscillator(self.selected).is_none() {
                    return Err(ON_XTAL1);
                }
                if self.enabled[usize::from(csel)].is_none_or(|from| from > now) {
                    return Err(PeripheralFault::Undefined {
                        what: "a switch to a clock source that does not run (CLKCSR, CLKSELR)",
                    });
                }
                self.selected = csel;
            }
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

    /// The time in which the source that CLKSELR names goes through as many
    /// cycles as CSUT has it start up in.
    fn count(&self) -> Result<Time, PeripheralFault> {
        let (csel, sut) = (self.csel(), (self.clkselr & CSUT) >> 4);
        // Tables 4-4, 4-5, 4-8 and 4-9. All values are the crystal oscillator's
        // in table 4-7.
        if sut == 0b11 && self.source_of(csel) != Source::Crystal {
            return Err(RESERVED);
        }
        let rate = self.rate(csel)?;
        Ok(start_time(fuses::start_up(&self.fused.clocks, csel, sut).ck, rate.hz))
    }

    /// The frequency of the source that `csel` selects, if the model has it.
    fn rate(&self, csel: u8) -> Result<Rate, PeripheralFault> {
        match self.oscillator(csel) {
            Some(rate) => Ok(rate),
            None if csel == self.selected => Ok(self.fused.source),
            None if self.source_of(csel) == Source::Reserved => Err(RESERVED),
            None => Err(ON_XTAL1),
        }
    }

    /// The chip wakes from a sleep mode that stopped the oscillators, by a
    /// request at `woken`: those that are not the system clock run after their
    /// start-up time.
    pub fn restart(&mut self, woken: Time) {
        for csel in (0..16).filter(|&csel| csel != self.selected) {
            let Some(rate) = self.oscillator(csel) else { continue };
            let clocks = self.fused.clocks;
            if let Some(from) = &mut self.enabled[usize::from(csel)] {
                let start_up = fuses::start_up(&clocks, csel, self.fused.sut);
                *from = woken + start_time(start_up.ck, rate.hz);
            }
        }
    }
}

const RESERVED: PeripheralFault = PeripheralFault::Undefined {
    what: "a reserved clock source or start-up time (CLKSELR CSEL, CSUT)",
};

/// What a source on XTAL1 faults with.
const ON_XTAL1: PeripheralFault = PeripheralFault::Unmodelled {
    what: "a change of the clock source to or from one on XTAL1 (CLKCSR, CLKSELR CSEL)",
};

#[cfg(test)]
mod tests {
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
                clocks,
                external: None,
                xtal1: None,
                xtal,
            },
            WATCHDOG_HZ.into(),
        );
        let trimmed = Rate { hz: RC_HZ + 40_000, ..rc };
        switch.rc_trim(trimmed);
        assert_eq!(switch.source(), trimmed);

        let command = |switch: &mut Clkcsr, value, ms| {
            switch.write(CLKCSR, CLKCCE, 0, Time::from_ms(ms)).unwrap();
            switch.write(CLKCSR, value, 1, Time::from_ms(ms)).unwrap();
        };
        switch.write(CLKSELR, (0b10 << 4) | WATCHDOG, 0, Time::ZERO).unwrap();
        command(&mut switch, ENABLE, 0);
        command(&mut switch, SWITCH, 1);
        assert_eq!(switch.source(), WATCHDOG_HZ.into());
        switch.write(CLKSELR, (0b10 << 4) | RC, 0, Time::from_ms(1)).unwrap();
        command(&mut switch, SWITCH, 1);
        assert_eq!(switch.source(), trimmed);
    }
}
