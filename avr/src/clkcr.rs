//! CLKCR, with which the ATtiny441 and 841 change their clock source while they
//! run: doc8495H section 6.6.1. CLKSR of the ATtiny1634 is the same register,
//! but that its SUT and CKOUT_IO are read-only (doc8303H section 6.5.1).
//!
//! A write of CKSEL starts an oscillator, and OSCRDY is set once its start-up
//! time from power-down is over (table 6-5). A write with CSTR set has the
//! system clock come from it. CKSEL is protected by CCP: "To avoid
//! unintentional switching of clock source, a protected change sequence must be
//! followed".
//!
//! The [`System`](crate::system::System) model holds it. The model changes
//! between the oscillators on the chip, and faults where the change is to or
//! from what XTAL1 and XTAL2 have, as the port loses or gets its pins then.
//!
//! The section leaves some things open, in which the model does this:
//!
//! - OSCRDY reads 0 from a reset until CKSEL is written, as the section gives
//!   its initial value. The clock that the fuses select has started by then.
//! - A change to an oscillator that is not ready faults. CSTR can "select the
//!   clock source, before the oscillator is stable", but the section does not
//!   say what clocks the CPU until it is.
//! - CKSEL reads what was last written to it, also before CSTR.
//! - CSTR without CCP faults, and CKSEL without it stays as it is.
// TODO: measure on hardware what the open points above do, and how long the
// change of the clock takes.

use microsim_core::PeripheralFault;
use microsim_core::sim::{Rate, Time};

use crate::clock_switch::{Fused, start_time};
use crate::fuses::{self, Source, StartUp};
use crate::layout::ModelledRegister;

/// The address that the model knows it by. The ATmega328P has none, and a
/// register that no other model of the system registers has there.
pub(crate) const CLKCR: u16 = 0x72;
/// It starts as the fuses select.
pub(crate) const REGISTER: ModelledRegister =
    ModelledRegister { name: "CLKCR", bytes: &[CLKCR], reset: None };

/// The ATtiny1634's name for it.
pub(crate) const CLKSR_REGISTER: ModelledRegister = ModelledRegister { name: "CLKSR", ..REGISTER };

/// Which of the two registers it is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Kind {
    Clkcr,
    /// SUT is read-only, and stays as the fuse has it.
    Clksr,
}

/// Oscillator Ready.
const OSCRDY: u8 = 1 << 7;
/// Clock Select Trigger, which reads 0.
const CSTR: u8 = 1 << 6;
/// Clock Output, a copy of the CKOUT fuse.
const CKOUTC: u8 = 1 << 5;
/// Start-Up Time.
const SUT: u8 = 1 << 4;
/// Clock Select.
const CKSEL: u8 = 0b1111;

/// An oscillator that CKSEL has started and that is not the system clock yet.
#[derive(Clone, Copy, Debug)]
struct Started {
    /// From when it is ready.
    ready: Time,
    rate: Rate,
}

/// CLKCR.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Clkcr {
    kind: Kind,
    fused: Fused,
    /// SUT and CKSEL as they were last written.
    written: u8,
    /// CKSEL of the system clock.
    selected: u8,
    /// The frequency of the RC oscillator, as OSCCAL trims it.
    rc: Rate,
    /// What the last write of CKSEL started.
    started: Option<Started>,
}

impl Clkcr {
    /// The register after a reset, with the clock the fuses select.
    pub fn new(kind: Kind, fused: Fused) -> Self {
        let written = fused.sut << 4 | fused.cksel;
        Clkcr { kind, fused, written, selected: fused.cksel, rc: fused.rc, started: None }
    }

    /// The register as after a reset, with what `fused` selects.
    pub fn with_fused(self, fused: Fused) -> Self {
        Clkcr::new(self.kind, fused)
    }

    pub fn fused(&self) -> Fused {
        self.fused
    }

    fn source_of(&self, cksel: u8) -> Source {
        self.fused.clocks.sources[usize::from(cksel)]
    }

    /// Whether the system clock comes from the RC oscillator.
    pub fn selects_rc(&self) -> bool {
        self.source_of(self.selected) == Source::Rc
    }

    /// Whether the ULP oscillator runs for the system clock: it is that, or
    /// CKSEL has started it.
    pub fn needs_ulp(&self) -> bool {
        [self.selected, self.written & CKSEL]
            .iter()
            .any(|&cksel| self.source_of(cksel) == Source::Ulp)
    }

    /// The frequency of the system clock's source.
    pub fn source(&self) -> Rate {
        self.oscillator(self.selected).unwrap_or(self.fused.source)
    }

    /// The frequency of the oscillator on the chip that `cksel` selects, if it
    /// is one.
    fn oscillator(&self, cksel: u8) -> Option<Rate> {
        match self.source_of(cksel) {
            Source::Rc => Some(self.rc),
            Source::Ulp => self.fused.ulp,
            _ => None,
        }
    }

    /// The start-up time from power-down with the clock selected now.
    pub fn start_up(&self) -> StartUp {
        let sut = if self.written & CKSEL == self.selected {
            (self.written & SUT) >> 4
        } else {
            self.fused.sut
        };
        fuses::start_up(&self.fused.clocks, self.selected, sut)
    }

    /// OSCCAL trims the RC oscillator to `rate`.
    pub fn rc_trim(&mut self, rate: Rate) {
        self.rc = rate;
    }

    pub fn read(&self, now: Time) -> u8 {
        let ready = self.started.is_some_and(|started| started.ready <= now);
        self.written | if ready { OSCRDY } else { 0 }
    }

    /// Write the register at `now`, with its protected bits open if `is_open`.
    /// The system clock may change, which [`Clkcr::source`] then gives.
    pub fn write(&mut self, value: u8, is_open: bool, now: Time) -> Result<(), PeripheralFault> {
        let undefined = |what| Err(PeripheralFault::Undefined { what });
        // The section on CLKSR has CKOUT_IO enable the output, though its table
        // has it read-only.
        if value & CKOUTC != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "the clock output (CLKCR CKOUTC, CLKSR CKOUT_IO)",
            });
        }
        let value = match self.kind {
            Kind::Clkcr => value,
            Kind::Clksr => value & !SUT | self.fused.sut << 4,
        };
        if !is_open {
            if value & CSTR != 0 {
                return undefined("a write of CSTR without CCP (CLKCR or CLKSR)");
            }
            self.written = value & SUT | self.written & CKSEL;
            return Ok(());
        }
        let cksel = value & CKSEL;
        let sut = (value & SUT) >> 4;
        if !self.fused.clocks.is_valid(cksel, sut) {
            return undefined(
                "a reserved clock source or start-up time (CLKCR or CLKSR, CKSEL, SUT)",
            );
        }
        if cksel != self.written & CKSEL {
            let (from, to) = (self.oscillator(self.selected), self.oscillator(cksel));
            let (Some(_), Some(rate)) = (from, to) else {
                return Err(PeripheralFault::Unmodelled {
                    what: "a change of the clock source to or from one on XTAL1 (CLKCR or CLKSR, CKSEL)",
                });
            };
            let start_up = fuses::start_up(&self.fused.clocks, cksel, sut);
            // The oscillator of the system clock runs.
            let wait =
                if cksel == self.selected { Time::ZERO } else { start_time(start_up.ck, rate.hz) };
            self.started = Some(Started { ready: now + wait, rate });
        }
        self.written = value & (SUT | CKSEL);
        if value & CSTR != 0 && cksel != self.selected {
            if self.started.is_none_or(|started| started.ready > now) {
                return undefined(
                    "a change to an oscillator that is not ready (CLKCR or CLKSR, CSTR)",
                );
            }
            self.selected = cksel;
        }
        Ok(())
    }

    /// The chip wakes from a sleep mode that stopped the oscillators, by a
    /// request at `woken`: one that is not the system clock is ready after its
    /// start-up time.
    pub fn restart(&mut self, woken: Time) {
        let cksel = self.written & CKSEL;
        if let Some(started) = self.started.as_mut().filter(|_| cksel != self.selected) {
            let start_up = fuses::start_up(&self.fused.clocks, cksel, (self.written & SUT) >> 4);
            started.ready = woken + start_time(start_up.ck, started.rate.hz);
        }
    }
}
