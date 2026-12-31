//! CLKCR, with which the ATtiny441 and 841 change their clock source while they
//! run: doc8495H section 6.6.1. CLKSR of the ATtiny1634 is the same register,
//! but that its SUT and CKOUT_IO are read-only (doc8303H section 6.5.1).
//! CLKMSR of the ATtiny10 has nothing but the source, CLKMS: DS40002060A
//! section 7.5.1. A write of it, with CCP, starts the source and has the system
//! clock come from it at once, as the section gives no time for that.
//!
//! A write of CKSEL starts an oscillator, and OSCRDY is set once its start-up
//! time from power-down is over (table 6-5). A write with CSTR set has the
//! system clock come from it. CKSEL is protected by CCP: "To avoid
//! unintentional switching of clock source, a protected change sequence must be
//! followed".
//!
//! The [`System`](crate::system::System) model holds it. A crystal or a clock on
//! XTAL1 has to be on the board as CKSEL starts it. The oscillator that is
//! neither the system clock nor what CKSEL has stops.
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
//! - A source on XTAL1 has its pins from when CKSEL starts it. The sections
//!   have them lost to the port once it is the system clock, but an oscillator
//!   needs them to start.
//! - A change from one source on XTAL1 to another faults, also of the settings
//!   of the crystal that the chip runs from.
// TODO: measure on hardware what the open points above do, and how long the
// change of the clock takes.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::BusCx;
use microsim_core::sim::net::Square;
use microsim_core::sim::{Rate, Time};

use crate::clock_switch::{Fused, start_time};
use crate::fuses::{self, Source, StartUp};
use crate::layout::ModelledRegister;
use crate::xtal1::OnXtal1;

/// The address that the model knows it by. The ATmega328P has none, and a
/// register that no other model of the system registers has there.
pub(crate) const CLKCR: u16 = 0x72;
/// It starts as the fuses select.
pub(crate) const REGISTER: ModelledRegister =
    ModelledRegister { name: "CLKCR", bytes: &[CLKCR], reset: None };

/// The ATtiny1634's name for it.
pub(crate) const CLKSR_REGISTER: ModelledRegister = ModelledRegister { name: "CLKSR", ..REGISTER };

/// The ATtiny10's register.
pub(crate) const CLKMSR_REGISTER: ModelledRegister =
    ModelledRegister { name: "CLKMSR", bytes: &[CLKCR], reset: Some(0) };

/// Which of the registers it is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Kind {
    Clkcr,
    /// SUT is read-only, and stays as the fuse has it.
    Clksr,
    /// CLKMS alone.
    Clkmsr,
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
/// The bits of CLKMS, Clock Main Select, which CLKMSR has in place of all of
/// those.
pub(crate) const CLKMS_WIDTH: u8 = 2;
const CLKMS: u8 = (1 << CLKMS_WIDTH) - 1;

/// An oscillator that CKSEL has started and that is not the system clock yet.
#[derive(Clone, Copy, Debug)]
struct Started {
    /// From when it is ready.
    ready: Time,
    rate: Rate,
    /// How long its crystal takes to oscillate, if it has one.
    crystal_start: Time,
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
    /// The source on XTAL1 that is on, if one is, with its CKSEL.
    on_xtal1: Option<(u8, OnXtal1)>,
}

impl Clkcr {
    /// The register after a reset, with the clock the fuses select.
    pub fn new(kind: Kind, fused: Fused) -> Self {
        let written = fused.sut << 4 | fused.cksel;
        let on_xtal1 = OnXtal1::of_fuses(&fused).map(|source| (fused.cksel, source));
        let (selected, rc) = (fused.cksel, fused.rc);
        Clkcr { kind, fused, written, selected, rc, started: None, on_xtal1 }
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
        self.oscillator(self.selected).unwrap_or_else(|| self.selected_on_xtal1().rate)
    }

    /// The system clock's source, which is not on the chip.
    fn selected_on_xtal1(&self) -> OnXtal1 {
        let on_xtal1 = self.on_xtal1.filter(|&(cksel, _)| cksel == self.selected);
        on_xtal1.expect("the system clock's source is on").1
    }

    /// The clock from outside that is the system clock, if it is one.
    pub fn external_selected(&self) -> Option<Square> {
        let on_xtal1 = self.on_xtal1.filter(|&(cksel, _)| cksel == self.selected);
        on_xtal1.and_then(|(_, source)| source.external)
    }

    /// The clock from outside that is on.
    pub fn external(&self) -> Option<Square> {
        self.on_xtal1.and_then(|(_, source)| source.external)
    }

    /// The clock on XTAL1 is now `to`, of `rate`.
    pub fn external_replace(&mut self, to: Square, rate: Rate) {
        self.fused.external_replace(to, rate);
        if let Some((_, source)) = &mut self.on_xtal1 {
            source.external_replace(to, rate);
        }
    }

    /// Which of XTAL1 and XTAL2 the port does not have.
    pub fn pins(&self) -> [bool; 2] {
        self.on_xtal1.map_or([false; 2], |(_, source)| source.pins)
    }

    /// How long the crystal that the system clock comes from takes to
    /// oscillate, if it is one.
    pub fn crystal_start(&self) -> Time {
        let on_xtal1 = self.on_xtal1.filter(|&(cksel, _)| cksel == self.selected);
        on_xtal1.map_or(Time::ZERO, |(_, source)| source.crystal_start)
    }

    /// The frequency of the oscillator on the chip that `cksel` selects, if it
    /// is one.
    fn oscillator(&self, cksel: u8) -> Option<Rate> {
        match self.source_of(cksel) {
            Source::Rc => Some(self.rc),
            Source::Ulp => self.fused.ulp,
            Source::Rc128k => Some(self.fused.watchdog),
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

    /// Write the register, with its protected bits open if `is_open`.
    /// The system clock may change, which [`Clkcr::source`] then gives.
    pub fn write(
        &mut self,
        value: u8,
        is_open: bool,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if self.kind == Kind::Clkmsr {
            return self.clkms_write(value & CLKMS, is_open, cx);
        }
        let now = cx.time();
        let undefined = |what| Err(PeripheralFault::Undefined { what });
        // The section on CLKSR has CKOUT_IO enable the output, though its table
        // has it read-only.
        if value & CKOUTC != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "the clock output (CLKCR CKOUTC, CLKSR CKOUT_IO)",
            });
        }
        let value = match self.kind {
            Kind::Clkcr | Kind::Clkmsr => value,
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
            self.start(cksel, sut, cx)?;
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
        self.on_xtal1 = self.on_xtal1.filter(|&(on, _)| on == self.selected || on == cksel);
        Ok(())
    }

    /// Have the system clock come from the source that `clkms` selects, if
    /// CLKMSR is open to a write.
    fn clkms_write(
        &mut self,
        clkms: u8,
        is_open: bool,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if !is_open || clkms == self.selected {
            return Ok(());
        }
        if self.source_of(clkms) == Source::Reserved {
            return Err(PeripheralFault::Undefined {
                what: "a reserved clock source (CLKMSR CLKMS)",
            });
        }
        self.start(clkms, 0, cx)?;
        self.started = None;
        (self.written, self.selected) = (clkms, clkms);
        self.on_xtal1 = self.on_xtal1.filter(|&(on, _)| on == clkms);
        Ok(())
    }

    /// Start the source that `cksel` selects, with the start-up time of `sut`.
    fn start(&mut self, cksel: u8, sut: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let now = cx.time();
        if cksel == self.selected {
            // It runs.
            let (rate, crystal_start) = (self.source(), self.crystal_start());
            self.started = Some(Started { ready: now, rate, crystal_start });
            return Ok(());
        }
        let from_xtal1 = self.source_of(self.selected).pins()[0];
        if from_xtal1 && self.source_of(cksel).pins()[0] {
            return Err(PeripheralFault::Unmodelled {
                what: "a change from one clock source on XTAL1 to another (CLKCR or CLKSR, CKSEL)",
            });
        }
        let on_xtal1 = OnXtal1::start(&self.fused, cksel, cx)?;
        let (rate, crystal_start) = match (on_xtal1, self.oscillator(cksel)) {
            (Some(source), _) => (source.rate, source.crystal_start),
            (None, Some(rate)) => (rate, Time::ZERO),
            (None, None) => unreachable!("the chip has the source, or XTAL1 does"),
        };
        if let Some(source) = on_xtal1 {
            self.on_xtal1 = Some((cksel, source));
        }
        let start_up = fuses::start_up(&self.fused.clocks, cksel, sut);
        let ready = now + crystal_start + start_time(start_up.ck, rate.hz);
        self.started = Some(Started { ready, rate, crystal_start });
        Ok(())
    }

    /// The chip wakes from a sleep mode that stopped the oscillators, by a
    /// request at `woken`: one that is not the system clock is ready after its
    /// start-up time.
    pub fn restart(&mut self, woken: Time) {
        let cksel = self.written & CKSEL;
        if let Some(started) = self.started.as_mut().filter(|_| cksel != self.selected) {
            let start_up = fuses::start_up(&self.fused.clocks, cksel, (self.written & SUT) >> 4);
            started.ready =
                woken + started.crystal_start + start_time(start_up.ck, started.rate.hz);
        }
    }
}
