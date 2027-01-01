//! WDT, the watchdog timer.
//!
//! 4413_417 v1.11 section 6.36. The counter runs from the LFCLK, whose edges
//! are in [`crate::lfclk`], and the watchdog has the LFRC run if nothing else
//! has started that clock. The timeout is CRV + 1 edges after the task START,
//! or after the last of the reload requests, so that it comes up to a period
//! before the time of the formula in section 6.36.
// TODO: measure on hardware at which edge the counter is loaded.
//!
//! By table 5.3.6.8 a soft reset does not reset the watchdog. It goes on, and
//! its registers stay blocked.
//!
//! With SLEEP of CONFIG at 0 the counter stands still while the core sleeps.
//! The two periods between TIMEOUT and the reset go on. HALT does nothing, as
//! there is no debugger that halts the core.
//!
//! # What the document does not define
//!
//! Here the watchdog does what it did on an nRF52840-QIAA-D. A START while it
//! runs does nothing, and does not reload the counter. A reload request while
//! it does not run does nothing either, and a CRV below 15 becomes 15. The last
//! two are findings.

use microsim_core::peripheral::{BusCx, Reset};

use crate::Shared;
use crate::interface::{Io, Model, Refused, event_bit};
use crate::lfclk::{Lfclk, lfclk_force};

const START: u32 = 0x000;
const TIMEOUT: u32 = 0x100;
const RUNSTATUS: u32 = 0x400;
const REQSTATUS: u32 = 0x404;
const CRV: u32 = 0x504;
const RREN: u32 = 0x508;
const CONFIG: u32 = 0x50C;
const RR: u32 = 0x600;
const RR_END: u32 = RR + 4 * 8;

/// SLEEP and HALT of CONFIG.
const SLEEP: u32 = 1;
const HALT: u32 = 1 << 3;

/// The lowest value of CRV.
const CRV_MIN: u32 = 0xF;

/// What requests a reload.
const RELOAD: u32 = 0x6E52_4635;
/// The LFCLK's periods between TIMEOUT and the reset, if TIMEOUT requests an
/// interrupt.
const POSTPONED: u64 = 2;

#[derive(Clone)]
pub(crate) struct Wdt {
    crv: u32,
    rren: u32,
    config: u32,
    /// The RR registers that request a reload.
    requested: u32,
    /// The LFCLK's edge at which the counter wraps over, if the watchdog runs.
    timeout: Option<u64>,
    /// The edge at which the chip is reset, after a timeout.
    reset: Option<u64>,
    is_asleep: bool,
    /// The LFCLK's edge from which the counter stands still, as the core
    /// sleeps.
    paused: Option<u64>,
    /// The LFCLK as it was last, for after a soft reset.
    lfclk: Lfclk,
}

impl Wdt {
    pub fn new() -> Wdt {
        Wdt {
            crv: u32::MAX,
            rren: 1,
            config: 1,
            requested: 0,
            timeout: None,
            reset: None,
            is_asleep: false,
            paused: None,
            lfclk: Lfclk::default(),
        }
    }

    /// Load the counter.
    fn load(&mut self, bus: &BusCx) {
        let now = bus.shared::<Shared>().lfclk.edge_at(bus.cycle);
        self.timeout = Some(now + u64::from(self.crv) + 1);
        self.paused = (self.is_asleep && self.config & SLEEP == 0).then_some(now);
        self.requested = 0;
    }

    /// The core is awake from the LFCLK's edge `now` on.
    fn resume(&mut self, now: u64) {
        self.is_asleep = false;
        if let Some(paused) = self.paused.take() {
            self.timeout = self.timeout.map(|timeout| timeout + now - paused);
        }
    }

    fn is_running(&self) -> bool {
        self.timeout.is_some() || self.reset.is_some()
    }
}

impl Model for Wdt {
    const HEARS_SLEEP: bool = true;

    fn sleep(&mut self, is_asleep: bool, io: &mut Io) -> Result<(), Refused> {
        let now = io.bus.shared::<Shared>().lfclk.edge_at(io.bus.cycle);
        if !is_asleep {
            self.resume(now);
        } else {
            self.is_asleep = true;
            self.paused = (self.config & SLEEP == 0 && self.timeout.is_some()).then_some(now);
        }
        Ok(())
    }

    fn task(&mut self, task: u32, io: &mut Io) -> Result<(), Refused> {
        match task {
            START if self.is_running() => {}
            START => {
                self.load(io.bus);
                lfclk_force(io.bus);
            }
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    /// The LFCLK may have changed.
    fn wake(&mut self, io: &mut Io) -> Result<(), Refused> {
        self.lfclk = io.bus.shared::<Shared>().lfclk.clone();
        Ok(())
    }

    fn next(&self, io: &Io) -> Option<u64> {
        let timeout = self.timeout.filter(|_| self.paused.is_none());
        io.bus.shared::<Shared>().lfclk.cycle_of(self.reset.or(timeout)?)
    }

    fn step(&mut self, io: &mut Io) -> Result<(), Refused> {
        if let Some(edge) = self.timeout.take() {
            io.event(TIMEOUT);
            if io.enabled() & event_bit(TIMEOUT) != 0 {
                self.reset = Some(edge + POSTPONED);
                return Ok(());
            }
        }
        // The reset ends the watchdog.
        self.reset = None;
        io.bus.hold_in_reset(Reset::Watchdog);
        Ok(())
    }

    fn read(&mut self, offset: u32, _: &mut Io) -> Result<u32, Refused> {
        Ok(match offset {
            RUNSTATUS => self.is_running().into(),
            REQSTATUS => self.rren & !self.requested,
            CRV => self.crv,
            RREN => self.rren,
            CONFIG => self.config,
            RR..RR_END => {
                return Err(Refused::Undefined("a read of an RR register, which is write-only"));
            }
            _ => return Err(Refused::NoModel),
        })
    }

    fn write(&mut self, offset: u32, value: u32, io: &mut Io) -> Result<(), Refused> {
        match offset {
            // They "will be blocked for further configuration."
            CRV | RREN | CONFIG if self.is_running() => {}
            CRV if value < CRV_MIN => {
                io.undocumented("a CRV below 15");
                self.crv = CRV_MIN;
            }
            CRV => self.crv = value,
            RREN if value & !0xFF == 0 => self.rren = value,
            CONFIG if value & !(SLEEP | HALT) == 0 => self.config = value,
            RREN | CONFIG => {
                return Err(Refused::Undefined("a write of 1 to a reserved bit of the WDT"));
            }
            RR..RR_END if !self.is_running() => {
                io.undocumented("a reload request to a WDT that does not run");
            }
            // "Once the TIMEOUT event has been generated, the impending
            // watchdog reset will always be effectuated."
            RR..RR_END if value != RELOAD || self.timeout.is_none() => {}
            RR..RR_END => {
                self.requested |= self.rren & 1 << ((offset - RR) / 4);
                if self.requested == self.rren && self.rren != 0 {
                    self.load(io.bus);
                }
            }
            RUNSTATUS | REQSTATUS => {
                return Err(Refused::Undefined("a write of a status of the WDT"));
            }
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    fn reset(&mut self, initial: &Self, cause: Reset, bus: &mut BusCx) {
        if cause == Reset::Software {
            // A soft reset wakes the core.
            self.resume(self.lfclk.edge_at(bus.cycle));
            // What the peripherals share is as it was built.
            if self.is_running() {
                bus.shared_mut::<Shared>().lfclk = self.lfclk.clone().after_reset();
            }
            return;
        }
        self.clone_from(initial);
    }

    fn survives(cause: Reset) -> bool {
        cause == Reset::Software
    }
}
