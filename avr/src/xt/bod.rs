//! The registers of the brown-out detector, and its voltage level monitor.
//! DS40002204A chapter 17.
//!
//! The detector itself, which resets the chip, is in [`crate::reset`]. This
//! turns it off in standby and power-down mode if CTRLA.SLEEP says so, through
//! a net of the chip, and on again after. With ACTIVE at 3 the chip waits for
//! the detector as it wakes, and with ACTIVE at 1 it runs without it for as
//! long as the detector takes to start.
//!
//! The monitor compares VDD with a level above the detector's, and requests an
//! interrupt as VDD crosses it. It "will follow the BOD mode" (section 17.3.1),
//! so it is off with the detector.
//!
//! Not modelled, so that they fault: sampled mode, and a detector that is on
//! in sleep alone.
//!
//! Not settled:
//!
//! - Whether a crossing sets VLMIF while VLMIE is clear. "When the VLM
//!   interrupt is enabled, the interrupt flag will be set" (section 17.3.1),
//!   but "The flag is only updated when the BOD is enabled" (section 17.5.5).
//!   After such a crossing, a read of INTFLAGS and setting VLMIE fault.
//! - What CTRLA holds after a reset other than a power-on reset, if firmware
//!   had changed SLEEP. Table 12-1 has that reset leave the BOD's configuration
//!   alone, but section 12.3.1 has every reset load the registers from the
//!   fuses. Until firmware writes SLEEP again, reading CTRLA and going to
//!   standby or power-down mode fault.
//! - "If BOD is unused in the application, it is forced to a minimum level in
//!   order to ensure a safe operation during internal Reset and chip erase"
//!   (section 12.3.2.1.2). The model has no detector then.
// TODO: test the first two on an ATtiny1614.

use std::ops::Bound;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Size};
use microsim_core::sim::net::{Drive, DriverId, InputId, Level};
use microsim_core::sim::{Time, first};

use super::description::ModelledRegister;

/// CTRLA, whose field SLEEP CCP protects.
pub const CTRLA: u32 = 0x00;
const CTRLB: u32 = 0x01;
const VLMCTRLA: u32 = 0x08;
const INTCTRL: u32 = 0x09;
const INTFLAGS: u32 = 0x0A;
const STATUS: u32 = 0x0B;

pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CTRLA", offset: CTRLA, reset: None },
    ModelledRegister { name: "CTRLB", offset: CTRLB, reset: None },
    ModelledRegister { name: "VLMCTRLA", offset: VLMCTRLA, reset: Some(0) },
    ModelledRegister { name: "INTCTRL", offset: INTCTRL, reset: Some(0) },
    ModelledRegister { name: "INTFLAGS", offset: INTFLAGS, reset: Some(0) },
    ModelledRegister { name: "STATUS", offset: STATUS, reset: None },
];

/// The bits of CTRLA that CCP protects: SLEEP. Table 17-2.
pub const SLEEP: u8 = 0b11;

/// VLMLVL's settings. Section 17.5.3.
pub const MONITOR_LEVELS: usize = 3;

/// The bits of INTCTRL. Section 17.5.4.
const VLMCFG_SHIFT: u8 = 1;
const VLMCFG: u8 = 0b11 << VLMCFG_SHIFT;
const VLMIE: u8 = 1 << 0;

/// What the detector does in active mode, and as the chip wakes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Active {
    Disabled,
    Enabled,
    /// As enabled, with "Execution is halted at wake-up until BOD is running".
    EnabledWithWait,
}

impl Active {
    fn bits(self) -> u8 {
        match self {
            Active::Disabled => 0 << 2,
            Active::Enabled => 1 << 2,
            Active::EnabledWithWait => 3 << 2,
        }
    }
}

/// The detector, as the fuses configure it.
#[derive(Clone, Copy, Debug)]
pub struct Settings {
    /// SAMPFREQ, as its bit of CTRLA.
    pub sampfreq: u8,
    pub active: Active,
    /// The detector stays on in standby and power-down mode.
    pub sleep: bool,
    /// LVL.
    pub level: u8,
    /// How long the detector takes to start.
    pub start_up: Time,
}

/// The nets that the monitor and the detector have.
#[derive(Clone, Copy, Debug)]
pub struct Wires {
    /// High while VDD is above the monitor's level, by VLMLVL.
    pub monitor: [InputId; MONITOR_LEVELS],
    /// Drives the net that turns the detector off.
    pub off: DriverId,
}

/// The registers.
#[derive(Clone, Debug)]
pub struct Regs {
    base: u32,
    irq: u32,
    settings: Settings,
    /// None if the detector is disabled.
    monitor: Option<[InputId; MONITOR_LEVELS]>,
    /// SLEEP's bits, unless nobody knows them.
    sleep: Option<u8>,
    vlmlvl: u8,
    intctrl: u8,
    /// The cycle at which VLMIF was set, if it is.
    flagged: Option<u64>,
    /// VDD crossed the level as VLMCFG says while VLMIE was clear.
    doubtful: bool,
    /// The chip is in standby or power-down mode.
    asleep: bool,
    /// When the detector has started after it was off, if it has yet to.
    starts: Option<Time>,
}

pub type Bod = Async<Regs>;

/// The registers at `base`, requesting `irq`, of a detector configured as
/// `settings` say, and with `wires` if it is enabled.
pub fn new(base: u16, irq: u32, settings: Settings, wires: Option<Wires>) -> Bod {
    let regs = Regs {
        base: base.into(),
        irq,
        settings,
        monitor: wires.map(|wires| wires.monitor),
        sleep: Some(settings.sleep.into()),
        vlmlvl: 0,
        intctrl: 0,
        flagged: None,
        doubtful: false,
        asleep: false,
        starts: None,
    };
    Async::new(regs, move |cx| behaviour(cx, wires))
}

/// Turn the detector off and on, and watch what VDD does while it is on.
async fn behaviour(cx: Cx<Regs>, wires: Option<Wires>) {
    let Some(Wires { monitor, off }) = wires else { return };
    cx.running().await;
    let net = cx.nets(|nets, _| nets.input_net(monitor[0]));
    let mut seen = Seen { cycle: cx.now(), monitor: None };
    let mut driven = false;
    loop {
        let (written, changed) = (cx.written(), cx.changed(net));
        let now = cx.now();
        let starts = cx.regs(|regs| regs.starts);
        let starts = starts.map(|at| cx.nets(|_, clock| clock.edge_at_or_after(at)));
        let starting = starts.filter(|&at| at > now);
        if starts.is_some() && starting.is_none() {
            cx.regs(|regs| regs.starts = None);
        }
        let is_off = starting.is_some() || cx.regs(|regs| regs.asleep && regs.sleep == Some(0));
        if is_off != driven {
            driven = is_off;
            cx.drive(off, if is_off { Drive::High } else { Drive::Low });
        }
        let monitor = if is_off { None } else { watch(&cx, seen, now) };
        seen = Seen { cycle: now, monitor };
        match starting {
            Some(at) => _ = first([written, changed, cx.until(at)]).await,
            None => _ = first([written, changed]).await,
        }
    }
}

/// What the monitor has taken in.
#[derive(Clone, Copy, Debug)]
struct Seen {
    /// Up to when.
    cycle: u64,
    /// The comparator that it looked at, and what that read.
    monitor: Option<(InputId, Level)>,
}

/// Take in what VDD did after `seen`, up to the cycle `now`. The comparator
/// that the monitor uses, if any, and what it reads.
fn watch(cx: &Cx<Regs>, seen: Seen, now: u64) -> Option<(InputId, Level)> {
    let monitor = cx.regs(|regs| regs.level_input())?;
    let (reading, crossed) = cx.nets(|nets, clock| {
        let edges = [seen.cycle, now].map(|cycle| clock.time_of_edge(cycle));
        let span = (Bound::Excluded(edges[0]), Bound::Included(edges[1]));
        let mut crossed = [false; 2];
        for change in nets.reading_changes_in(monitor, span) {
            crossed[usize::from(change.to == Level::High)] = true;
        }
        let reading = nets.reading(monitor);
        // VDD may have changed at the edge `seen` itself, after this looked.
        if seen.monitor.is_some_and(|(input, level)| input == monitor && level != reading) {
            crossed[usize::from(reading == Level::High)] = true;
        }
        (reading, crossed)
    });
    if !matches!(reading, Level::High | Level::Low) {
        cx.fault(PeripheralFault::Unmodelled {
            what: "the voltage level monitor with no voltage known for VDD",
        });
    }
    cx.regs(|regs| regs.crossed(crossed, now));
    Some((monitor, reading))
}

impl Regs {
    /// The comparator with the level that VLMLVL selects.
    fn level_input(&self) -> Option<InputId> {
        Some(self.monitor?[usize::from(self.vlmlvl)])
    }

    /// VDD fell below the level, or rose above it, as `crossed` says, by the
    /// cycle `now`.
    fn crossed(&mut self, [below, above]: [bool; 2], now: u64) {
        let triggers = match (self.intctrl & VLMCFG) >> VLMCFG_SHIFT {
            0 => below,
            1 => above,
            _ => below || above,
        };
        if triggers && self.intctrl & VLMIE == 0 {
            self.doubtful = true;
        } else if triggers {
            self.flagged.get_or_insert(now);
        }
    }

    /// How long the chip waits for the detector as it wakes from standby or
    /// power-down mode. Section 11.3.2.2.
    pub fn wait(&self) -> Time {
        let waits = self.settings.active == Active::EnabledWithWait && self.sleep == Some(0);
        if waits { self.settings.start_up } else { Time::ZERO }
    }

    /// Whether VDD is below the monitor's level.
    fn is_below(&self, cx: &BusCx) -> Result<bool, PeripheralFault> {
        let monitor = self.level_input().filter(|_| self.starts.is_none());
        let level = monitor.map(|input| cx.nets.reading_at(input, cx.time()));
        match level {
            Some(Level::High) => Ok(false),
            Some(Level::Low) => Ok(true),
            _ => Err(PeripheralFault::Undefined {
                what: "a read of BOD.STATUS.VLMS while the detector is off, when it is not valid",
            }),
        }
    }

    /// The change that CTRLA's SLEEP bits `sleep` ask for.
    fn sleep_set(&mut self, sleep: u8) -> Result<(), PeripheralFault> {
        if sleep > 1 {
            return Err(PeripheralFault::Unmodelled {
                what: "the brown-out detector in sampled mode (BOD.CTRLA.SLEEP)",
            });
        }
        if sleep == 1 && self.settings.active == Active::Disabled {
            return Err(PeripheralFault::Unmodelled {
                what: "a brown-out detector that is on in sleep alone (BOD.CTRLA.SLEEP)",
            });
        }
        self.sleep = Some(sleep);
        Ok(())
    }
}

/// What nobody knows after a reset.
const SLEEP_DOUBTFUL: PeripheralFault = PeripheralFault::Undefined {
    what: "BOD.CTRLA.SLEEP after a reset that DS40002204A table 12-1 has leave it alone and \
           section 12.3.1 has load it from the fuse",
};

/// What nobody knows once VDD has crossed the level with VLMIE clear.
const FLAG_DOUBTFUL: PeripheralFault = PeripheralFault::Unmodelled {
    what: "BOD.INTFLAGS.VLMIF after VDD crossed the monitor's level with VLMIE clear",
};

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, _: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let value = match addr - self.base {
            CTRLA => {
                let Settings { sampfreq, active, .. } = self.settings;
                sampfreq | active.bits() | self.sleep.ok_or(SLEEP_DOUBTFUL)?
            }
            CTRLB => self.settings.level,
            VLMCTRLA => self.vlmlvl,
            INTCTRL => self.intctrl,
            INTFLAGS if self.doubtful && self.flagged.is_none() => return Err(FLAG_DOUBTFUL),
            INTFLAGS => self.flagged.is_some().into(),
            STATUS => self.is_below(cx)?.into(),
            _ => return Err(PeripheralFault::BadDataAddress { addr }),
        };
        Ok(value.into())
    }

    /// The chip has left SLEEP as it was unless CCP allows the change.
    fn write(
        &mut self,
        addr: u32,
        _: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let value = value as u8;
        let reserved = |what| Err(PeripheralFault::Undefined { what });
        match addr - self.base {
            CTRLA => self.sleep_set(value & SLEEP)?,
            // Read-only.
            CTRLB | STATUS => {}
            VLMCTRLA => {
                let level = value & 0b11;
                if usize::from(level) >= MONITOR_LEVELS {
                    return reserved("a reserved level of the voltage monitor (BOD.VLMCTRLA)");
                }
                let reading = |regs: &Regs| {
                    regs.level_input().map(|input| cx.nets.reading_at(input, cx.time()))
                };
                let before = reading(self);
                self.vlmlvl = level;
                // Whether this counts as a crossing, no document says.
                self.doubtful |= before != reading(self);
            }
            INTCTRL => {
                if value & VLMCFG == VLMCFG {
                    return reserved("a reserved trigger of the voltage monitor (BOD.INTCTRL)");
                }
                if value & VLMIE != 0 && self.doubtful {
                    return Err(FLAG_DOUBTFUL);
                }
                self.intctrl = value & (VLMCFG | VLMIE);
            }
            INTFLAGS => {
                if value & 1 != 0 {
                    (self.flagged, self.doubtful) = (None, false);
                }
            }
            _ => return Err(PeripheralFault::BadDataAddress { addr }),
        }
        Ok(())
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        let requested = self.flagged.is_some_and(|set| cycle > set) && self.intctrl & VLMIE != 0;
        u64::from(requested) << self.irq
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        self.asleep = mode.is_some();
        let sleep = self.sleep.ok_or(SLEEP_DOUBTFUL)?;
        if self.settings.active == Active::Enabled && sleep == 0 && !self.asleep {
            self.starts = Some(cx.time() + self.settings.start_up);
        }
        Ok(true)
    }

    fn reset(&mut self, initial: &Self, cause: Reset, _: &mut BusCx) {
        let sleep = self.sleep.filter(|_| cause != Reset::PowerOn && self.sleep != initial.sleep);
        let doubtful = cause != Reset::PowerOn && (self.sleep.is_none() || sleep.is_some());
        self.clone_from(initial);
        if doubtful {
            self.sleep = None;
        }
    }
}

#[cfg(test)]
mod tests;
