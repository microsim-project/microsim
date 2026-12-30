//! GPIOTE, the tasks and events of pins.
//!
//! 4413_417 v1.11 section 6.10. A channel has one pin. Its tasks drive the pin,
//! or its event comes with the pin's edges. PORT comes with the rising edges of
//! the DETECT signals, which are the GPIO's.
//!
//! # Timing
//!
//! A task drives its pin at the cycle at which it is triggered. An event comes
//! at the next cycle after the edge, for a pulse of any length too. PORT comes
//! with the DETECT signal of each port by itself.
// TODO: check on hardware whether PORT comes for a port while the other's
// DETECT is high, and how long a pulse must be.
//!
//! # What is a fault
//!
//! A pin that two channels have, or that another peripheral drives, reserved
//! values of CONFIG, and an edge of a pin in event mode whose input buffer is
//! disconnected in PIN_CNF, as nothing says whether the event comes.
//!
//! # What has no model
//!
//! The chip may generate an event twice for edges less than 1.3 µs apart
//! (4413_679 v1.4 section 3.11, erratum 155). Here it comes once. The registers
//! that the workaround writes to take a 0 and a 1 and do nothing.

use std::ops::Bound;

use microsim_core::Finding;
use microsim_core::peripheral::BusCx;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Level, NetId};

use crate::Shared;
use crate::interface::{Io, Model, Refused};
use crate::pads::{Pin, Use, pin_output, pin_release, pin_take};

const OUT: u32 = 0x000;
const SET: u32 = 0x030;
const CLR: u32 = 0x060;
const IN: u32 = 0x100;
const PORT: u32 = 0x17C;
const CONFIG: u32 = 0x510;
const CONFIG_END: u32 = CONFIG + 4 * CHANNELS as u32;
/// The registers of the workaround for erratum 155, which only the errata have.
const ERRATUM_155: u32 = 0x600;
const ERRATUM_155_END: u32 = ERRATUM_155 + 4 * CHANNELS as u32;

const CHANNELS: usize = 8;

/// MODE of CONFIG.
const MODE: u32 = 3;
const EVENT: u32 = 1;
const TASK: u32 = 3;
/// Where PSEL with PORT, and POLARITY start.
const PSEL: u32 = 8;
const POLARITY: u32 = 16;
/// POLARITY.
const LO_TO_HI: u32 = 1;
const HI_TO_LO: u32 = 2;
const TOGGLE: u32 = 3;
const OUTINIT: u32 = 1 << 20;
/// The bits that CONFIG has.
const BITS: u32 = MODE | 0x3F << PSEL | 3 << POLARITY | OUTINIT;

#[derive(Clone, Copy, Default)]
struct Channel {
    config: u32,
    /// The level of the pin: what the tasks drive, or in event mode the last
    /// one that was clear.
    level: bool,
    /// The cycle of the last task, the level before it, and the tasks'
    /// priority, of which 1 is the highest.
    cycle: u64,
    before: bool,
    priority: u8,
}

impl Channel {
    fn mode(&self) -> u32 {
        self.config & MODE
    }

    /// The number of the pin, from 32 on in P1.
    fn pin(&self) -> usize {
        (self.config >> PSEL & 0x3F) as usize
    }

    fn polarity(&self) -> u32 {
        self.config >> POLARITY & 3
    }

    fn uses(&self) -> Option<Use> {
        match self.mode() {
            EVENT => Some(Use::Input),
            TASK => Some(Use::Output(self.level)),
            _ => None,
        }
    }
}

#[derive(Clone)]
pub(crate) struct Gpiote {
    channels: [Channel; CHANNELS],
    /// Up to when the levels of the pins have been looked at.
    seen: Time,
}

fn pin<'a>(bus: &'a BusCx, pin: usize) -> &'a Pin {
    bus.shared::<Shared>().pads.pin(pin).expect("a channel has a pin of the ports")
}

impl Gpiote {
    pub fn new() -> Gpiote {
        Gpiote { channels: [Channel::default(); CHANNELS], seen: Time::ZERO }
    }

    fn config_write(&mut self, n: usize, value: u32, bus: &mut BusCx) -> Result<(), Refused> {
        if value & !BITS != 0 || value & MODE == 2 {
            return Err(Refused::Undefined("a reserved value of CONFIG"));
        }
        let mut channel =
            Channel { config: value, level: value & OUTINIT != 0, ..Channel::default() };
        if let Some(uses) = self.channels[n].uses() {
            pin_release(bus, self.channels[n].pin(), uses);
        }
        self.channels[n] = Channel::default();
        if let Some(uses) = channel.uses() {
            let mut others = self.channels.iter().filter(|other| other.uses().is_some());
            // "A pin can only be assigned to one GPIOTE channel at a time.
            // Failing to do so may result in unpredictable behavior."
            if others.any(|other| other.pin() == channel.pin()) {
                return Err(Refused::Undefined("a pin of two channels"));
            }
            pin_take(bus, channel.pin(), uses)?;
        }
        if channel.mode() == EVENT
            && let Some((_, input)) = pin(bus, channel.pin()).input()
        {
            channel.level = bus.nets.reading_at(input, bus.time()) == Level::High;
        }
        self.channels[n] = channel;
        Ok(())
    }

    /// The channels that wait for an edge.
    fn waiting(&self) -> impl Iterator<Item = (usize, &Channel)> {
        let channels = self.channels.iter().enumerate();
        channels.filter(|(_, channel)| channel.mode() == EVENT && channel.polarity() != 0)
    }

    /// Look at the levels of the pins since the last time.
    fn sense(&mut self, io: &mut Io) -> Result<(), Refused> {
        let now = io.bus.time();
        let since = (Bound::Excluded(self.seen), Bound::Included(now));
        self.seen = now;
        let waiting: Vec<_> = self.waiting().map(|(n, &channel)| (n, channel)).collect();
        for (n, channel) in waiting {
            let pin = pin(io.bus, channel.pin());
            let Some((net, input)) = pin.input() else { continue };
            let is_connected = pin.is_connected();
            let mut level = channel.level;
            let mut edges = 0;
            let (stable, reads) = io.bus.nets.reading_stretch_at(input, now);
            // A change at the very time of the last look is only in what the
            // pin reads now.
            let changes = io.bus.nets.reading_changes_in(input, since).map(|change| change.to);
            for to in changes.chain([reads]) {
                let to = match to {
                    Level::High => true,
                    Level::Low => false,
                    _ => continue,
                };
                if to != level {
                    edges |= if to { LO_TO_HI } else { HI_TO_LO };
                }
                level = to;
            }
            self.channels[n].level = level;
            if edges != 0 && !is_connected {
                return Err(Refused::Undefined("an edge of a pin without its input buffer"));
            }
            // TOGGLE has the bits of both.
            if edges & channel.polarity() != 0 {
                io.event(IN + 4 * n as u32);
            }
            if is_connected
                && let Some(finding) = Finding::unclear_input(reads, net, stable, "a GPIOTE event")
            {
                io.bus.report(finding);
            }
        }
        Ok(())
    }
}

impl Model for Gpiote {
    /// "When conflicting tasks are triggered simultaneously (i.e. during the
    /// same clock cycle) in one channel, the priority of the tasks is" OUT,
    /// CLR, SET.
    fn task(&mut self, task: u32, io: &mut Io) -> Result<(), Refused> {
        let now = io.bus.cycle;
        let channel = &mut self.channels[(task % SET) as usize / 4];
        if channel.mode() != TASK {
            return Ok(());
        }
        let priority = match task {
            OUT..SET => 1,
            SET..CLR => 3,
            _ => 2,
        };
        if channel.priority == 0 || channel.cycle != now {
            (channel.cycle, channel.before) = (now, channel.level);
        } else if priority > channel.priority {
            return Ok(());
        }
        channel.priority = priority;
        channel.level = match (priority, channel.polarity()) {
            (3, _) | (1, LO_TO_HI) => true,
            (2, _) | (1, HI_TO_LO) => false,
            (1, TOGGLE) => !channel.before,
            _ => channel.before,
        };
        pin_output(io.bus, channel.pin(), channel.level);
        Ok(())
    }

    fn detected(&mut self, io: &mut Io) {
        io.event(PORT);
    }

    fn nets(&self, bus: &BusCx) -> Vec<NetId> {
        let inputs = self.waiting().filter_map(|(_, channel)| pin(bus, channel.pin()).input());
        inputs.map(|(net, _)| net).collect()
    }

    fn wake(&mut self, io: &mut Io) -> Result<(), Refused> {
        self.sense(io)
    }

    fn read(&mut self, offset: u32, _: &mut Io) -> Result<u32, Refused> {
        match offset {
            CONFIG..CONFIG_END => Ok(self.channels[(offset - CONFIG) as usize / 4].config),
            _ => Err(Refused::NoModel),
        }
    }

    fn write(&mut self, offset: u32, value: u32, io: &mut Io) -> Result<(), Refused> {
        match offset {
            CONFIG..CONFIG_END => {
                // What the pins did until now.
                self.sense(io)?;
                self.config_write((offset - CONFIG) as usize / 4, value, io.bus)
            }
            ERRATUM_155..ERRATUM_155_END if offset.is_multiple_of(4) && value <= 1 => Ok(()),
            _ => Err(Refused::NoModel),
        }
    }
}
