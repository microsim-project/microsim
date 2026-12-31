//! The events that peripherals send each other through the event system.
//! DS40002204A chapter 14.
//!
//! Each event of a peripheral, such as `TCA0_CMP1`, is on a net inside the
//! chip, and so is what each user gets. [`super::evsys`] connects the two. The
//! level of a net is that of the event: high for a cycle if it is a pulse.
//!
//! A peripheral drives the nets of its events only while a channel has them,
//! which the event system tells it: see [`Generators`].

use microsim_core::peripheral::{BusCx, Signal};
use microsim_core::sim::Builder;
use microsim_core::sim::net::{Drive, DriverId, Electrical, NetId};

/// The events that are not of a pin, by the names of DS40002204A sections
/// 14.5.3 and 14.5.4.
pub const EVENTS: [&str; 27] = [
    "CCL_LUT0",
    "CCL_LUT1",
    "AC0_OUT",
    "AC1_OUT",
    "AC2_OUT",
    "TCD0_CMPBCLR",
    "TCD0_CMPASET",
    "TCD0_CMPBSET",
    "TCD0_PROGEV",
    "RTC_OVF",
    "RTC_CMP",
    "PIT_DIV8192",
    "PIT_DIV4096",
    "PIT_DIV2048",
    "PIT_DIV1024",
    "PIT_DIV512",
    "PIT_DIV256",
    "PIT_DIV128",
    "PIT_DIV64",
    "UPDI",
    "TCB0",
    "TCB1",
    "TCA0_OVF_LUNF",
    "TCA0_HUNF",
    "TCA0_CMP0",
    "TCA0_CMP1",
    "TCA0_CMP2",
];

/// The number of the signal with which the event system tells a peripheral
/// which events a channel has, one bit each by their place in [`EVENTS`].
pub const USED: u32 = 0;

/// The peripherals whose events are modelled, as the names of those start.
const MODELLED: [&str; 7] = ["AC0", "AC1", "AC2", "PIT", "RTC", "TCA0", "TCB"];

/// The users with a net of their own.
const USERS: [&str; 5] = ["TCA0", "TCB0", "TCB1", "ADC0", "ADC1"];

/// The nets of the events of a chip, and those of what the users get.
///
/// Nothing outside the chip loads them, so their drivers have no particular
/// characteristics.
pub struct EventNets {
    /// By the places of the events in [`EVENTS`].
    events: Vec<Option<(NetId, DriverId)>>,
    users: Vec<(NetId, DriverId)>,
}

impl EventNets {
    /// Add the nets to `sim`, all of them low.
    pub fn new(sim: &mut Builder) -> EventNets {
        let mut net = |name: String| {
            let net = sim.net_add(name);
            let driver = sim.driver_add(net, Electrical::PLACEHOLDER);
            let now = sim.now();
            sim.nets_mut().drive(driver, Drive::Low, now);
            (net, driver)
        };
        let is_modelled = |event: &str| MODELLED.iter().any(|&start| event.starts_with(start));
        let events =
            EVENTS.iter().map(|event| is_modelled(event).then(|| net((*event).to_owned())));
        let events = events.collect();
        let users = USERS.iter().map(|user| net(format!("EVSYS.{user}"))).collect();
        EventNets { events, users }
    }

    /// The nets of the events, by their places in [`EVENTS`].
    pub fn events(&self) -> [Option<NetId>; EVENTS.len()] {
        std::array::from_fn(|event| self.events[event].map(|(net, _)| net))
    }

    /// The events named `names`, for the peripheral that generates them.
    pub fn generators<'a>(&self, names: impl IntoIterator<Item = &'a str>) -> Generators {
        let events = names.into_iter().filter_map(|name| {
            let event = event(name)?;
            Some((event, self.events[event]?.1))
        });
        Generators { events: events.collect(), used: 0, high: 0 }
    }

    /// The net of what the user `name` gets, and what drives it.
    pub fn user(&self, name: &str) -> Option<(NetId, DriverId)> {
        let user = USERS.iter().position(|&user| user == name)?;
        Some(self.users[user])
    }
}

/// The event named `name`, by its place in [`EVENTS`].
pub fn event(name: &str) -> Option<usize> {
    EVENTS.iter().position(|&event| event == name)
}

/// What a signal [`USED`] of `events` is.
pub fn used(events: u32) -> Signal {
    Signal { number: USED, data: [events, 0] }
}

/// The events that a peripheral generates.
#[derive(Clone, Debug, Default)]
pub struct Generators {
    /// The place of each in [`EVENTS`], and what drives its net.
    events: Vec<(usize, DriverId)>,
    /// Which of them a channel has, one bit each.
    used: u32,
    /// Those that are high.
    high: u32,
}

impl Generators {
    /// Take in what the signal `signal`, a [`USED`], says.
    pub fn use_only(&mut self, signal: Signal) {
        let used =
            |(at, &(event, _)): (usize, &(usize, DriverId))| (signal.data[0] >> event & 1) << at;
        self.used = self.events.iter().enumerate().map(used).sum();
    }

    /// Which events a channel has, one bit each in the order that they were
    /// given in.
    pub fn used(&self) -> u32 {
        self.used
    }

    /// Have the events `high` be high, of those that a channel has, and the
    /// others low.
    pub fn drive(&mut self, high: u32, cx: &mut BusCx) {
        for (driver, drive) in self.changes(high) {
            cx.drive(driver, drive);
        }
    }

    /// The same between the edges of the clock, for events that have none.
    pub fn pass_on(&mut self, high: u32, cx: &mut BusCx) {
        for (driver, drive) in self.changes(high) {
            cx.pass_on(driver, drive);
        }
    }

    /// What changes as the events `high` are high.
    fn changes(&mut self, high: u32) -> impl Iterator<Item = (DriverId, Drive)> {
        let high = high & self.used;
        let changed = std::mem::replace(&mut self.high, high) ^ high;
        let changed = self.events.iter().enumerate().filter(move |(at, _)| changed >> at & 1 != 0);
        changed.map(move |(at, &(_, driver))| {
            (driver, if high >> at & 1 != 0 { Drive::High } else { Drive::Low })
        })
    }

    /// Which events are high, as [`Generators::drive`] left them.
    pub fn high(&self) -> u32 {
        self.high
    }
}
