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

use super::description::{Description, Series};

/// The events that are not of a pin, by the names of DS40002204A sections
/// 14.5.3 and 14.5.4.
///
/// Those from [`LATER_EVENTS`] on are of the tinyAVR 2-series alone, by the
/// names of DS40002234B section 15.5.2.
pub const EVENTS: [&str; 37] = [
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
    "CCL_LUT2",
    "CCL_LUT3",
    "ADC0_RES",
    "ADC0_SAMP",
    "ADC0_WCMP",
    "USART0_XCK",
    "USART1_XCK",
    "SPI0_SCK",
    "TCB0_OVF",
    "TCB1_OVF",
];
const LATER_EVENTS: usize = 27;

/// The outputs of peripherals that the CCL can have as its inputs. DS40002204A
/// sections 28.5.4 and 28.5.5, and DS40002234B section 28.5.7. Each is on a net
/// too.
pub const WAVEFORMS: [&str; 16] = [
    "AC0.OUT",
    "AC1.OUT",
    "AC2.OUT",
    "TCB0.WO",
    "TCB1.WO",
    "TCA0.WO0",
    "TCA0.WO1",
    "TCA0.WO2",
    "USART0.XCK",
    "USART0.TXD",
    "SPI0.SCK",
    "SPI0.MOSI",
    "TCD0.WOA",
    "TCD0.WOB",
    "USART1.TXD",
    "USART1.XCK",
];

/// The number of the signal with which the event system tells a peripheral
/// which events a channel has, one bit each by their place in [`EVENTS`].
pub const USED: u32 = 0;

/// The number of the signal with which the CCL tells a peripheral which
/// waveforms it has as inputs, one bit each by their place in [`WAVEFORMS`].
pub const HEARD: u32 = 3;

/// The number of the signal with which a port tells the event system and the
/// CCL that it does something else to its inputs.
pub const SETUP: u32 = 4;

/// The users with a net of their own. Those from [`LATER_USERS`] on are of the
/// tinyAVR 2-series alone, where the other one of a TCA or a TCB is that of its
/// event CNTA or CAPT. What a TCB gets for CAPT without the synchroniser is the
/// user with `ASYNC`.
const USERS: [&str; 20] = [
    "TCA0",
    "TCB0",
    "TCB1",
    "ADC0",
    "ADC1",
    "CCL_LUT0EV0",
    "CCL_LUT0EV1",
    "CCL_LUT1EV0",
    "CCL_LUT1EV1",
    "TCD0_EV0",
    "TCD0_EV1",
    "CCL_LUT2EV0",
    "CCL_LUT2EV1",
    "CCL_LUT3EV0",
    "CCL_LUT3EV1",
    "TCA0_CNTB",
    "TCB0_COUNT",
    "TCB1_COUNT",
    "TCB0_ASYNC",
    "TCB1_ASYNC",
];
const LATER_USERS: usize = 11;

/// The nets of the events of a chip, those of what the users get, and those of
/// the waveforms. What is of a peripheral that the chip does not have has none.
///
/// Nothing outside the chip loads them, so their drivers have no particular
/// characteristics.
pub struct EventNets {
    /// By the places of the events in [`EVENTS`].
    events: Vec<Option<(NetId, DriverId)>>,
    /// By the places of the users in [`USERS`].
    users: Vec<Option<(NetId, DriverId)>>,
    /// By the places of the waveforms in [`WAVEFORMS`].
    waveforms: Vec<Option<(NetId, DriverId)>>,
}

impl EventNets {
    /// Add the nets of `device` to `sim`, all of them low but for the waveforms
    /// of the USART and the SPI, which nobody knows until those have an output.
    pub fn new(device: &Description, sim: &mut Builder) -> EventNets {
        let mut net = |name: String, drive: Drive| {
            let net = sim.net_add(name);
            let driver = sim.driver_add(net, Electrical::PLACEHOLDER);
            let now = sim.now();
            sim.nets_mut().drive(driver, drive, now);
            (net, driver)
        };
        let has = |signal: &str| {
            let owner = signal.split(['_', '.']).next().unwrap_or(signal);
            let owner = if owner == "PIT" { "RTC" } else { owner };
            device.peripherals.iter().any(|peripheral| peripheral.name == owner)
        };
        let is_later = device.series == Series::Two;
        let users = USERS.iter().enumerate().map(|(at, user)| {
            let is_there = has(user) && (at < LATER_USERS || is_later);
            is_there.then(|| net(format!("EVSYS.{user}"), Drive::Low))
        });
        let users = users.collect();
        let waveforms = WAVEFORMS.iter().map(|name| {
            let is_known = !name.starts_with("USART") && !name.starts_with("SPI");
            let drive = if is_known { Drive::Low } else { Drive::Unknown };
            has(name).then(|| net(format!("CCL.{name}"), drive))
        });
        let waveforms: Vec<_> = waveforms.collect();
        let events = EVENTS.iter().enumerate().map(|(at, event)| {
            let is_there = has(event) && (at < LATER_EVENTS || is_later);
            // Those of the ADC of the 2-series, which has no model.
            let is_there = is_there && !event.starts_with("ADC0");
            // The clock of a USART or the SPI is one of the waveforms, which is
            // unknown, and not high, while they have no output.
            let is_clock = event.ends_with("_XCK") || event.ends_with("_SCK");
            let shared = waveform(&event.replace('_', ".")).filter(|_| is_clock);
            match shared {
                Some(waveform) => waveforms[waveform].filter(|_| is_there),
                None => is_there.then(|| net((*event).to_owned(), Drive::Low)),
            }
        });
        let events = events.collect();
        EventNets { events, users, waveforms }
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

    /// The nets of the waveforms, by their places in [`WAVEFORMS`].
    pub fn waveforms(&self) -> [Option<NetId>; WAVEFORMS.len()] {
        std::array::from_fn(|waveform| self.waveforms[waveform].map(|(net, _)| net))
    }

    /// What drives the net of the waveform `name`, if it has one.
    pub fn waveform(&self, name: &str) -> Option<DriverId> {
        Some(self.waveforms[waveform(name)?]?.1)
    }

    /// The waveforms named `names`, for the peripheral that has them. They
    /// work as events do, and the signal [`HEARD`] says which the CCL has.
    pub fn waveform_generators<'a>(&self, names: impl IntoIterator<Item = &'a str>) -> Generators {
        let waveforms =
            names.into_iter().filter_map(|name| Some((waveform(name)?, self.waveform(name)?)));
        Generators { events: waveforms.collect(), used: 0, high: 0 }
    }

    /// The net of what the user `name` gets, and what drives it, if the chip
    /// has that user.
    pub fn user(&self, name: &str) -> Option<(NetId, DriverId)> {
        let user = USERS.iter().position(|&user| user == name)?;
        self.users[user]
    }
}

/// The event named `name`, by its place in [`EVENTS`].
pub fn event(name: &str) -> Option<usize> {
    EVENTS.iter().position(|&event| event == name)
}

/// The waveform named `name`, by its place in [`WAVEFORMS`].
pub fn waveform(name: &str) -> Option<usize> {
    WAVEFORMS.iter().position(|&waveform| waveform == name)
}

/// What a signal [`HEARD`] of `waveforms` is.
pub fn heard(waveforms: u32) -> Signal {
    Signal { number: HEARD, data: [waveforms, 0] }
}

/// What a signal [`USED`] of `events` is.
pub fn used(events: u64) -> Signal {
    Signal { number: USED, data: [events as u32, (events >> 32) as u32] }
}

/// The events that a peripheral generates.
#[derive(Clone, Debug, Default)]
pub struct Generators {
    /// The place of each in [`EVENTS`] or [`WAVEFORMS`], and what drives its
    /// net.
    events: Vec<(usize, DriverId)>,
    /// Which of them a channel has, one bit each.
    used: u32,
    /// Those that are high.
    high: u32,
}

impl Generators {
    /// Take in what the signal `signal`, a [`USED`] or a [`HEARD`], says.
    pub fn use_only(&mut self, signal: Signal) {
        let [low, high] = signal.data.map(u64::from);
        let all = low | high << 32;
        let used =
            |(at, &(event, _)): (usize, &(usize, DriverId))| ((all >> event & 1) as u32) << at;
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
