//! The event system. DS40002204A chapter 14.
//!
//! Each of its channels has the level of an event, and each user that of a
//! channel, without a clock: "the routing network can also be used in sleep
//! modes without any clock" (section 14.2.3.1). A write of a strobe inverts its
//! channel for a cycle.
//!
//! The event of a pin is its level as the port has it, after INVEN, and low
//! while its input buffer is disabled (table 16-4). A synchronous channel has
//! it from two flip-flops, as IN has. No document says so. In Microchip's
//! simulator TCA0 counts such an event two cycles later than here, as it has
//! one cycle more for IN too.
//!
//! An event output overrides OUT of its pin. Whether it makes it an output is
//! not documented: it faults once an event is high while DIR says otherwise.
//!
//! The chips of the tinyAVR 0-series have the channels ASYNCCH0, ASYNCCH1 and
//! SYNCCH0 alone. Their settings are numbered like those of the others.
//! DS40002312A sections 14.5.3 to 14.5.6.
// TODO: measure on an ATtiny1614 how long a pin's event takes on a synchronous
// channel, and whether EVOUT needs DIR.

use microsim_core::peripheral::task::{Async, Cx, Registers, Wait};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Signal, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::{Drive, DriverId, InputId, NetId};
use microsim_core::{Finding, PeripheralFault};
use microsim_desc::Register;

use super::description::ModelledRegister;
use super::events::{self, event};
use super::pins::{Drives, Output, Shared};

const ASYNCSTROBE: u32 = 0x00;
const SYNCSTROBE: u32 = 0x01;
const ASYNCCH0: u32 = 0x02;
const ASYNCCH3: u32 = 0x05;
const SYNCCH0: u32 = 0x0A;
const SYNCCH1: u32 = 0x0B;
const ASYNCUSER0: u32 = 0x12;
const ASYNCUSER12: u32 = 0x1E;
const SYNCUSER0: u32 = 0x22;
const SYNCUSER1: u32 = 0x23;

const fn zeroed(name: &'static str, offset: u32) -> ModelledRegister {
    ModelledRegister { name, offset, reset: Some(0) }
}

/// The registers. Section 14.4.
pub const REGISTERS: &[ModelledRegister] = &[
    zeroed("ASYNCSTROBE", ASYNCSTROBE),
    zeroed("SYNCSTROBE", SYNCSTROBE),
    zeroed("ASYNCCH0", ASYNCCH0),
    zeroed("ASYNCCH1", 0x03),
    zeroed("ASYNCCH2", 0x04),
    zeroed("ASYNCCH3", ASYNCCH3),
    zeroed("SYNCCH0", SYNCCH0),
    zeroed("SYNCCH1", SYNCCH1),
    zeroed("ASYNCUSER0", ASYNCUSER0),
    zeroed("ASYNCUSER1", 0x13),
    zeroed("ASYNCUSER2", 0x14),
    zeroed("ASYNCUSER3", 0x15),
    zeroed("ASYNCUSER4", 0x16),
    zeroed("ASYNCUSER5", 0x17),
    zeroed("ASYNCUSER6", 0x18),
    zeroed("ASYNCUSER7", 0x19),
    zeroed("ASYNCUSER8", 0x1A),
    zeroed("ASYNCUSER9", 0x1B),
    zeroed("ASYNCUSER10", 0x1C),
    zeroed("ASYNCUSER11", 0x1D),
    zeroed("ASYNCUSER12", ASYNCUSER12),
    zeroed("SYNCUSER0", SYNCUSER0),
    zeroed("SYNCUSER1", SYNCUSER1),
];

/// The users, in the order of ASYNCUSER0 to ASYNCUSER12, SYNCUSER0 and
/// SYNCUSER1. Sections 14.5.5 and 14.5.6.
pub const USERS: [&str; 15] = [
    "TCB0",
    "ADC0",
    "CCL_LUT0EV0",
    "CCL_LUT1EV0",
    "CCL_LUT0EV1",
    "CCL_LUT1EV1",
    "TCD0_EV0",
    "TCD0_EV1",
    "EVOUT0",
    "EVOUT1",
    "EVOUT2",
    "TCB1",
    "ADC1",
    "TCA0",
    "USART0",
];

/// The users of synchronous channels alone are the last ones.
const FIRST_SYNCHRONOUS_USER: usize = 13;

/// The channels: the asynchronous ones, and then the synchronous ones.
const CHANNELS: usize = 6;
const FIRST_SYNCHRONOUS: usize = 4;

/// What a finding of a pin names as having noticed it.
const SEEN_BY: &str = "the event system";

/// What a channel has.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Source {
    Off,
    /// A pin, by its port of PORTA to PORTC and its bit.
    Pin(usize, u8),
    /// Another event, by its place in [`events::EVENTS`].
    Event(usize),
}

impl Source {
    /// What `value` selects for the channel `channel`, unless it is reserved.
    /// Sections 14.5.3 and 14.5.4.
    fn of(channel: usize, value: u8) -> Option<Source> {
        if value == 0 {
            return Some(Source::Off);
        }
        let named = |name| Some(Source::Event(event(name).expect("it is an event")));
        let pit = ["8192", "4096", "2048", "1024", "512", "256", "128", "64"];
        let pin = |port, from: u8| Some(Source::Pin(port, value - from));
        match (channel, value) {
            (0..4, 1..=9) => Some(Source::Event(match value {
                1 | 2 => event("CCL_LUT0")? + usize::from(value - 1),
                3 => event("AC0_OUT")?,
                4..=7 => event("TCD0_CMPBCLR")? + usize::from(value - 4),
                _ => event("RTC_OVF")? + usize::from(value - 8),
            })),
            (0, 0x0A..=0x11) => pin(0, 0x0A),
            (0, 0x12) => named("UPDI"),
            (0, 0x13) | (1 | 3, 0x12) | (2, 0x10 | 0x12) => named("AC1_OUT"),
            (0, 0x14) | (1 | 3, 0x13) | (2, 0x11) => named("AC2_OUT"),
            (1, 0x0A..=0x11) => pin(1, 0x0A),
            (2, 0x0A..=0x0F) => pin(2, 0x0A),
            (3, 0x0A..=0x11) => named(&format!("PIT_DIV{}", pit[usize::from(value - 0x0A)])),
            (4 | 5, 1) => named("TCB0"),
            (4 | 5, 2..=6) => Some(Source::Event(event("TCA0_OVF_LUNF")? + usize::from(value - 2))),
            (4, 0x07..=0x0C) => pin(2, 0x07),
            (4, 0x0D..=0x14) => pin(0, 0x0D),
            (4, 0x15) | (5, 0x10) => named("TCB1"),
            (5, 0x08..=0x0F) => pin(1, 0x08),
            _ => None,
        }
    }
}

/// The channel that a user with the setting `value` has. Sections 14.5.5 and
/// 14.5.6.
fn channel_of(value: u8) -> Option<usize> {
    match value {
        0 => None,
        1 | 2 => Some(FIRST_SYNCHRONOUS + usize::from(value - 1)),
        _ => Some(usize::from(value - 3)),
    }
}

/// The channels that have a register among `registers`, one bit each.
pub fn channels(registers: &[Register]) -> u8 {
    let bit = |register: &Register| match &register.name[..] {
        "ASYNCCH0" => 1,
        "ASYNCCH1" => 1 << 1,
        "ASYNCCH2" => 1 << 2,
        "ASYNCCH3" => 1 << 3,
        "SYNCCH0" => 1 << FIRST_SYNCHRONOUS,
        "SYNCCH1" => 1 << (FIRST_SYNCHRONOUS + 1),
        _ => 0,
    };
    registers.iter().map(bit).sum()
}

/// Where what a user gets goes.
#[derive(Clone, Debug)]
pub enum User {
    /// To the net of the peripheral.
    Net(DriverId),
    /// To a pin, by a port.
    Pin(Output),
    /// Nowhere yet.
    Unmodelled,
    /// Of a peripheral that the chip does not have.
    Missing,
}

/// What the event system is connected to.
#[derive(Clone, Debug)]
pub struct Wires {
    /// The channels that the chip has, one bit each.
    pub channels: u8,
    /// The pins of PORTA to PORTC.
    pub pins: [[Option<(NetId, InputId)>; 8]; 3],
    /// The nets of the events, by their places in [`events::EVENTS`].
    pub events: [Option<NetId>; events::EVENTS.len()],
    /// The users, in the order of [`USERS`].
    pub users: Vec<User>,
    /// The registers of the peripherals that generate events.
    pub generators: Vec<u16>,
}

/// The registers.
#[derive(Clone, Debug)]
pub struct Regs {
    base: u32,
    wires: Wires,
    channels: [u8; CHANNELS],
    users: [u8; USERS.len()],
    /// The channels that a strobe inverts, one bit each, and in which cycle.
    strobed: (u64, u8),
    /// What the two flip-flops of each synchronous channel have.
    flip_flops: [[bool; 2]; CHANNELS - FIRST_SYNCHRONOUS],
    /// The last cycle at which they took something in.
    clocked: u64,
    /// What each user got last.
    given: [Option<bool>; USERS.len()],
    /// The channels whose pin has a level that is no plain one, which has been
    /// reported.
    unclear: [bool; CHANNELS],
    /// The main clock stands still.
    asleep: bool,
}

pub type Evsys = Async<Regs>;

/// The event system at `base`.
pub fn new(base: u16, wires: Wires) -> Evsys {
    let regs = Regs {
        base: base.into(),
        wires,
        channels: [0; CHANNELS],
        users: [0; USERS.len()],
        strobed: (0, 0),
        flip_flops: [[false; 2]; 2],
        clocked: 0,
        given: [None; USERS.len()],
        unclear: [false; CHANNELS],
        asleep: false,
    };
    Async::new(regs, behaviour).between_edges()
}

/// Pass the events on.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        let is_early = cx.early();
        let now = cx.now();
        let is_busy = cx.access(|regs, bus| regs.route(is_early, bus));
        let mut waits: Vec<Wait<_>> = vec![cx.written()];
        waits.extend(cx.regs(|regs| regs.sources()).into_iter().map(|net| cx.changed(net)));
        if is_busy {
            waits.push(if is_early { cx.edge() } else { cx.until(now + 1) });
        }
        first(waits).await;
    }
}

impl Regs {
    fn source(&self, channel: usize) -> Source {
        let source = Source::of(channel, self.channels[channel]);
        source.expect("a write of a reserved setting faults")
    }

    /// The nets that the channels have.
    fn sources(&self) -> Vec<NetId> {
        let nets = (0..CHANNELS).filter_map(|channel| match self.source(channel) {
            Source::Off => None,
            Source::Pin(port, bit) => self.wires.pins[port][usize::from(bit)].map(|(net, _)| net),
            Source::Event(event) => self.wires.events[event],
        });
        nets.collect()
    }

    /// The level of what `channel` has, before the edge that is processed if
    /// `sampled`, and now if not.
    fn level(&mut self, channel: usize, sampled: bool, cx: &mut BusCx) -> bool {
        let (port, bit) = match self.source(channel) {
            Source::Off => return false,
            Source::Pin(port, bit) => (port, bit),
            Source::Event(event) => {
                let net = self.wires.events[event].expect("it is modelled");
                return cx.nets.level(net).bit() == Some(true);
            }
        };
        let setup = cx.shared::<Shared>().ports[port];
        if setup.disabled >> bit & 1 != 0 {
            return false;
        }
        let (net, input) = self.wires.pins[port][usize::from(bit)].expect("the package has it");
        let level = if sampled {
            cx.nets.reading_before(input, cx.clock.time_of_edge(cx.cycle))
        } else {
            cx.nets.reading(input)
        };
        if let Some(high) = level.bit() {
            self.unclear[channel] = false;
            return high != (setup.inverted >> bit & 1 != 0);
        }
        if !std::mem::replace(&mut self.unclear[channel], true)
            && let Some(finding) = Finding::unclear_input(level, net, cx.moment(), SEEN_BY)
        {
            cx.report(finding);
        }
        false
    }

    /// Give each user what its channel has, before the edge that comes if
    /// `is_early`. Whether there is something to do at the next edge.
    fn route(&mut self, is_early: bool, cx: &mut BusCx) -> bool {
        let cycle = if is_early { cx.cycle.saturating_sub(1) } else { cx.cycle };
        let is_clocked = !is_early && !self.asleep && self.clocked < cycle;
        if is_clocked {
            self.clocked = cycle;
        }
        let is_strobed = self.strobed.1 != 0 && self.strobed.0 == cycle;
        let strobed = if is_strobed { self.strobed.1 } else { 0 };
        let mut is_busy = is_strobed;
        let mut levels = [false; CHANNELS];
        for (channel, level) in levels.iter_mut().enumerate() {
            let live = self.level(channel, false, cx);
            *level = live;
            if channel >= FIRST_SYNCHRONOUS && matches!(self.source(channel), Source::Pin(..)) {
                let at = channel - FIRST_SYNCHRONOUS;
                if is_clocked {
                    let sample = self.level(channel, true, cx);
                    self.flip_flops[at] = [sample, self.flip_flops[at][0]];
                }
                let [first, second] = self.flip_flops[at];
                is_busy |= !self.asleep && (live != first || first != second);
                *level = second;
            }
            *level ^= strobed >> channel & 1 != 0;
        }
        for user in 0..USERS.len() {
            let level = channel_of(self.users[user]).is_some_and(|channel| levels[channel]);
            if self.given[user] == Some(level) {
                continue;
            }
            self.given[user] = Some(level);
            match &self.wires.users[user] {
                User::Net(driver) => {
                    cx.pass_on(*driver, if level { Drive::High } else { Drive::Low });
                }
                User::Pin(output) => output.drive(Drives::value(level), cx),
                User::Unmodelled | User::Missing => {}
            }
        }
        is_busy
    }

    /// Whether the chip has the channel `channel`.
    fn has(&self, channel: usize) -> bool {
        self.wires.channels >> channel & 1 != 0
    }

    /// Have `channel` get what `value` selects.
    fn channel_write(
        &mut self,
        channel: usize,
        value: u8,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match Source::of(channel, value) {
            None => {
                return Err(PeripheralFault::Undefined {
                    what: "a reserved event generator (EVSYS.ASYNCCHn or SYNCCHn)",
                });
            }
            Some(Source::Pin(port, bit)) if self.wires.pins[port][usize::from(bit)].is_none() => {
                return Err(PeripheralFault::Undefined {
                    what: "the event of a pin that the package does not have (EVSYS.ASYNCCHn or \
                           SYNCCHn)",
                });
            }
            Some(Source::Event(event)) if self.wires.events[event].is_none() => {
                return Err(if events::EVENTS[event] == "UPDI" {
                    PeripheralFault::Unmodelled { what: "the event of UPDI (EVSYS.ASYNCCH0)" }
                } else {
                    PeripheralFault::Undefined {
                        what: "the event of a peripheral that the chip does not have \
                               (EVSYS.ASYNCCHn or SYNCCHn)",
                    }
                });
            }
            Some(_) => {}
        }
        self.channels[channel] = value;
        if let Some(at) = channel.checked_sub(FIRST_SYNCHRONOUS) {
            self.flip_flops[at] = [self.level(channel, false, cx); 2];
        }
        let used = (0..CHANNELS).fold(0, |used, channel| match self.source(channel) {
            Source::Event(event) => used | 1 << event,
            _ => used,
        });
        for &generator in &self.wires.generators {
            cx.peripheral_signal(generator.into(), events::used(used));
        }
        Ok(())
    }

    /// Have `user` get the channel that `value` selects.
    fn user_write(&mut self, user: usize, value: u8) -> Result<(), PeripheralFault> {
        let last = if user < FIRST_SYNCHRONOUS_USER { 6 } else { 2 };
        let is_there = channel_of(value).is_none_or(|channel| self.has(channel));
        if value > last || !is_there {
            return Err(PeripheralFault::Undefined {
                what: "a reserved event channel (EVSYS.ASYNCUSERn or SYNCUSERn)",
            });
        }
        if value != 0 && matches!(self.wires.users[user], User::Missing) {
            return Err(PeripheralFault::Undefined {
                what: "a channel for a peripheral that the chip does not have (EVSYS.ASYNCUSERn)",
            });
        }
        if value != 0 && matches!(self.wires.users[user], User::Unmodelled) {
            return Err(PeripheralFault::Unmodelled {
                what: "events for a peripheral that does not take them yet (EVSYS.ASYNCUSERn or \
                       SYNCUSERn)",
            });
        }
        self.users[user] = value;
        Ok(())
    }

    /// Invert the channels `channels` for a cycle.
    fn strobe(&mut self, channels: u8, cx: &BusCx) {
        let others = if self.strobed.0 == cx.cycle { self.strobed.1 } else { 0 };
        self.strobed = (cx.cycle, others | channels & self.wires.channels);
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        let value = match addr - self.base {
            // The strobes are over by the next cycle.
            ASYNCSTROBE | SYNCSTROBE => 0,
            offset @ ASYNCCH0..=ASYNCCH3 => self.channels[(offset - ASYNCCH0) as usize],
            offset @ SYNCCH0..=SYNCCH1 => {
                self.channels[FIRST_SYNCHRONOUS + (offset - SYNCCH0) as usize]
            }
            offset @ ASYNCUSER0..=ASYNCUSER12 => self.users[(offset - ASYNCUSER0) as usize],
            offset @ SYNCUSER0..=SYNCUSER1 => {
                self.users[FIRST_SYNCHRONOUS_USER + (offset - SYNCUSER0) as usize]
            }
            _ => return Err(PeripheralFault::BadDataAddress { addr }),
        };
        Ok(value.into())
    }

    fn write(
        &mut self,
        addr: u32,
        _: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let value = value as u8;
        match addr - self.base {
            ASYNCSTROBE => self.strobe(value & 0b1111, cx),
            SYNCSTROBE => self.strobe((value & 0b11) << FIRST_SYNCHRONOUS, cx),
            offset @ ASYNCCH0..=ASYNCCH3 => {
                self.channel_write((offset - ASYNCCH0) as usize, value, cx)?;
            }
            offset @ SYNCCH0..=SYNCCH1 => {
                let channel = FIRST_SYNCHRONOUS + (offset - SYNCCH0) as usize;
                self.channel_write(channel, value, cx)?;
            }
            offset @ ASYNCUSER0..=ASYNCUSER12 => {
                self.user_write((offset - ASYNCUSER0) as usize, value)?;
            }
            offset @ SYNCUSER0..=SYNCUSER1 => {
                let user = FIRST_SYNCHRONOUS_USER + (offset - SYNCUSER0) as usize;
                self.user_write(user, value)?;
            }
            _ => return Err(PeripheralFault::BadDataAddress { addr }),
        }
        Ok(())
    }
}

impl Registers for Regs {
    /// A port has changed what it does to its inputs.
    fn signal(&mut self, _: Signal, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }

    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        self.asleep = mode.is_some();
        Ok(true)
    }

    fn reset(&mut self, initial: &Self, _: Reset, _: &mut BusCx) {
        self.clone_from(initial);
    }
}

#[cfg(test)]
mod tests;
