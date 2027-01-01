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
//!
//! # The tinyAVR 2-series
//!
//! Each of its six channels has two parts: DS40002234B section 15.3.2.5. The
//! synchronous one has an event without a clock, or with that of the RTC, from
//! two flip-flops. The user then acts two to three cycles after the event,
//! which is taken to be the delay that the section gives. A user takes one of
//! the two, and a TCB both, as its single-shot mode can go without a clock. An
//! event output takes its pin as soon as it has a channel, with no bit of
//! PORTMUX for that.
// TODO: measure on an ATtiny1614 how long a pin's event takes on a synchronous
// channel, and whether EVOUT needs DIR.

use microsim_core::peripheral::task::{Async, Cx, Registers, Wait};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Signal, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::{Drive, DriverId, InputId, NetId};
use microsim_core::{Finding, PeripheralFault};
use microsim_desc::Register;

use super::description::{ModelledRegister, Series};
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

/// Those of the 2-series. DS40002234B section 15.4.
const SWEVENTA: u32 = 0x00;
const CHANNEL0: u32 = 0x10;
const CHANNEL5: u32 = 0x15;
const USER0: u32 = 0x20;
const USER19: u32 = 0x33;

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

/// The registers of the event system of the tinyAVR 2-series. DS40002234B
/// section 15.4.
pub const ROUTED: &[ModelledRegister] = &[
    zeroed("SWEVENTA", SWEVENTA),
    zeroed("CHANNEL0", CHANNEL0),
    zeroed("CHANNEL1", 0x11),
    zeroed("CHANNEL2", 0x12),
    zeroed("CHANNEL3", 0x13),
    zeroed("CHANNEL4", 0x14),
    zeroed("CHANNEL5", CHANNEL5),
    zeroed("USERCCLLUT0A", USER0),
    zeroed("USERCCLLUT0B", 0x21),
    zeroed("USERCCLLUT1A", 0x22),
    zeroed("USERCCLLUT1B", 0x23),
    zeroed("USERCCLLUT2A", 0x24),
    zeroed("USERCCLLUT2B", 0x25),
    zeroed("USERCCLLUT3A", 0x26),
    zeroed("USERCCLLUT3B", 0x27),
    zeroed("USERADC0START", 0x28),
    zeroed("USEREVSYSEVOUTA", 0x29),
    zeroed("USEREVSYSEVOUTB", 0x2A),
    zeroed("USEREVSYSEVOUTC", 0x2B),
    zeroed("USERUSART0IRDA", 0x2C),
    zeroed("USERUSART1IRDA", 0x2D),
    zeroed("USERTCA0CNTA", 0x2E),
    zeroed("USERTCA0CNTB", 0x2F),
    zeroed("USERTCB0CAPT", 0x30),
    zeroed("USERTCB0COUNT", 0x31),
    zeroed("USERTCB1CAPT", 0x32),
    zeroed("USERTCB1COUNT", USER19),
];

/// The users, in the order of ASYNCUSER0 to ASYNCUSER12, SYNCUSER0 and
/// SYNCUSER1. Sections 14.5.5 and 14.5.6.
const USERS: [&str; 15] = [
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

/// The users of the 2-series, in the order of DS80000902F section 3.1.1.
const ROUTED_USERS: [&str; 20] = [
    "CCL_LUT0EV0",
    "CCL_LUT0EV1",
    "CCL_LUT1EV0",
    "CCL_LUT1EV1",
    "CCL_LUT2EV0",
    "CCL_LUT2EV1",
    "CCL_LUT3EV0",
    "CCL_LUT3EV1",
    "ADC0",
    "EVOUTA",
    "EVOUTB",
    "EVOUTC",
    "USART0",
    "USART1",
    "TCA0",
    "TCA0_CNTB",
    "TCB0",
    "TCB0_COUNT",
    "TCB1",
    "TCB1_COUNT",
];

/// Those that take the synchronous part of a channel: DS40002234B section
/// 15.5.3.
const FIRST_SYNCHRONOUS_ROUTED: usize = 12;

/// The most users of a chip.
const MOST_USERS: usize = ROUTED_USERS.len();

/// The channels. Those of the 0- and 1-series are the asynchronous ones, and
/// then the synchronous ones.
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

/// What `name` is as a source.
fn named(name: &str) -> Option<Source> {
    Some(Source::Event(event(name).expect("it is an event")))
}

const PIT: [&str; 8] = ["8192", "4096", "2048", "1024", "512", "256", "128", "64"];

impl Source {
    /// What `value` selects for the channel `channel`, unless it is reserved.
    /// Sections 14.5.3 and 14.5.4.
    fn of(channel: usize, value: u8) -> Option<Source> {
        if value == 0 {
            return Some(Source::Off);
        }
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
            (3, 0x0A..=0x11) => named(&format!("PIT_DIV{}", PIT[usize::from(value - 0x0A)])),
            (4 | 5, 1) => named("TCB0"),
            (4 | 5, 2..=6) => Some(Source::Event(event("TCA0_OVF_LUNF")? + usize::from(value - 2))),
            (4, 0x07..=0x0C) => pin(2, 0x07),
            (4, 0x0D..=0x14) => pin(0, 0x0D),
            (4, 0x15) | (5, 0x10) => named("TCB1"),
            (5, 0x08..=0x0F) => pin(1, 0x08),
            _ => None,
        }
    }

    /// The same of a chip of the 2-series. DS40002234B section 15.5.2.
    fn routed(channel: usize, value: u8) -> Option<Source> {
        let first_port = [0, 2, 1][channel / 2];
        let second_port = [1, 0, 2][channel / 2];
        match value {
            0x00 => Some(Source::Off),
            0x01 => named("UPDI"),
            0x06 => named("RTC_OVF"),
            0x07 => named("RTC_CMP"),
            0x08..=0x0B => {
                let division = usize::from(value - 0x08) + 4 * (channel % 2);
                named(&format!("PIT_DIV{}", PIT[division]))
            }
            0x10..=0x13 => named(&format!("CCL_LUT{}", value - 0x10)),
            0x20 => named("AC0_OUT"),
            0x24 => named("ADC0_RES"),
            0x25 => named("ADC0_SAMP"),
            0x26 => named("ADC0_WCMP"),
            0x40..=0x47 => Some(Source::Pin(first_port, value - 0x40)),
            0x48..=0x4F => Some(Source::Pin(second_port, value - 0x48)),
            0x60 => named("USART0_XCK"),
            0x61 => named("USART1_XCK"),
            0x68 => named("SPI0_SCK"),
            0x80 => named("TCA0_OVF_LUNF"),
            0x81 => named("TCA0_HUNF"),
            0x84..=0x86 => named(&format!("TCA0_CMP{}", value - 0x84)),
            0xA0 => named("TCB0"),
            0xA1 => named("TCB0_OVF"),
            0xA2 => named("TCB1"),
            0xA3 => named("TCB1_OVF"),
            _ => None,
        }
    }

    /// Whether it changes at other times than at the edges of CLK_PER, by the
    /// table of DS40002234B section 15.5.2.
    fn is_asynchronous(self) -> bool {
        match self {
            Source::Off => false,
            Source::Pin(..) => true,
            Source::Event(event) => {
                let owner = events::EVENTS[event].split('_').next();
                matches!(owner, Some("RTC" | "PIT" | "CCL" | "AC0"))
            }
        }
    }
}

/// The channel that a user of the 0- and 1-series with the setting `value` has.
/// Sections 14.5.5 and 14.5.6.
fn channel_of(value: u8) -> Option<usize> {
    match value {
        0 => None,
        1 | 2 => Some(FIRST_SYNCHRONOUS + usize::from(value - 1)),
        _ => Some(usize::from(value - 3)),
    }
}

/// What a register is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Place {
    /// It strobes the channels from that one on.
    Strobe(usize),
    Channel(usize),
    User(usize),
}

/// The users of a chip of `series`, in the order of their registers.
pub fn users(series: Series) -> &'static [&'static str] {
    match series {
        Series::ZeroAndOne => &USERS,
        Series::Two => &ROUTED_USERS,
    }
}

/// The channels that have a register among `registers`, one bit each.
pub fn channels(registers: &[Register]) -> u8 {
    let bit = |register: &Register| match &register.name[..] {
        "ASYNCCH0" | "CHANNEL0" => 1,
        "ASYNCCH1" | "CHANNEL1" => 1 << 1,
        "ASYNCCH2" | "CHANNEL2" => 1 << 2,
        "ASYNCCH3" | "CHANNEL3" => 1 << 3,
        "SYNCCH0" | "CHANNEL4" => 1 << FIRST_SYNCHRONOUS,
        "SYNCCH1" | "CHANNEL5" => 1 << (FIRST_SYNCHRONOUS + 1),
        _ => 0,
    };
    registers.iter().map(bit).sum()
}

/// Where what a user gets goes.
#[derive(Clone, Debug)]
pub enum User {
    /// To the net of the peripheral.
    Net(DriverId),
    /// To the first, and without a synchroniser to the second.
    Both(DriverId, DriverId),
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
    pub series: Series,
    /// The channels that the chip has, one bit each.
    pub channels: u8,
    /// The pins of PORTA to PORTC.
    pub pins: [[Option<(NetId, InputId)>; 8]; 3],
    /// The nets of the events, by their places in [`events::EVENTS`].
    pub events: [Option<NetId>; events::EVENTS.len()],
    /// The users, in the order of [`users`].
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
    /// What they select.
    selected: [Source; CHANNELS],
    users: [u8; MOST_USERS],
    /// The channels that a strobe inverts, one bit each, and in which cycle.
    strobed: (u64, u8),
    /// What the two flip-flops of each channel have, if it uses them.
    flip_flops: [[bool; 2]; CHANNELS],
    /// The last cycle at which they took something in.
    clocked: u64,
    /// What each user got last, and without a synchroniser.
    given: [Option<[bool; 2]>; MOST_USERS],
    /// The channels whose pin has a level that is no plain one, which has been
    /// reported.
    unclear: [bool; CHANNELS],
    /// The users that have got a channel, or lost it, since they were given
    /// something.
    switched: [bool; MOST_USERS],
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
        selected: [Source::Off; CHANNELS],
        users: [0; MOST_USERS],
        strobed: (0, 0),
        flip_flops: [[false; 2]; CHANNELS],
        clocked: 0,
        given: [None; MOST_USERS],
        unclear: [false; CHANNELS],
        switched: [false; MOST_USERS],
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
    /// What `value` selects for the channel `channel`, unless it is reserved.
    fn source_of(&self, channel: usize, value: u8) -> Option<Source> {
        match self.wires.series {
            Series::ZeroAndOne => Source::of(channel, value),
            Series::Two => Source::routed(channel, value),
        }
    }

    /// The channel that `value` selects for `user`, if it does, and whether it
    /// takes the synchronous part of it. None if it is reserved.
    fn channel_of(&self, user: usize, value: u8) -> Option<Option<(usize, bool)>> {
        let (channel, is_synchronous) = match self.wires.series {
            Series::ZeroAndOne => {
                let last = if user < FIRST_SYNCHRONOUS_USER { 6 } else { 2 };
                let channel = channel_of(value).filter(|_| value <= last);
                (channel, channel.is_some_and(|channel| channel >= FIRST_SYNCHRONOUS))
            }
            Series::Two => {
                let channel = value.checked_sub(1).map(usize::from);
                (channel, user >= FIRST_SYNCHRONOUS_ROUTED)
            }
        };
        match channel {
            None if value == 0 => Some(None),
            Some(channel) if channel < CHANNELS && self.has(channel) => {
                Some(Some((channel, is_synchronous)))
            }
            _ => None,
        }
    }

    /// Whether the channel `channel` has its source through the flip-flops for
    /// the users that take it synchronously.
    fn is_synchronised(&self, channel: usize) -> bool {
        match self.wires.series {
            Series::ZeroAndOne => {
                channel >= FIRST_SYNCHRONOUS && matches!(self.selected[channel], Source::Pin(..))
            }
            Series::Two => self.selected[channel].is_asynchronous(),
        }
    }

    /// What the register at `offset` is.
    fn place(&self, offset: u32) -> Option<Place> {
        let after = |first: u32, other: usize| other + (offset - first) as usize;
        Some(match (self.wires.series, offset) {
            (Series::ZeroAndOne, ASYNCSTROBE) | (Series::Two, SWEVENTA) => Place::Strobe(0),
            (Series::ZeroAndOne, SYNCSTROBE) => Place::Strobe(FIRST_SYNCHRONOUS),
            (Series::ZeroAndOne, ASYNCCH0..=ASYNCCH3) => Place::Channel(after(ASYNCCH0, 0)),
            (Series::ZeroAndOne, SYNCCH0..=SYNCCH1) => {
                Place::Channel(after(SYNCCH0, FIRST_SYNCHRONOUS))
            }
            (Series::ZeroAndOne, ASYNCUSER0..=ASYNCUSER12) => Place::User(after(ASYNCUSER0, 0)),
            (Series::ZeroAndOne, SYNCUSER0..=SYNCUSER1) => {
                Place::User(after(SYNCUSER0, FIRST_SYNCHRONOUS_USER))
            }
            (Series::Two, CHANNEL0..=CHANNEL5) => Place::Channel(after(CHANNEL0, 0)),
            (Series::Two, USER0..=USER19) => Place::User(after(USER0, 0)),
            _ => return None,
        })
    }

    /// The nets that the channels have.
    fn sources(&self) -> Vec<NetId> {
        let nets = (0..CHANNELS).filter_map(|channel| match self.selected[channel] {
            Source::Off => None,
            Source::Pin(port, bit) => self.wires.pins[port][usize::from(bit)].map(|(net, _)| net),
            Source::Event(event) => self.wires.events[event],
        });
        nets.collect()
    }

    /// The level of what `channel` has, before the edge that is processed if
    /// `sampled`, and now if not.
    fn level(&mut self, channel: usize, sampled: bool, cx: &mut BusCx) -> bool {
        let (port, bit) = match self.selected[channel] {
            Source::Off => return false,
            Source::Pin(port, bit) => (port, bit),
            Source::Event(event) => {
                let net = self.wires.events[event].expect("it is modelled");
                let level = if sampled {
                    cx.nets.level_before(net, cx.clock.time_of_edge(cx.cycle))
                } else {
                    cx.nets.level(net)
                };
                return level.bit() == Some(true);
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
        // Of each channel, what the synchronous and the asynchronous users get.
        let mut levels = [[false; 2]; CHANNELS];
        for (channel, levels) in levels.iter_mut().enumerate() {
            let live = self.level(channel, false, cx);
            *levels = [live; 2];
            if self.is_synchronised(channel) {
                if is_clocked {
                    let sample = self.level(channel, true, cx);
                    self.flip_flops[channel] = [sample, self.flip_flops[channel][0]];
                }
                let [first, second] = self.flip_flops[channel];
                is_busy |= !self.asleep && (live != first || first != second);
                levels[0] = second;
            }
            let is_strobed = strobed >> channel & 1 != 0;
            *levels = levels.map(|level| level != is_strobed);
        }
        for user in 0..self.wires.users.len() {
            let channel = self.channel_of(user, self.users[user]).flatten();
            let given = channel.map_or([false; 2], |(channel, is_synchronous)| {
                let [synchronous, asynchronous] = levels[channel];
                [if is_synchronous { synchronous } else { asynchronous }, asynchronous]
            });
            // An event output of the 2-series has no bit of PORTMUX that gives
            // it its pin.
            let is_off = channel.is_none() && self.wires.series == Series::Two;
            if self.given[user] == Some(given) && !self.switched[user] {
                continue;
            }
            (self.given[user], self.switched[user]) = (Some(given), false);
            let [level, asynchronous] = given;
            let drive = |level| if level { Drive::High } else { Drive::Low };
            match &self.wires.users[user] {
                User::Net(driver) => cx.pass_on(*driver, drive(level)),
                User::Both(driver, other) => {
                    cx.pass_on(*driver, drive(level));
                    cx.pass_on(*other, drive(asynchronous));
                }
                User::Pin(output) => {
                    let drives = if is_off { Drives::default() } else { Drives::value(level) };
                    output.drive(drives, cx);
                }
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
        let source = self.source_of(channel, value);
        match source {
            None => {
                return Err(PeripheralFault::Undefined {
                    what: "a reserved event generator of a channel",
                });
            }
            Some(Source::Pin(port, bit)) if self.wires.pins[port][usize::from(bit)].is_none() => {
                return Err(PeripheralFault::Undefined {
                    what: "the event of a pin that the package does not have",
                });
            }
            Some(Source::Event(event)) if self.wires.events[event].is_none() => {
                return Err(match events::EVENTS[event] {
                    "UPDI" => PeripheralFault::Unmodelled { what: "the event of UPDI" },
                    "ADC0_RES" | "ADC0_SAMP" | "ADC0_WCMP" => {
                        PeripheralFault::Unmodelled { what: "an event of the ADC" }
                    }
                    _ => PeripheralFault::Undefined {
                        what: "the event of a peripheral that the chip does not have",
                    },
                });
            }
            Some(_) => {}
        }
        self.channels[channel] = value;
        self.selected[channel] = source.unwrap_or(Source::Off);
        self.flip_flops[channel] = [self.level(channel, false, cx); 2];
        let used = (0..CHANNELS).fold(0, |used, channel| match self.selected[channel] {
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
        if user >= self.wires.users.len() || self.channel_of(user, value).is_none() {
            return Err(PeripheralFault::Undefined { what: "a reserved event channel of a user" });
        }
        if value != 0 && matches!(self.wires.users[user], User::Missing) {
            return Err(PeripheralFault::Undefined {
                what: "a channel for a peripheral that the chip does not have",
            });
        }
        if value != 0 && matches!(self.wires.users[user], User::Unmodelled) {
            return Err(PeripheralFault::Unmodelled {
                what: "events for a peripheral that does not take them yet",
            });
        }
        self.switched[user] = self.users[user] != value;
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
        let value = match self.place(addr - self.base) {
            // The strobes are over by the next cycle.
            Some(Place::Strobe(_)) => 0,
            Some(Place::Channel(channel)) => self.channels[channel],
            Some(Place::User(user)) => self.users[user],
            None => return Err(PeripheralFault::BadDataAddress { addr }),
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
        match self.place(addr - self.base) {
            Some(Place::Strobe(0)) if self.wires.series == Series::Two => self.strobe(value, cx),
            Some(Place::Strobe(0)) => self.strobe(value & 0b1111, cx),
            Some(Place::Strobe(first)) => self.strobe((value & 0b11) << first, cx),
            Some(Place::Channel(channel)) => self.channel_write(channel, value, cx)?,
            Some(Place::User(user)) => self.user_write(user, value)?,
            None => return Err(PeripheralFault::BadDataAddress { addr }),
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
#[cfg(test)]
mod two_tests;
