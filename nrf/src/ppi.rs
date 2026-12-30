//! PPI, the programmable peripheral interconnect.
//!
//! 4413_417 v1.11 section 6.16. A channel has the address of an event's
//! register, its EEP, and those of two tasks', its TEP and its FORK's. While
//! the channel is enabled, the event triggers the tasks. Channels 20 to 31 have
//! fixed events and tasks, and a FORK that firmware sets.
//!
//! # Timing
//!
//! "On each PPI channel, the signals are synchronized to the 16 MHz clock": the
//! tasks follow at its next edge after the event, which is a whole period later
//! for an event at an edge. That is 1 to 4 cycles of the 64 MHz clock.
//!
//! An event counts for the channels that are enabled when it is generated.
//!
//! # What is a fault
//!
//! An enabled channel with an EEP or a TEP that is neither 0 nor the address of
//! an event or a task, as nothing says what it does. So is one from an event
//! that the peripheral's model never generates, and a channel that
//! triggers a task without a model: the peripheral that has the task names it.

use std::collections::{BTreeMap, BTreeSet};

use microsim_core::peripheral::task::Cx;
use microsim_core::peripheral::{BusCx, Signal};
use microsim_core::sim::first;
use microsim_desc::Peripheral as Description;

use crate::Shared;
use crate::interface::{Block, Io, Model, Refused, TASK};

/// The signal that tells the PPI of an event, the one whose register is at the
/// address in the first word of its data.
pub(crate) const EVENT: u32 = 2;

/// The cycles of the 64 MHz clock in a period of the 16 MHz one.
const PERIOD: u64 = 4;

const CHANNELS: usize = 32;
/// The channels whose EEP and TEP firmware sets.
const PROGRAMMABLE: usize = 20;
const GROUPS: usize = 6;

const CHEN: u32 = 0x500;
const CHENSET: u32 = 0x504;
const CHENCLR: u32 = 0x508;
/// CH[0].EEP. CH[0].TEP and the other channels follow.
const CH: u32 = 0x510;
const CH_END: u32 = CH + 8 * PROGRAMMABLE as u32;
const CHG: u32 = 0x800;
const CHG_END: u32 = CHG + 4 * GROUPS as u32;
/// FORK[0].TEP.
const FORK: u32 = 0x910;
const FORK_END: u32 = FORK + 4 * CHANNELS as u32;

/// Table 29: channels 20 to 31, each with its event and its task.
const FIXED: [[(&str, &str); 2]; CHANNELS - PROGRAMMABLE] = [
    [("TIMER0", "EVENTS_COMPARE0"), ("RADIO", "TASKS_TXEN")],
    [("TIMER0", "EVENTS_COMPARE0"), ("RADIO", "TASKS_RXEN")],
    [("TIMER0", "EVENTS_COMPARE1"), ("RADIO", "TASKS_DISABLE")],
    [("RADIO", "EVENTS_BCMATCH"), ("AAR", "TASKS_START")],
    [("RADIO", "EVENTS_READY"), ("CCM", "TASKS_KSGEN")],
    [("RADIO", "EVENTS_ADDRESS"), ("CCM", "TASKS_CRYPT")],
    [("RADIO", "EVENTS_ADDRESS"), ("TIMER0", "TASKS_CAPTURE1")],
    [("RADIO", "EVENTS_END"), ("TIMER0", "TASKS_CAPTURE2")],
    [("RTC0", "EVENTS_COMPARE0"), ("RADIO", "TASKS_TXEN")],
    [("RTC0", "EVENTS_COMPARE0"), ("RADIO", "TASKS_RXEN")],
    [("RTC0", "EVENTS_COMPARE0"), ("TIMER0", "TASKS_CLEAR")],
    [("RTC0", "EVENTS_COMPARE0"), ("TIMER0", "TASKS_START")],
];

/// Events, by the addresses of their registers.
#[derive(Clone, Default)]
pub(crate) struct Events {
    /// Those that an enabled channel waits for. The peripherals tell the PPI of
    /// these alone.
    connected: BTreeSet<u32>,
    /// Those that their peripherals' models never generate.
    pub silent: BTreeSet<u32>,
}

/// Tell the PPI at `ppi` of the event at `address`, if a channel waits for it.
pub(crate) fn event_tell(ppi: u32, address: u32, bus: &mut BusCx) {
    if bus.shared::<Shared>().events.connected.contains(&address) {
        bus.peripheral_signal(ppi, Signal { number: EVENT, data: [address, 0] });
    }
}

#[derive(Clone, Copy, Default)]
struct Channel {
    event: u32,
    task: u32,
    fork: u32,
}

#[derive(Clone)]
pub(crate) struct Ppi {
    base: u32,
    /// The addresses of the chip's events and tasks.
    events: BTreeSet<u32>,
    tasks: BTreeSet<u32>,
    channels: [Channel; CHANNELS],
    /// CHEN.
    enabled: u32,
    /// CHG[n], the channels of each group.
    groups: [u32; GROUPS],
    /// The channels whose event has come, by the cycle at which their tasks
    /// follow.
    due: BTreeMap<u64, u32>,
}

impl Ppi {
    /// The PPI at `base` of a chip with `peripherals`. The error is the name of
    /// a register that a fixed channel needs and that the chip does not have.
    pub fn new(base: u32, peripherals: &[Description]) -> Result<Ppi, String> {
        let registers = || peripherals.iter().flat_map(|peripheral| &peripheral.registers);
        let all = |prefix: &str| {
            let named = registers().filter(|register| register.name.starts_with(prefix));
            named.map(|register| register.address).collect()
        };
        let find = |(peripheral, name): (&str, &str)| {
            let of = peripherals.iter().find(|other| other.name == peripheral);
            let register = of.and_then(|of| of.registers.iter().find(|other| other.name == name));
            let register = register.ok_or_else(|| format!("{peripheral}.{name}"))?;
            Ok::<u32, String>(register.address)
        };
        let mut channels = [Channel::default(); CHANNELS];
        for (channel, [event, task]) in channels[PROGRAMMABLE..].iter_mut().zip(FIXED) {
            *channel = Channel { event: find(event)?, task: find(task)?, fork: 0 };
        }
        Ok(Ppi {
            base,
            events: all("EVENTS_"),
            tasks: all("TASKS_"),
            channels,
            enabled: 0,
            groups: [0; GROUPS],
            due: BTreeMap::new(),
        })
    }

    /// The channels of `set`, a bit for each.
    fn channels_of(&self, set: u32) -> impl Iterator<Item = Channel> + '_ {
        let channels = self.channels.iter().enumerate();
        channels.filter(move |&(n, _)| set & 1 << n != 0).map(|(_, &channel)| channel)
    }

    /// Something of the channels has changed: check those that are enabled, and
    /// have the peripherals know which events they wait for.
    fn connect(&self, io: &mut Io) -> Result<(), Refused> {
        let mut connected = BTreeSet::new();
        for Channel { event, task, fork } in self.channels_of(self.enabled) {
            if event != 0 && !self.events.contains(&event) {
                return Err(Refused::Undefined("an enabled channel whose EEP is not an event"));
            }
            if [task, fork].iter().any(|&task| task != 0 && !self.tasks.contains(&task)) {
                return Err(Refused::Undefined("an enabled channel whose TEP is not a task"));
            }
            if event != 0 {
                connected.insert(event);
            }
        }
        let events = &io.bus.shared::<Shared>().events;
        if !connected.is_disjoint(&events.silent) {
            return Err(Refused::Unmodelled("a channel from an event without a model"));
        }
        if events.connected != connected {
            io.bus.shared_mut::<Shared>().events.connected = connected;
        }
        Ok(())
    }

    /// Trigger the tasks that are due by now.
    ///
    /// A task that several channels trigger at once is triggered once. Of the
    /// PPI's own tasks at the same time, "the CHG[m].EN on that channel has
    /// priority" over a CHG[n].DIS, so those that disable come first.
    fn trigger(&mut self, io: &mut Io) -> Result<(), Refused> {
        let mut tasks = BTreeSet::new();
        while let Some(entry) = self.due.first_entry()
            && *entry.key() <= io.bus.cycle
        {
            let set = entry.remove();
            tasks.extend(self.channels_of(set).flat_map(|channel| [channel.task, channel.fork]));
        }
        tasks.remove(&0);
        let own = |task: &u32| (self.base..self.base + CHEN).contains(task);
        let (mut own, others): (Vec<u32>, Vec<u32>) = tasks.into_iter().partition(own);
        own.iter_mut().for_each(|task| *task -= self.base);
        own.sort_by_key(|task| is_enable(*task));
        for task in own {
            self.task(task, io)?;
        }
        for task in others {
            io.bus.peripheral_signal(task, Signal { number: TASK, data: [task, 0] });
        }
        Ok(())
    }
}

/// Whether the task at `task` is a CHG[n].EN, and not a CHG[n].DIS.
fn is_enable(task: u32) -> bool {
    task.is_multiple_of(8)
}

impl Model for Ppi {
    fn task(&mut self, task: u32, io: &mut Io) -> Result<(), Refused> {
        let group = self.groups[task as usize / 8];
        if is_enable(task) {
            self.enabled |= group;
        } else {
            self.enabled &= !group;
        }
        self.connect(io)
    }

    fn event(&mut self, event: u32, io: &mut Io) {
        let mut set = 0;
        for (n, channel) in self.channels.iter().enumerate() {
            if self.enabled & 1 << n != 0 && channel.event == event {
                set |= 1 << n;
            }
        }
        let edge = (io.bus.cycle / PERIOD + 1) * PERIOD;
        *self.due.entry(edge).or_default() |= set;
    }

    fn read(&mut self, offset: u32, _: &mut Io) -> Result<u32, Refused> {
        Ok(match offset {
            CHEN | CHENSET | CHENCLR => self.enabled,
            CH..CH_END => {
                let channel = &self.channels[(offset - CH) as usize / 8];
                if offset.is_multiple_of(8) { channel.event } else { channel.task }
            }
            CHG..CHG_END => self.groups[(offset - CHG) as usize / 4],
            FORK..FORK_END => self.channels[(offset - FORK) as usize / 4].fork,
            _ => return Err(Refused::NoModel),
        })
    }

    fn write(&mut self, offset: u32, value: u32, io: &mut Io) -> Result<(), Refused> {
        match offset {
            CHEN => self.enabled = value,
            CHENSET => self.enabled |= value,
            CHENCLR => self.enabled &= !value,
            CH..CH_END => {
                let channel = &mut self.channels[(offset - CH) as usize / 8];
                *(if offset.is_multiple_of(8) { &mut channel.event } else { &mut channel.task }) =
                    value;
            }
            CHG..CHG_END => self.groups[(offset - CHG) as usize / 4] = value,
            FORK..FORK_END => self.channels[(offset - FORK) as usize / 4].fork = value,
            _ => return Err(Refused::NoModel),
        }
        self.connect(io)
    }
}

/// Trigger the tasks of the channels as they are due.
pub(crate) async fn run(cx: Cx<Block<Ppi>>) {
    loop {
        cx.access(|ppi, bus| ppi.drive(bus, Ppi::trigger));
        match cx.regs(|ppi| ppi.model.due.keys().next().copied()) {
            Some(cycle) => drop(first([cx.until(cycle), cx.written()]).await),
            None => cx.written().await,
        }
    }
}
