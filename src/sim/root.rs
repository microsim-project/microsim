//! The simulation root: it owns the timeline, the nets, the clocks and all
//! devices.
//!
//! # How a device runs
//!
//! A device never changes shared state directly. When it is woken it gets a
//! read-only view of the nets and clocks and appends [`Effect`]s to a list.
//! The root wakes every device that has something to do at an instant, and
//! only then applies what they asked for. Two devices woken at the same
//! instant therefore cannot see each other's changes, and the order in
//! which they run does not matter.
//!
//! Applying effects can change a net that another device watches. That
//! device is then woken at the same instant, and so on until nothing is
//! left to do: only then does time move on. Each such round is what VHDL
//! calls a delta cycle.
//!
//! A stimulus scheduled from outside for some instant is applied before the
//! devices of that instant run, so they see it.
//!
//! # Waiting
//!
//! A device waits for an edge of a clock, not for a time. The root turns
//! the edge into one event on the queue, and moves that event if the
//! clock's frequency changes.
//!
//! # CPUs
//!
//! A device that executes code is "active": it has its own position on the
//! timeline and is given the root to work with while it executes, because a
//! bus access has to see the world as it is at that moment and act on it
//! before the next instruction.
//!
//! With more than one CPU, the one that is furthest behind runs next, up to
//! the time of the next one. Its last instruction may overshoot that by a
//! few cycles, and the other CPU then sees those few cycles of its effects
//! early.
// TODO: bound or remove that overshoot before two CPUs talk to each other.

use std::any::Any;
use std::cell::{Ref, RefCell, RefMut};
use std::marker::PhantomData;
use std::rc::Rc;

use super::net::{Drive, DriverId, NetId, Nets};
use super::{Clock, EventId, Scheduler, Time};
use crate::fault::Fault;

/// Rounds at one instant before the simulation is declared stuck.
const MAX_DELTA_CYCLES: u32 = 10_000;

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct ClockId(u32);

impl ClockId {
    /// Find this clock among the simulation's clocks.
    pub fn of(self, clocks: &[Clock]) -> &Clock {
        &clocks[self.0 as usize]
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct DeviceId(u32);

/// A typed reference to a device in the simulation.
pub struct Id<T> {
    device: DeviceId,
    marker: PhantomData<fn() -> T>,
}

impl<T> Clone for Id<T> {
    fn clone(&self) -> Self {
        *self
    }
}
impl<T> Copy for Id<T> {}

impl<T> Id<T> {
    pub fn device(self) -> DeviceId {
        self.device
    }
}

/// A change to shared state that a device asks the root to make.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Effect {
    Drive { driver: DriverId, drive: Drive, time: Time },
    /// Change a clock's frequency from the given edge onwards.
    SetFrequency { clock: ClockId, from_edge: u64, hz: u64 },
}

/// Why a device is being woken.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Reason {
    /// The clock edge it asked for has arrived.
    Edge,
    /// A net it watches changed.
    Net(NetId),
}

/// What a device may look at, and where it puts what it wants changed.
pub struct DeviceCx<'a> {
    pub time: Time,
    pub nets: &'a Nets,
    pub clocks: &'a [Clock],
    pub effects: &'a mut Vec<Effect>,
}

impl DeviceCx<'_> {
    pub fn clock(&self, id: ClockId) -> &Clock {
        &self.clocks[id.0 as usize]
    }
}

/// The part of a device that reacts to events.
pub trait Wakeable {
    fn wake(&mut self, reason: Reason, cx: &mut DeviceCx);

    /// The clock edge at which this device next wants to be woken. Asked
    /// after every wake; the answer replaces the previous one.
    fn next_wake(&mut self, clocks: &[Clock], time: Time) -> Option<(ClockId, u64)>;
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Activity {
    Running,
    /// Nothing to execute until an event arrives: asleep, or in a loop that
    /// jumps to itself.
    Blocked,
}

pub trait Device: Wakeable + Any {
    /// Where an active device (a CPU) is on the timeline. Passive devices
    /// only react to events and return `None`.
    fn local_time(&self, _clocks: &[Clock]) -> Option<Time> {
        None
    }

    /// Execute one step: an instruction or an interrupt entry.
    fn step(&mut self, _sim: &mut Sim, _me: DeviceId) -> Result<Activity, Fault> {
        unreachable!("only active devices are stepped")
    }

    /// Execute until `limit`, or until blocked, or until the device has
    /// changed something the root must look at.
    fn execute(&mut self, _sim: &mut Sim, _me: DeviceId, _limit: Time) -> Result<Activity, Fault> {
        unreachable!("only active devices are executed")
    }

    /// Let time pass while blocked, to at least `until`. Called before the
    /// device executes again after it reported being blocked.
    fn idle_until(&mut self, _clocks: &[Clock], _until: Time) {}
}

/// Why a run returned without a fault.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stop {
    /// Nothing can happen any more: every CPU is blocked and no event is
    /// pending.
    Halted,
    /// The deadline was reached first.
    Deadline,
}

enum Event {
    Wake(DeviceId),
    /// A stimulus scheduled from outside the simulation.
    Drive { driver: DriverId, drive: Drive },
}

/// The clock edge a device is waiting for, and its event on the queue.
struct PendingWake {
    clock: ClockId,
    edge: u64,
    event: EventId,
}

/// The device that is executing right now. It is not in its slot, so the
/// root reaches it through this.
pub type Running<'a> = Option<(DeviceId, &'a mut dyn Wakeable)>;

pub struct Sim {
    nets: Rc<RefCell<Nets>>,
    clocks: Vec<Clock>,
    queue: Scheduler<Event>,
    devices: Vec<Option<Box<dyn Device>>>,
    wakes: Vec<Option<PendingWake>>,
    watchers: Vec<(NetId, DeviceId)>,
    /// The time up to which everything has been processed.
    now: Time,
    /// Counts everything `settle` has processed. A blocked device stays
    /// blocked for as long as this does not change.
    epoch: u64,
    /// Kept between uses to avoid allocating.
    scratch: Vec<Effect>,
    batch: Vec<(DeviceId, Reason)>,
    next_wakes: Vec<(DeviceId, Option<(ClockId, u64)>)>,
}

impl Default for Sim {
    fn default() -> Self {
        Self::new()
    }
}

impl Sim {
    pub fn new() -> Self {
        Sim {
            nets: Rc::new(RefCell::new(Nets::new())),
            clocks: Vec::new(),
            queue: Scheduler::new(),
            devices: Vec::new(),
            wakes: Vec::new(),
            watchers: Vec::new(),
            now: Time::ZERO,
            epoch: 0,
            scratch: Vec::new(),
            batch: Vec::new(),
            next_wakes: Vec::new(),
        }
    }

    // ---- building ----

    pub fn add_clock(&mut self, hz: u64) -> ClockId {
        self.clocks.push(Clock::new(hz));
        ClockId(self.clocks.len() as u32 - 1)
    }

    pub fn add<T: Device>(&mut self, mut device: T) -> Id<T> {
        let id = DeviceId(self.devices.len() as u32);
        let first_wake = device.next_wake(&self.clocks, self.now);
        self.devices.push(Some(Box::new(device)));
        self.wakes.push(None);
        self.set_wake(id, first_wake);
        Id { device: id, marker: PhantomData }
    }

    pub fn add_net(&mut self, name: impl Into<String>) -> NetId {
        self.nets.borrow_mut().add(name)
    }

    pub fn add_driver(&mut self, net: NetId) -> DriverId {
        self.nets.borrow_mut().add_driver(net)
    }

    /// Wake `device` whenever `net` changes.
    pub fn watch(&mut self, net: NetId, device: DeviceId) {
        self.nets.borrow_mut().watch(net);
        self.watchers.push((net, device));
    }

    // ---- access ----

    pub fn now(&self) -> Time {
        self.now
    }

    pub fn clock(&self, id: ClockId) -> &Clock {
        &self.clocks[id.0 as usize]
    }

    pub fn clocks(&self) -> &[Clock] {
        &self.clocks
    }

    pub fn nets(&self) -> Ref<'_, Nets> {
        self.nets.borrow()
    }

    pub fn nets_mut(&self) -> RefMut<'_, Nets> {
        self.nets.borrow_mut()
    }

    /// A shared handle to the nets, for code that reads them while devices
    /// run. Nothing writes the nets during that phase.
    pub fn nets_handle(&self) -> Rc<RefCell<Nets>> {
        self.nets.clone()
    }

    pub fn get<T: Device>(&self, id: Id<T>) -> &T {
        let device: &dyn Any = self.devices[id.device.0 as usize].as_deref().expect("device is executing");
        device.downcast_ref().expect("device has the type of its id")
    }

    pub fn get_mut<T: Device>(&mut self, id: Id<T>) -> &mut T {
        let device: &mut dyn Any = self.devices[id.device.0 as usize].as_deref_mut().expect("device is executing");
        device.downcast_mut().expect("device has the type of its id")
    }

    // ---- stimuli from outside ----

    /// Change a driver now.
    pub fn drive(&mut self, driver: DriverId, drive: Drive) {
        self.nets.borrow_mut().drive(driver, drive, self.now);
    }

    /// Change a driver at a future time. This is how a test puts a waveform
    /// on a net with exact timing.
    pub fn schedule_drive(&mut self, driver: DriverId, drive: Drive, time: Time) {
        assert!(time >= self.now, "cannot schedule a change in the past");
        self.queue.schedule(time, Event::Drive { driver, drive });
    }

    // ---- the event loop ----

    /// Process everything due at or before `time`, in time order, until
    /// nothing is left to do at each instant.
    ///
    /// At one instant this goes in rounds. Every device with something to
    /// do in a round sees the same state; what they ask for is applied
    /// together at the end of the round. Changes to watched nets start the
    /// next round at the same instant.
    pub fn settle(&mut self, time: Time, mut running: Running<'_>) -> Result<(), Fault> {
        let mut rounds = 0;
        let mut round_time = self.now;
        let mut batch = std::mem::take(&mut self.batch);
        loop {
            batch.clear();
            let wake_time;
            if self.nets.borrow().has_changes() {
                wake_time = self.now;
                let mut nets = self.nets.borrow_mut();
                while let Some(net) = nets.take_change() {
                    for &(watched, device) in &self.watchers {
                        let wake = (device, Reason::Net(net));
                        if watched == net && !batch.contains(&wake) {
                            batch.push(wake);
                        }
                    }
                }
            } else if let Some(at) = self.queue.next_time().filter(|&at| at <= time) {
                wake_time = at;
                self.now = self.now.max(at);
                // Everything else on the queue is later, so this takes
                // exactly the events of this instant.
                while let Some((_, event)) = self.queue.pop_due(at) {
                    match event {
                        // A stimulus is part of the state the devices of
                        // this instant see.
                        Event::Drive { driver, drive } => self.nets.borrow_mut().drive(driver, drive, at),
                        Event::Wake(device) => {
                            self.wakes[device.0 as usize] = None;
                            batch.push((device, Reason::Edge));
                        }
                    }
                }
            } else {
                break;
            }
            self.evaluate(&batch, wake_time, &mut running);
            self.epoch += 1;

            if self.now > round_time {
                round_time = self.now;
                rounds = 0;
            }
            rounds += 1;
            if rounds > MAX_DELTA_CYCLES {
                return Err(Fault::Oscillation { time: self.now });
            }
        }
        self.batch = batch;
        self.now = self.now.max(time);
        Ok(())
    }

    /// One round: wake the given devices against the state as it is, then
    /// apply everything they asked for.
    fn evaluate(&mut self, batch: &[(DeviceId, Reason)], time: Time, running: &mut Running<'_>) {
        let mut effects = std::mem::take(&mut self.scratch);
        let mut next_wakes = std::mem::take(&mut self.next_wakes);
        {
            let nets = self.nets.borrow();
            for &(device, reason) in batch {
                let target: &mut dyn Wakeable = match running {
                    Some((id, running)) if *id == device => &mut **running,
                    _ => self.devices[device.0 as usize].as_deref_mut().expect("a device was woken while it executes"),
                };
                target.wake(reason, &mut DeviceCx { time, nets: &nets, clocks: &self.clocks, effects: &mut effects });
                next_wakes.push((device, target.next_wake(&self.clocks, time)));
            }
        }
        self.apply(&mut effects);
        for (device, next) in next_wakes.drain(..) {
            self.set_wake(device, next);
        }
        self.scratch = effects;
        self.next_wakes = next_wakes;
    }

    /// Apply effects and empty the list.
    pub fn apply(&mut self, effects: &mut Vec<Effect>) {
        for effect in effects.drain(..) {
            match effect {
                Effect::Drive { driver, drive, time } => self.nets.borrow_mut().drive(driver, drive, time),
                Effect::SetFrequency { clock, from_edge, hz } => {
                    self.clocks[clock.0 as usize].set_frequency(from_edge, hz);
                    // Everything waiting for an edge of this clock now
                    // waits for a different time.
                    for index in 0..self.wakes.len() {
                        let Some(wake) = self.wakes[index].as_ref().filter(|wake| wake.clock == clock) else {
                            continue;
                        };
                        let edge = wake.edge;
                        self.queue.cancel(wake.event);
                        let time = self.clocks[clock.0 as usize].time_of_edge(edge);
                        let event = self.queue.schedule(time, Event::Wake(DeviceId(index as u32)));
                        self.wakes[index] = Some(PendingWake { clock, edge, event });
                    }
                }
            }
        }
    }

    /// Replace the clock edge a device is waiting for.
    pub fn set_wake(&mut self, device: DeviceId, next: Option<(ClockId, u64)>) {
        let slot = &mut self.wakes[device.0 as usize];
        if slot.as_ref().map(|wake| (wake.clock, wake.edge)) == next {
            return;
        }
        if let Some(wake) = slot.take() {
            self.queue.cancel(wake.event);
        }
        if let Some((clock, edge)) = next {
            let time = self.clocks[clock.0 as usize].time_of_edge(edge);
            *slot = Some(PendingWake { clock, edge, event: self.queue.schedule(time, Event::Wake(device)) });
        }
    }

    fn local_time(&self, index: usize) -> Option<Time> {
        self.devices[index].as_ref()?.local_time(&self.clocks)
    }

    /// Run until nothing more can happen or the given time is reached. A
    /// CPU's last instruction may end slightly past the deadline.
    pub fn run_until(&mut self, deadline: Time) -> Result<Stop, Fault> {
        // For each device that reported being blocked, the epoch at which
        // it did. It cannot do anything until the epoch moves on.
        let mut blocked: Vec<Option<u64>> = vec![None; self.devices.len()];
        loop {
            // The CPU that is furthest behind runs next, up to the time of
            // the one after it.
            let mut pick: Option<(Time, usize)> = None;
            let mut other: Option<Time> = None;
            let mut cpus = false;
            for (index, state) in blocked.iter().enumerate() {
                let Some(time) = self.local_time(index) else { continue };
                cpus = true;
                if *state == Some(self.epoch) {
                    continue;
                }
                let later = match pick {
                    Some((best, _)) if time >= best => time,
                    Some((best, _)) => {
                        pick = Some((time, index));
                        best
                    }
                    None => {
                        pick = Some((time, index));
                        continue;
                    }
                };
                other = Some(other.map_or(later, |other| other.min(later)));
            }

            let Some((time, index)) = pick else {
                // Every CPU is blocked: only an event can change that.
                let next = if self.nets.borrow().has_changes() { Some(self.now) } else { self.queue.next_time() };
                match next {
                    Some(next) if next <= deadline => self.settle(next, None)?,
                    None if cpus => {
                        // Nothing is pending, so this only moves the clock.
                        let end = (0..blocked.len()).filter_map(|index| self.local_time(index)).max();
                        self.settle(end.unwrap_or(self.now), None)?;
                        return Ok(Stop::Halted);
                    }
                    _ => return self.stop_at(deadline, &blocked),
                }
                continue;
            };

            if blocked[index].take().is_some() {
                // Something has happened since it blocked. It slept through
                // the time until then.
                let device = self.devices[index].as_mut().expect("device is in its slot");
                device.idle_until(&self.clocks, self.now);
                continue;
            }

            let epoch = self.epoch;
            self.settle(time, None)?;
            if self.epoch != epoch && blocked.iter().any(Option::is_some) {
                // A blocked CPU may have been woken, and it is behind.
                continue;
            }
            if time >= deadline {
                return self.stop_at(deadline, &blocked);
            }

            let limit = deadline.min(self.queue.next_time().unwrap_or(deadline)).min(other.unwrap_or(deadline));
            let mut device = self.devices[index].take().expect("device is in its slot");
            let activity = device.execute(self, DeviceId(index as u32), limit);
            self.devices[index] = Some(device);
            if activity? == Activity::Blocked {
                blocked[index] = Some(self.epoch);
            }
        }
    }

    /// The deadline has been reached: blocked CPUs slept until then.
    fn stop_at(&mut self, deadline: Time, blocked: &[Option<u64>]) -> Result<Stop, Fault> {
        self.settle(deadline, None)?;
        for (index, state) in blocked.iter().enumerate() {
            if state.is_some() {
                let device = self.devices[index].as_mut().expect("device is in its slot");
                device.idle_until(&self.clocks, deadline);
            }
        }
        Ok(Stop::Deadline)
    }

    /// Let one active device take a single step. If that leaves it blocked,
    /// it skips ahead to the next event.
    pub fn step(&mut self, device: DeviceId) -> Result<(), Fault> {
        let index = device.0 as usize;
        let local = |sim: &Sim| sim.local_time(index).expect("only active devices can be stepped");
        self.settle(local(self), None)?;
        let mut taken = self.devices[index].take().expect("device is in its slot");
        let activity = taken.step(self, device);
        if let Ok(Activity::Blocked) = activity
            && !self.nets.borrow().has_changes()
            && let Some(event) = self.queue.next_time()
        {
            taken.idle_until(&self.clocks, event);
        }
        self.devices[index] = Some(taken);
        activity?;
        self.settle(local(self), None)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::net::Level;

    type Wake = Option<(ClockId, u64)>;

    /// A device made from a closure that is called on every wake and
    /// returns the edge to wake at next.
    struct Probe<F> {
        wake_at: Wake,
        on_wake: F,
    }

    impl<F: FnMut(Reason, &mut DeviceCx) -> Wake + 'static> Wakeable for Probe<F> {
        fn wake(&mut self, reason: Reason, cx: &mut DeviceCx) {
            self.wake_at = (self.on_wake)(reason, cx);
        }
        fn next_wake(&mut self, _: &[Clock], _: Time) -> Wake {
            self.wake_at
        }
    }

    impl<F: FnMut(Reason, &mut DeviceCx) -> Wake + 'static> Device for Probe<F> {}

    fn probe<F: FnMut(Reason, &mut DeviceCx) -> Wake + 'static>(first: Wake, on_wake: F) -> Probe<F> {
        Probe { wake_at: first, on_wake }
    }

    fn drive(cx: &mut DeviceCx, driver: DriverId, drive: Drive) {
        cx.effects.push(Effect::Drive { driver, drive, time: cx.time });
    }

    #[test]
    fn a_device_is_woken_at_the_edges_it_asks_for() {
        let mut sim = Sim::new();
        let clock = sim.add_clock(1_000_000); // 1 us per edge
        let net = sim.add_net("OUT");
        let driver = sim.add_driver(net);
        let mut high = false;
        sim.add(probe(Some((clock, 5)), move |reason, cx| {
            assert_eq!(reason, Reason::Edge);
            high = !high;
            drive(cx, driver, if high { Drive::High } else { Drive::Low });
            let edge = cx.clock(clock).edge_at_or_after(cx.time);
            (edge < 15).then_some((clock, edge + 5))
        }));

        assert_eq!(sim.run_until(Time::from_us(12)), Ok(Stop::Deadline));
        assert_eq!(sim.now(), Time::from_us(12));
        assert_eq!(sim.nets().level(net), Level::Low);
        assert_eq!(sim.run_until(Time::from_ms(1)), Ok(Stop::Deadline));
        assert_eq!(
            sim.nets().history(net),
            [
                (Time::ZERO, Level::Floating),
                (Time::from_us(5), Level::High),
                (Time::from_us(10), Level::Low),
                (Time::from_us(15), Level::High),
            ]
        );
    }

    #[test]
    fn a_frequency_change_moves_the_wakes_that_wait_on_that_clock() {
        let mut sim = Sim::new();
        let clock = sim.add_clock(1_000_000);
        let other = sim.add_clock(1_000_000);
        let woken = Rc::new(RefCell::new(Vec::new()));

        // Two devices wait for edge 100, one on each clock.
        for (name, waits_on) in [("changed", clock), ("other", other)] {
            let woken = woken.clone();
            sim.add(probe(Some((waits_on, 100)), move |_, cx| {
                woken.borrow_mut().push((name, cx.time));
                None
            }));
        }
        // At edge 10, a third halves the frequency of the first clock.
        sim.add(probe(Some((clock, 10)), move |_, cx| {
            cx.effects.push(Effect::SetFrequency { clock, from_edge: 10, hz: 500_000 });
            None
        }));

        sim.run_until(Time::from_ms(1)).unwrap();
        // 10 edges of 1 us, then 90 of 2 us.
        assert_eq!(*woken.borrow(), [("other", Time::from_us(100)), ("changed", Time::from_us(190))]);
        assert_eq!(sim.clock(clock).hz(), 500_000);
    }

    /// Two devices that each drive their own net high at edge 10, and note
    /// what they see on the other's net then and whenever it changes.
    /// Returns (time, device, woken by an edge, level seen), sorted.
    fn two_observers(order: [usize; 2]) -> Vec<(Time, usize, bool, Level)> {
        let mut sim = Sim::new();
        let clock = sim.add_clock(1_000_000);
        let nets = ["A", "B"].map(|name| sim.add_net(name));
        let drivers = nets.map(|net| sim.add_driver(net));
        let log = Rc::new(RefCell::new(Vec::new()));
        for me in order {
            let (theirs, log) = (nets[1 - me], log.clone());
            let id = sim.add(probe(Some((clock, 10)), move |reason, cx| {
                assert!(matches!(reason, Reason::Edge | Reason::Net(_)));
                let by_edge = reason == Reason::Edge;
                assert!(by_edge || reason == Reason::Net(theirs));
                log.borrow_mut().push((cx.time, me, by_edge, cx.nets.level(theirs)));
                if by_edge {
                    drive(cx, drivers[me], Drive::High);
                }
                None
            }));
            sim.watch(theirs, id.device());
        }
        sim.run_until(Time::from_us(20)).unwrap();
        let mut log = log.borrow().clone();
        log.sort_by_key(|&(time, me, by_edge, _)| (time, !by_edge, me));
        log
    }

    #[test]
    fn devices_woken_at_the_same_instant_do_not_see_each_others_changes() {
        let at = Time::from_us(10);
        // Whichever runs first, both see the other's net floating at the
        // edge. Each is then told of the other's change, at the same
        // instant, and sees it high.
        let expected = [
            (at, 0, true, Level::Floating),
            (at, 1, true, Level::Floating),
            (at, 0, false, Level::High),
            (at, 1, false, Level::High),
        ];
        assert_eq!(two_observers([0, 1]), expected);
        assert_eq!(two_observers([1, 0]), expected);
    }

    #[test]
    fn changes_ripple_through_a_chain_of_devices_within_one_instant() {
        let mut sim = Sim::new();
        let nets = ["A", "B", "C", "D"].map(|name| sim.add_net(name));
        let source = sim.add_driver(nets[0]);
        // Added back to front, so that no order of evaluation could do this
        // in a single pass.
        for stage in (0..3).rev() {
            let (input, output) = (nets[stage], sim.add_driver(nets[stage + 1]));
            let id = sim.add(probe(None, move |_, cx| {
                drive(cx, output, if cx.nets.level(input) == Level::High { Drive::High } else { Drive::Low });
                None
            }));
            sim.watch(input, id.device());
        }
        sim.schedule_drive(source, Drive::High, Time::from_ns(700));
        assert_eq!(sim.run_until(Time::from_us(1)), Ok(Stop::Deadline));
        assert_eq!(sim.nets().history(nets[3]), [(Time::ZERO, Level::Floating), (Time::from_ns(700), Level::High)]);
    }

    #[test]
    fn a_loop_with_no_delay_in_it_is_a_fault() {
        let mut sim = Sim::new();
        let clock = sim.add_clock(1_000_000);
        let net = sim.add_net("RING");
        let driver = sim.add_driver(net);
        // An inverter with its output wired to its input.
        let id = sim.add(probe(Some((clock, 3)), move |_, cx| {
            drive(cx, driver, if cx.nets.level(net) == Level::High { Drive::Low } else { Drive::High });
            None
        }));
        sim.watch(net, id.device());
        assert_eq!(sim.run_until(Time::from_ms(1)), Err(Fault::Oscillation { time: Time::from_us(3) }));
    }

    #[test]
    fn a_simulation_without_cpus_runs_its_events_up_to_the_deadline() {
        let mut sim = Sim::new();
        let net = sim.add_net("IN");
        let driver = sim.add_driver(net);
        sim.schedule_drive(driver, Drive::High, Time::from_us(3));
        sim.schedule_drive(driver, Drive::Low, Time::from_us(8));
        assert_eq!(sim.run_until(Time::from_us(5)), Ok(Stop::Deadline));
        assert_eq!((sim.now(), sim.nets().level(net)), (Time::from_us(5), Level::High));
        assert_eq!(sim.run_until(Time::from_us(50)), Ok(Stop::Deadline));
        assert_eq!((sim.now(), sim.nets().level(net)), (Time::from_us(50), Level::Low));
    }
}
