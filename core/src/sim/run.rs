//! The event loop: rounds of everything that has something to do at an
//! instant, the CPUs running ahead between them, and the runs that drive
//! both.

use std::any::Any;
use std::collections::BTreeSet;
use std::task::{Context, Poll};

use super::task::{self, TaskId};
use super::{
    Activity, Component, ComponentId, Cpu, Device, DeviceCx, DeviceId, Effect, Event, Fault,
    Finding, Held, Id, Sim, States, Stop, Time,
};

/// Rounds at one instant before the simulation is declared stuck.
const MAX_DELTA_CYCLES: u32 = 10_000;

/// What runs in one round.
#[derive(Default)]
pub(super) struct Batch {
    devices: Vec<DeviceId>,
    tasks: Vec<TaskId>,
    /// By index: whether a device, or a task, is in the batch. Thousands
    /// of devices may watch one net.
    has_device: Vec<bool>,
    has_task: Vec<bool>,
}

impl Batch {
    pub(super) fn device_add(&mut self, device: DeviceId) {
        if !mark(&mut self.has_device, device.0 as usize) {
            self.devices.push(device);
        }
    }

    fn task_add(&mut self, task: TaskId) {
        if !mark(&mut self.has_task, task.0 as usize) {
            self.tasks.push(task);
        }
    }

    fn clear(&mut self) {
        for device in self.devices.drain(..) {
            self.has_device[device.0 as usize] = false;
        }
        for task in self.tasks.drain(..) {
            self.has_task[task.0 as usize] = false;
        }
    }
}

/// Set a mark, growing the list as needed. Whether it was set already.
fn mark(marks: &mut Vec<bool>, index: usize) -> bool {
    if marks.len() <= index {
        marks.resize(index + 1, false);
    }
    std::mem::replace(&mut marks[index], true)
}

/// Move the findings among `effects` from `start` on to `found`, named
/// after `component`, the one of the device that made them. The other
/// effects keep their order.
fn findings_take(
    effects: &mut Vec<Effect>,
    start: usize,
    component: ComponentId,
    found: &mut Vec<Finding>,
) {
    let mut kept = start;
    for index in start..effects.len() {
        if let Effect::Finding(finding) = effects[index] {
            found.push(finding.of(component));
        } else {
            effects.swap(kept, index);
            kept += 1;
        }
    }
    effects.truncate(kept);
}

impl Sim {
    /// Whether something is waiting to run at the current instant.
    pub(super) fn has_work_now(&self) -> bool {
        self.nets.has_changes()
            || !self.ready.is_empty()
            || self.scope.woken.any()
            || self.woken.any()
    }

    /// Process everything due at or before `time`, in time order, until
    /// nothing is left to do at each instant.
    ///
    /// At one instant this goes in rounds. Everything with something to do
    /// in a round sees the same state; what it asks for is applied together
    /// at the end of the round. What that sets off runs in the next round,
    /// at the same instant.
    pub fn settle(&mut self, time: Time) -> Result<(), Fault> {
        let mut rounds = 0;
        let mut round_time = self.now;
        let mut batch = std::mem::take(&mut self.batch);
        self.nets.catch_up();
        loop {
            // Only what lasts until time moves on is a short or a
            // contention.
            if !self.has_work_now() && self.queue.next_time().is_none_or(|at| at > self.now) {
                self.nets.settle();
            }
            self.check()?;
            batch.clear();
            let round_at;
            if self.has_work_now() {
                round_at = self.now;
                self.changes_tell(&mut batch);
                for device in self.ready.drain(..) {
                    batch.device_add(device);
                }
            } else if let Some(at) = self.queue.next_time().filter(|&at| at <= time) {
                round_at = at;
                self.now = self.now.max(at);
                self.nets.advance(self.now);
                // Everything else on the queue is later, so this takes
                // exactly the events of this instant.
                let mut stimuli = Vec::new();
                while let Some((_, event)) = self.queue.pop_due(at) {
                    match event {
                        // A stimulus is part of the state that everything
                        // running at this instant sees.
                        Event::Drive { driver, drive } => stimuli.push((driver, drive, at)),
                        Event::Poll(device) => {
                            self.devices[device.0 as usize].wake = None;
                            batch.device_add(device);
                        }
                        Event::Wake(_, waker) => waker.wake(),
                        Event::Edge(net) => self.tell(net, true, &mut batch),
                    }
                }
                self.nets.drive_together(stimuli);
                self.changes_tell(&mut batch);
            } else {
                break;
            }
            self.woken.drain(|device| batch.device_add(device));
            // The tasks woken for this round, in the order they were
            // spawned.
            self.scope.woken.drain(|task| batch.task_add(task));
            batch.tasks.sort_unstable();
            self.evaluate(&batch, round_at);

            if self.now > round_time {
                round_time = self.now;
                rounds = 0;
            }
            rounds += 1;
            if rounds > MAX_DELTA_CYCLES {
                let components = self.batch_components(&batch);
                return Err(Fault::Oscillation { time: self.now, components });
            }
        }
        self.batch = batch;
        self.now = self.now.max(time);
        self.nets.advance(self.now);
        Ok(())
    }

    /// Tell the changes of nets that nobody was told yet. Whoever runs next
    /// sees them, so what it then waits for is a later change, which this must
    /// not be taken for.
    fn changes_tell(&mut self, batch: &mut Batch) {
        while let Some(net) = self.nets.change_take() {
            self.tell(net, false, batch);
        }
    }

    /// The components of the devices and tasks in `batch`, each once, in
    /// the order they were added.
    fn batch_components(&self, batch: &Batch) -> Vec<Component> {
        let devices = batch.devices.iter().map(|device| self.devices[device.0 as usize].component);
        let tasks = batch.tasks.iter().map(|task| self.tasks[task.0 as usize].component);
        let mut ids: Vec<ComponentId> = Vec::new();
        for id in devices.chain(tasks) {
            if !ids.contains(&id) {
                ids.push(id);
            }
        }
        ids.into_iter().map(|id| self.component(id).clone()).collect()
    }

    /// One round: run the given devices and tasks against the state as it
    /// is, then apply everything they asked for.
    fn evaluate(&mut self, batch: &Batch, time: Time) {
        let mut effects = std::mem::take(&mut self.scratch);
        let mut found = std::mem::take(&mut self.found);
        let mut next_wakes = std::mem::take(&mut self.next_wakes);
        let mut new_watches = std::mem::take(&mut self.new_watches);

        for &device in &batch.devices {
            let slot = &mut self.devices[device.0 as usize];
            let target = slot.device.as_mut().expect("device is built").device_mut();
            let start = effects.len();
            let mut cx = DeviceCx {
                time,
                nets: &self.nets,
                effects: &mut effects,
                wake: None,
                watch: &mut new_watches,
                waker: &slot.waker,
                states: States(&self.scope),
                component: slot.component,
            };
            target.poll(&mut cx);
            next_wakes.push((device, cx.wake, cx.watch.len()));
            findings_take(&mut effects, start, slot.component, &mut found);
            if std::mem::take(&mut slot.blocked) {
                self.unblocked.push(device);
            }
        }

        if !batch.tasks.is_empty() {
            let (tasks, scope) = (&mut self.tasks, &self.scope);
            scope.time.set(time);
            task::lend(scope, &self.nets, || {
                for &id in &batch.tasks {
                    let task = &mut tasks[id.0 as usize];
                    let Some(future) = task.future.as_mut() else { continue };
                    let poll = future.as_mut().poll(&mut Context::from_waker(&task.waker));
                    if let Poll::Ready(result) = poll {
                        task.future = None;
                        task.result = Some(result);
                    }
                }
            });
        }

        // Whoever now waits for a net must hear of changes made by this
        // very round, so the nets are watched before anything is applied.
        let mut requests = std::mem::take(&mut *self.scope.requests.borrow_mut());
        let mut asked = 0;
        let mut watches = new_watches.drain(..);
        for &(device, _, until) in &next_wakes {
            for watch in watches.by_ref().take(until - asked) {
                self.watch_for(watch, device);
            }
            asked = until;
        }
        drop(watches);
        for request in requests.drain(..) {
            self.arrange(request);
        }
        *self.scope.requests.borrow_mut() = requests;

        effects.append(&mut self.scope.effects.borrow_mut());
        found.append(&mut self.scope.findings.borrow_mut());
        self.apply(&mut effects, &mut found);
        self.scratch = effects;
        self.found = found;

        for (device, next, _) in next_wakes.drain(..) {
            self.wake_set(device, next);
        }
        self.next_wakes = next_wakes;
        self.new_watches = new_watches;
    }

    /// Apply effects as one batch and empty the list: a net changes only
    /// if it ends up at a different level, whatever the order of the
    /// effects.
    ///
    /// A short circuit, a fault, or a finding that is not allowed, stops the
    /// run the next time the simulation settles.
    fn apply(&mut self, effects: &mut Vec<Effect>, found: &mut Vec<Finding>) {
        let mut drives = Vec::with_capacity(effects.len());
        let mut moves = Vec::new();
        let mut enables = Vec::new();
        let mut switches = Vec::new();
        for effect in effects.drain(..) {
            match effect {
                Effect::Drive { driver, drive, time } => drives.push((driver, drive, time)),
                Effect::MoveCrossing { crossing, volts, time } => {
                    moves.push((crossing, None, volts, time));
                }
                Effect::AimCrossing { crossing, net, against, volts, time } => {
                    moves.push((crossing, Some((net, against)), volts, time));
                }
                Effect::EnableInput { input, enabled, time } => {
                    enables.push((input, enabled, time));
                }
                Effect::SwitchInput { input, position, time } => {
                    switches.push((input, position, time));
                }
                Effect::Air { from, change, time } => self.scope.air_change(from, change, time),
                Effect::Finding(_) => unreachable!("findings are taken out and named first"),
            }
        }
        for finding in found.drain(..) {
            self.record(finding);
        }
        drives.sort_by_key(|&(_, _, time)| time);
        self.nets.drive_together(drives);
        for (crossing, nets, volts, time) in moves {
            match nets {
                None => self.nets.crossing_move(crossing, volts, time),
                Some((net, against)) => {
                    self.nets.crossing_aim(crossing, net, against, volts, time);
                }
            }
        }
        for (input, enabled, time) in enables {
            self.nets.input_enable(input, enabled, time);
        }
        for (input, position, time) in switches {
            self.nets.input_switch(input, position, time);
        }
    }

    /// Replace the time at which a device is next polled.
    fn wake_set(&mut self, device: DeviceId, next: Option<Time>) {
        let wake = &mut self.devices[device.0 as usize].wake;
        if wake.map(|(time, _)| time) == next {
            return;
        }
        if let Some((_, event)) = wake.take() {
            self.queue.cancel(event);
        }
        if let Some(time) = next {
            *wake = Some((time, self.queue.schedule(time, Event::Poll(device))));
        }
    }

    /// Where the device at `index` is on the timeline, if it is a CPU.
    fn local_time(&self, index: usize) -> Option<Time> {
        Some(self.devices[index].device.as_ref()?.cpu()?.local_time())
    }

    /// The CPU at `index`.
    fn cpu_mut(&mut self, index: usize) -> &mut dyn Cpu {
        let held = self.devices[index].device.as_mut().expect("device is built");
        held.cpu_mut().expect("device is a CPU")
    }

    /// Run until nothing more can happen, the given time is reached, or a
    /// task asks to stop. A CPU's last instruction may end slightly past
    /// the deadline.
    pub fn run_until(&mut self, deadline: Time) -> Result<Stop, Fault> {
        // The CPUs that are not blocked, by where they are on the timeline.
        let mut ready = BTreeSet::new();
        for slot in &mut self.devices {
            debug_assert!(!slot.waiting, "a run ended with an instruction waiting");
            slot.blocked = false;
        }
        self.unblocked.clear();
        for index in 0..self.devices.len() {
            if let Some(time) = self.local_time(index) {
                ready.insert((time, index));
            }
        }
        let cpus = !ready.is_empty();
        self.scope.stop.set(false);
        loop {
            if self.scope.stop.replace(false) {
                self.finish_waiting(&mut ready)?;
                self.stop_at(self.now)?;
                return Ok(Stop::Requested);
            }

            // The CPU that is furthest behind runs next, up to the time of
            // the one after it.
            let Some((time, index)) = ready.pop_first() else {
                // Every CPU is blocked: only an event can change that.
                let next =
                    if self.has_work_now() { Some(self.now) } else { self.queue.next_time() };
                match next {
                    Some(next) if next <= deadline => {
                        self.settle(next)?;
                        self.take_up_unblocked(&mut ready);
                    }
                    None if cpus => {
                        // Nothing is pending, so this only moves the clock,
                        // and the CPUs that stopped earlier with it.
                        let times = (0..self.devices.len()).filter_map(|i| self.local_time(i));
                        let end = times.fold(self.now, Time::max);
                        self.stop_at(end)?;
                        return Ok(Stop::Halted);
                    }
                    _ => {
                        self.stop_at(deadline)?;
                        return Ok(Stop::Deadline);
                    }
                }
                continue;
            };
            let other = ready.first().map(|&(time, _)| time);

            self.settle(time)?;
            if self.take_up_unblocked(&mut ready) || self.scope.stop.get() {
                // A task asked to stop, or a blocked CPU has been woken,
                // and it is behind.
                ready.insert((time, index));
                continue;
            }
            // An instruction that waits for an access finishes, even past
            // the deadline.
            if std::mem::take(&mut self.devices[index].waiting) {
                let activity = self.resume(DeviceId(index as u32), time)?;
                self.carry_on(index, activity, &mut ready);
                continue;
            }
            if time >= deadline {
                ready.insert((time, index));
                self.finish_waiting(&mut ready)?;
                self.stop_at(deadline)?;
                return Ok(Stop::Deadline);
            }

            let limit = deadline
                .min(self.queue.next_time().unwrap_or(deadline))
                .min(other.unwrap_or(deadline));
            let activity = self
                .cpu_mut(index)
                .execute(limit)
                .map_err(|fault| self.of_device(DeviceId(index as u32), fault))?;
            self.carry_on(index, activity, &mut ready);
            self.take_up_unblocked(&mut ready);
        }
    }

    /// What follows from what a CPU did when it executed or resumed: it
    /// runs on, waits for an access, or is blocked until it is polled.
    fn carry_on(&mut self, index: usize, activity: Activity, ready: &mut BTreeSet<(Time, usize)>) {
        match activity {
            Activity::Running => {
                ready.insert((self.local_time(index).expect("a CPU has a local time"), index));
            }
            Activity::Waiting(at) => {
                self.devices[index].waiting = true;
                ready.insert((at, index));
            }
            Activity::Blocked { wake } => {
                self.devices[index].blocked = true;
                self.wake_set(DeviceId(index as u32), wake);
            }
        }
    }

    /// Before a run ends: let every instruction that waits for the time
    /// of an access finish. One that waits for a peripheral to answer is
    /// blocked instead, and stays in the middle of its instruction.
    fn finish_waiting(&mut self, ready: &mut BTreeSet<(Time, usize)>) -> Result<(), Fault> {
        while let Some(&(time, index)) =
            ready.iter().find(|&&(_, index)| self.devices[index].waiting)
        {
            ready.remove(&(time, index));
            self.devices[index].waiting = false;
            self.settle(time)?;
            let activity = self.resume(DeviceId(index as u32), time)?;
            self.carry_on(index, activity, ready);
        }
        Ok(())
    }

    /// Have a CPU perform the access its instruction waits for, at `time`,
    /// in a round of its own. Everything up to `time` has happened.
    fn resume(&mut self, device: DeviceId, time: Time) -> Result<Activity, Fault> {
        self.round(device, time, |held, cx| {
            held.cpu_mut().expect("a device that waits is a CPU").resume(cx)
        })
        .map_err(|fault| self.of_device(device, fault))
    }

    /// One round at `time` in which only `device` acts: on its own, not
    /// because it was polled. What it asks for is applied at the end, as
    /// for a poll.
    fn round<R>(
        &mut self,
        device: DeviceId,
        time: Time,
        act: impl FnOnce(&mut Held, &mut DeviceCx) -> R,
    ) -> R {
        self.nets.advance(time);
        // A test may have changed nets since the last run.
        if self.nets.has_changes() {
            let mut batch = std::mem::take(&mut self.batch);
            batch.clear();
            self.changes_tell(&mut batch);
            self.ready.extend(&batch.devices);
            self.batch = batch;
        }
        let mut effects = std::mem::take(&mut self.scratch);
        let mut found = std::mem::take(&mut self.found);
        let mut watch = std::mem::take(&mut self.new_watches);
        let slot = &mut self.devices[device.0 as usize];
        let target = slot.device.as_mut().expect("device is built");
        let mut cx = DeviceCx {
            time,
            nets: &self.nets,
            effects: &mut effects,
            wake: None,
            watch: &mut watch,
            waker: &slot.waker,
            states: States(&self.scope),
            component: slot.component,
        };
        let result = act(target, &mut cx);
        let wake = cx.wake;
        findings_take(&mut effects, 0, slot.component, &mut found);
        for asked in watch.drain(..) {
            self.watch_for(asked, device);
        }
        self.apply(&mut effects, &mut found);
        self.scratch = effects;
        self.found = found;
        self.new_watches = watch;
        self.wake_set(device, wake);
        result
    }

    /// A round at `time` in which only the device `id` acts: see
    /// [`Sim::round`]. Everything up to `time` should have happened.
    pub(crate) fn round_of<T: Device, R>(
        &mut self,
        id: Id<T>,
        time: Time,
        act: impl FnOnce(&mut T, &mut DeviceCx) -> R,
    ) -> R {
        self.round(id.device, time, |held, cx| {
            let device: &mut dyn Any = held.device_mut();
            act(device.downcast_mut().expect("device has the type of its id"), cx)
        })
    }

    /// Put the CPUs that were blocked and have been polled since back
    /// among those ready to run. They slept through the time until now.
    /// Whether there were any.
    fn take_up_unblocked(&mut self, ready: &mut BTreeSet<(Time, usize)>) -> bool {
        let any = !self.unblocked.is_empty();
        for device in self.unblocked.drain(..) {
            let index = device.0 as usize;
            let held = self.devices[index].device.as_mut();
            let cpu = held.and_then(Held::cpu_mut).expect("a blocked device is a CPU");
            cpu.idle_until(self.now);
            ready.insert((cpu.local_time(), index));
        }
        any
    }

    /// Run until the given time, even if nothing happens on the way: CPUs
    /// with nothing to do sleep until then. Stops early only if a task asks
    /// to.
    pub fn advance_to(&mut self, deadline: Time) -> Result<Stop, Fault> {
        let stop = self.run_until(deadline)?;
        if stop != Stop::Halted {
            return Ok(stop);
        }
        // Everything is blocked and nothing is pending.
        for index in 0..self.devices.len() {
            self.devices[index].blocked = self.local_time(index).is_some();
        }
        self.stop_at(deadline)?;
        Ok(Stop::Deadline)
    }

    /// The run ends at `time`: blocked CPUs slept until then.
    fn stop_at(&mut self, time: Time) -> Result<(), Fault> {
        self.settle(time)?;
        // Those polled on the way there are no longer blocked, but they
        // slept as well.
        for device in self.unblocked.drain(..) {
            self.devices[device.0 as usize].blocked = true;
        }
        for slot in &mut self.devices {
            if std::mem::take(&mut slot.blocked) {
                let cpu = slot.device.as_mut().and_then(Held::cpu_mut);
                cpu.expect("a blocked device is a CPU").idle_until(time);
            }
        }
        Ok(())
    }

    /// Let one active device take a single step. If that leaves it blocked,
    /// it skips ahead to the next event.
    pub fn step(&mut self, device: DeviceId) -> Result<(), Fault> {
        let index = device.0 as usize;
        let local = |sim: &Sim| sim.local_time(index).expect("only active devices can be stepped");
        self.settle(local(self))?;
        let limit = self.queue.next_time().unwrap_or(Time::MAX);
        let mut activity =
            self.cpu_mut(index).step(limit).map_err(|fault| self.of_device(device, fault))?;
        while let Activity::Waiting(at) = activity {
            self.settle(at)?;
            activity = self.resume(device, at)?;
        }
        if let Activity::Blocked { wake } = activity {
            self.wake_set(device, wake);
            if !self.has_work_now()
                && let Some(event) = self.queue.next_time()
            {
                self.cpu_mut(index).idle_until(event);
            }
        }
        self.settle(local(self))
    }
}
