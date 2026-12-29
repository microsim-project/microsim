//! A chip and its core, as a device in a simulation: the core runs ahead,
//! and waits for the simulation when it reaches outside itself.

use std::collections::{BTreeMap, BTreeSet};

use microsim_loader::{LoadError, Segment};

use super::outage::PowerSwitch;
use super::power::{power, supplies_watch, wire_own_supplies};
use super::speed::SpeedCheck;
use super::{BuildError, Chip, Core, Io, IoAccess, Memory, NoSuchPad, Request, Step};
use crate::fault::{ComponentFault, Fault};
use crate::finding::Finding;
use crate::part::Part;
use crate::peripheral::Reset;
use crate::sim::net::{NetId, Rails};
use crate::sim::{Activity, Cpu, Device, DeviceCx, Id, Sim, Time};

/// An instruction that waits for a peripheral to answer its access.
#[derive(Clone, Copy)]
struct Parked {
    /// The cycle of the access.
    asked: u64,
    /// The cycle the wait has reached, as the simulation let time pass.
    reached: u64,
}

/// How a chip is wired on its board.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Wiring {
    /// The nets of the board that pads are on, by name, such as `"PB5"`. A
    /// pad that is not named gets a net of its own.
    pub pads: BTreeMap<String, NetId>,
    /// The nets of the board that supply pins are on, by the pin's name in
    /// the package, such as `"7"`.
    pub supplies: BTreeMap<String, NetId>,
    /// The nets that power the supply pins that are not named.
    pub rails: Option<Rails>,
}

/// Builds a chip and adds it to a simulation: its configuration, and how
/// it is wired on its board. Made with [`Machine::builder`].
pub struct MachineBuilder<C: Core> {
    reference: String,
    config: C::Config,
    wiring: Wiring,
    firmware: Vec<Segment>,
}

impl<C: Core> MachineBuilder<C> {
    /// Put the pad called `pad`, such as `"PB5"`, on a net of the board,
    /// where wiring connects it to other parts. Building the chip fails if
    /// it has no such pad.
    #[must_use]
    pub fn pad(mut self, pad: impl Into<String>, net: NetId) -> Self {
        self.wiring.pads.insert(pad.into(), net);
        self
    }

    /// Put the supply pin called `pin` in the chip's package, such as
    /// `"7"`, on a net of the board. Building the chip fails if it has no
    /// such supply pin.
    #[must_use]
    pub fn supply(mut self, pin: impl Into<String>, net: NetId) -> Self {
        self.wiring.supplies.insert(pin.into(), net);
        self
    }

    /// Power the chip from `rails`: each supply pin that is on no net is
    /// put on them. Building the chip fails if a supply or a ground is on
    /// no net, as nothing powers a chip unless the board does.
    ///
    /// While the chip runs, a supply at 0 V is a [`FindingKind::Unpowered`],
    /// one without a known voltage a [`FindingKind::UnknownVoltage`], and one
    /// outside the range that the chip's description gives a
    /// [`FindingKind::SupplyRange`]. A clock that is
    /// faster than the voltage allows is a [`FindingKind::SpeedGrade`]. So the
    /// board needs a source between its rails: see [`Sim::supply_add`].
    ///
    /// While the supply of its pads is at 0 V, the chip does nothing and drives
    /// nothing. When it returns, the chip starts as at power-on.
    ///
    /// [`FindingKind::SpeedGrade`]: crate::FindingKind::SpeedGrade
    /// [`FindingKind::Unpowered`]: crate::FindingKind::Unpowered
    /// [`FindingKind::UnknownVoltage`]: crate::FindingKind::UnknownVoltage
    /// [`FindingKind::SupplyRange`]: crate::FindingKind::SupplyRange
    #[must_use]
    pub fn rails(mut self, rails: Rails) -> Self {
        self.wiring.rails = Some(rails);
        self
    }

    /// Wire the chip as `wiring` says, in place of every connection and
    /// the rails given so far.
    #[must_use]
    pub fn wiring(mut self, wiring: Wiring) -> Self {
        self.wiring = wiring;
        self
    }

    /// Put firmware into the chip's memory as it is built, as
    /// [`Machine::load`] does afterwards. Building the chip fails if its
    /// memory does not take it.
    #[must_use]
    pub fn load(mut self, segments: &[Segment]) -> Self {
        self.firmware.extend_from_slice(segments);
        self
    }

    /// Build the chip and add it to `sim`. It starts at the simulation's
    /// time: its clock's edge 0 is then.
    pub fn build(self, sim: &mut Sim) -> Result<Id<Machine<C>>, BuildError> {
        let MachineBuilder { reference, config, mut wiring, firmware } = self;
        let supplies = C::supplies(&config);
        wire_own_supplies(&supplies, &mut wiring, |name| sim.net_add(name));
        let power = power(&reference, &supplies, &wiring)?;
        wiring.rails = Some(power.rails);
        let component = sim.component_add(reference, None);
        sim.rails_set(component, power.rails);
        let mut b = sim.build(component);
        let mut machine = C::build(&mut b, config, wiring.clone())?;
        // A core that does not take its pads from the wiring must not
        // leave a connection out without saying so.
        for (pad, &net) in &wiring.pads {
            if machine.pad(pad)? != net {
                let why = format!("its pad {pad} cannot be put on a net of the board");
                return Err(BuildError::Config { chip: machine.name, why });
            }
        }
        if !firmware.is_empty() {
            machine.load(&firmware)?;
        }
        machine.supplies = power.pins;
        let gnd = power.rails.gnd;
        let checks =
            power.supplies.iter().filter_map(|supply| SpeedCheck::new(&mut b, supply, gnd));
        machine.chip.speeds = checks.collect();
        machine.chip.power = Some(PowerSwitch::new(&mut b, power.rails.vcc, gnd, &power.supplies));
        let supplied = power.supplies.iter().map(|supply| supply.net);
        let supplied: BTreeSet<_> = supplied.chain([power.rails.vcc, gnd]).collect();
        supplies_watch(&mut b, power.supplies, gnd);
        machine.chip.start_at(b.now());
        let name = machine.name.clone();
        let id = b.cpu_add(machine);
        for net in supplied {
            sim.watch(net, id.device());
        }
        sim.value_set(component, name);
        Ok(id)
    }

    /// Build the chip and add it to `sim`, as [`MachineBuilder::build`]
    /// does, and return it as a [`Part`], whatever its core.
    pub fn part_build(self, sim: &mut Sim) -> Result<Part, BuildError> {
        let id = self.build(sim)?;
        let machine = sim.get(id);
        let pads = machine.pads.clone();
        let part = Part::new(sim.component_of(id.device()), machine.name(), pads, Some(id.into()));
        Ok(part)
    }
}

/// A microcontroller: a device in a [`Sim`].
pub struct Machine<C: Core> {
    /// The part's name, such as `"ATmega328P-PU"`.
    name: String,
    pub cpu: C,
    pub mem: C::Memory,
    pub chip: Chip,
    /// While blocked: the core is in a loop of this many cycles that
    /// changes nothing, so it may only skip time in multiples of it.
    idle_period: u64,
    /// What the instruction being executed waits for, and its cycle.
    waiting: Option<(u64, Request)>,
    /// The instruction in progress waits for a peripheral to answer its
    /// access. See [`BusCx::defer`].
    parked: Option<Parked>,
    /// The time to which the chip has stood still, until it starts. That may be
    /// before the edge that the core has reached.
    stood: Option<Time>,
    pads: BTreeMap<String, NetId>,
    /// The nets of its supply pins, by the pin's name in the package.
    supplies: BTreeMap<String, NetId>,
}

impl<C: Core> Machine<C> {
    /// Put the parts together. `name` is the part's, such as
    /// `"ATmega328P-PU"`, and `pads` names the nets of its pads.
    pub fn new(
        name: impl Into<String>,
        cpu: C,
        mem: C::Memory,
        chip: Chip,
        pads: BTreeMap<String, NetId>,
    ) -> Self {
        Machine {
            name: name.into(),
            cpu,
            mem,
            chip,
            idle_period: 1,
            waiting: None,
            parked: None,
            stood: None,
            pads,
            supplies: BTreeMap::new(),
        }
    }

    /// Start building a chip from `config`, to add it to a simulation
    /// with [`MachineBuilder::build`].
    ///
    /// The chip is a component of the simulation, named by `reference`,
    /// such as "U1", with the part's name as its value: its findings name
    /// it.
    pub fn builder(
        reference: impl Into<String>,
        config: impl Into<C::Config>,
    ) -> MachineBuilder<C> {
        MachineBuilder {
            reference: reference.into(),
            config: config.into(),
            wiring: Wiring::default(),
            firmware: Vec::new(),
        }
    }

    /// The part's name as its description spells it, such as
    /// `"ATmega328P-PU"`: the ordering code, not only the chip.
    pub fn name(&self) -> &str {
        &self.name
    }

    /// Load a firmware image and reset the core, as at power-on. The
    /// peripherals stay as they are: load into a chip that has not run, or
    /// reset it with [`Machine::reset_in`] after.
    pub fn load(&mut self, segments: &[Segment]) -> Result<(), LoadError> {
        self.mem.load(segments, &mut self.chip.io)?;
        self.core_reset();
        Ok(())
    }

    /// Reset the core alone. The peripherals stay as they are. An instruction
    /// that waits for one of them is abandoned, and does not get its answer.
    pub fn core_reset(&mut self) {
        self.chip.instruction_abandon();
        self.instruction_abandon();
        self.cpu.reset(&mut self.mem);
    }

    /// The core is about to start again: forget the instruction in progress.
    fn instruction_abandon(&mut self) {
        self.waiting = None;
        // The core's clock catches up with the wait that this ends.
        if let Some(parked) = self.parked.take() {
            self.cpu.skip_until(parked.reached);
        }
        self.idle_period = 1;
    }

    /// Reset the chip `id` in `sim` after `cause`, at the cycle its core
    /// has reached, between runs: the core and every peripheral. Memory
    /// keeps what it holds. Faults if a peripheral cannot reset.
    pub fn reset_in(sim: &mut Sim, id: Id<Self>, cause: Reset) -> Result<(), Fault> {
        let machine = sim.get(id);
        let (cycle, time) = (machine.cycles(), machine.local_time());
        sim.settle(time)?;
        sim.round_of(id, time, |machine, cx| {
            machine.chip.check_started()?;
            // The core starts again, and may have been blocked: polling it
            // lets it run.
            cx.wake_at(time);
            machine.reset(cx, cycle, cause)
        })
        .map_err(|fault| sim.of_device(id.device(), fault))?;
        // Pins the reset changed may be ones a peripheral watches.
        sim.settle(time)
    }

    fn reset(&mut self, cx: &mut DeviceCx, cycle: u64, cause: Reset) -> Result<(), ComponentFault> {
        let reset = self.chip.reset(cx, &mut self.mem, cycle, cause);
        self.chip_reset_follow();
        reset
    }

    /// Reset the core if the chip was reset since the machine last looked.
    /// An instruction that waited for the chip is abandoned. Whether it was.
    fn chip_reset_follow(&mut self) -> bool {
        let powered = std::mem::take(&mut self.chip.core_powered);
        if !std::mem::take(&mut self.chip.core_reset) {
            return false;
        }
        self.instruction_abandon();
        if powered {
            self.cpu.power_on(&mut self.mem);
        } else {
            self.cpu.reset(&mut self.mem);
        }
        true
    }

    /// The net of a pad, by name, such as `"PB5"`.
    pub fn pad(&self, name: &str) -> Result<NetId, NoSuchPad> {
        self.pads.get(name).copied().ok_or_else(|| NoSuchPad {
            chip: self.name.clone(),
            pad: name.to_owned(),
            pads: self.pads.keys().cloned().collect(),
        })
    }

    /// The net of a supply pin, by its name in the package, such as `"7"`,
    /// if the chip's description has the pin and it is on a net.
    pub fn supply(&self, pin: &str) -> Option<NetId> {
        self.supplies.get(pin).copied()
    }

    /// The chip's pads and their nets, by name.
    pub fn pads(&self) -> impl Iterator<Item = (&str, NetId)> {
        self.pads.iter().map(|(name, &net)| (&name[..], net))
    }

    /// Core clock cycles since power-on.
    pub fn cycles(&self) -> u64 {
        self.parked.map_or(self.cpu.now(), |parked| parked.reached)
    }

    /// The next cycle at which something wakes the chip: a peripheral, or
    /// the core itself.
    fn wake_time(&self) -> Option<Time> {
        self.chip.wake_time(self.cpu.next_event())
    }

    /// What a chip that stands still does, as its supply is off or it waits for
    /// its clock: nothing, until it is polled.
    fn stand_still(&mut self) -> Result<Option<Activity>, ComponentFault> {
        let Some(wake) = self.chip.stands_still() else { return Ok(None) };
        if self.chip.is_off()
            && let Some(fault) = self.chip.fault.take()
        {
            return Err(fault);
        }
        Ok(Some(Activity::Blocked { wake }))
    }

    /// Do the next thing. Everything due at the current cycle has happened.
    /// A chip held in reset does nothing until it is let go.
    fn advance(&mut self) -> Result<Activity, ComponentFault> {
        if let Some(fault) = self.chip.fault.take() {
            return Err(fault);
        }
        self.chip_reset_follow();
        if self.chip.held {
            return Ok(Activity::Blocked { wake: self.wake_time() });
        }
        if let Some(address) = self.chip.start_from.take() {
            self.cpu.start_from(address);
        }
        if self.parked.is_some() {
            return self.carry_on_parked();
        }
        self.event_pass();
        let lines = self.chip.io.interrupts(self.cpu.now());
        let step = self.cpu.advance(lines, &mut self.mem, &self.chip)?;
        Ok(self.activity(step))
    }

    /// The instruction in progress waits for a peripheral's answer to its
    /// access: carry on with the answer if it has come. Until then the
    /// core is blocked, and a poll of the chip may bring the answer.
    fn carry_on_parked(&mut self) -> Result<Activity, ComponentFault> {
        let Some((cycle, answer)) = self.chip.answer.take() else {
            // Only a peripheral ends the wait. The core's own events,
            // such as its timer's, wait with the instruction.
            return Ok(Activity::Blocked { wake: self.chip.wake_time(None) });
        };
        // The access took that much longer, and so does the instruction.
        // The core carries on where the simulation has let the wait get
        // to, if that is later than the answer.
        let Parked { asked, reached } = self.parked.take().expect("the instruction waits");
        self.cpu.skip_until(self.cpu.now() + (cycle.max(reached) - asked));
        let step = self.cpu.resume(answer, &mut self.mem, &self.chip)?;
        Ok(self.activity(step))
    }

    /// What the core's step comes to for the simulation.
    fn activity(&mut self, step: Step) -> Activity {
        if let Step::Waiting(cycle, request) = step {
            self.waiting = Some((cycle, request));
            return Activity::Waiting(self.chip.clock().time_of_edge(cycle));
        }
        // The instruction is over: a halt it asked for starts now.
        let halt = std::mem::take(&mut self.chip.halt);
        if halt > 0 {
            self.cpu.skip_until(self.cpu.now() + halt);
        }
        match step {
            Step::Idle(period) => self.blocked(period),
            _ => Activity::Running,
        }
    }

    /// Give the core the event that a peripheral sent it, if one did.
    fn event_pass(&mut self) {
        if std::mem::take(&mut self.chip.event) {
            self.cpu.event_receive();
        }
    }

    /// The core is idle. It is blocked unless an interrupt ends that now.
    fn blocked(&mut self, period: u64) -> Activity {
        self.event_pass();
        if self.cpu.has_work(self.chip.io.interrupts(self.cpu.now())) {
            return Activity::Running;
        }
        self.idle_period = period;
        Activity::Blocked { wake: self.wake_time() }
    }

    /// Perform an access to the peripherals at `cycle`, in a round of the
    /// simulation's. An address no peripheral has is up to the memory.
    pub(super) fn access(
        &mut self,
        cx: &mut DeviceCx,
        cycle: u64,
        access: IoAccess,
    ) -> Result<u32, ComponentFault> {
        match self.chip.perform(cx, &mut self.mem, cycle, |io, bus| io.access(access, bus))? {
            Some(value) => Ok(value),
            None => self.mem.unclaimed(access),
        }
    }
}

impl<C: Core> Device for Machine<C> {
    fn poll(&mut self, cx: &mut DeviceCx) {
        self.chip.poll(cx, &mut self.mem);
        self.chip_reset_follow();
        if !self.chip.started() {
            return;
        }
        self.stood = None;
        // Polling a blocked core unblocks it, so what is due now needs no
        // wake: the core sees it when it runs.
        if let Some(time) = self.wake_time().filter(|&time| time > cx.time) {
            cx.wake_at(time);
        }
    }
}

impl<C: Core> Cpu for Machine<C> {
    fn local_time(&self) -> Time {
        if let Some(time) = self.stood {
            return time;
        }
        // Edge 0 has its time before the clock has a frequency.
        self.chip.domains.chip().time_of_edge(self.cycles())
    }

    fn cycles(&self) -> u64 {
        Machine::cycles(self)
    }

    fn step(&mut self) -> Result<Activity, ComponentFault> {
        if let Some(activity) = self.stand_still()? {
            return Ok(activity);
        }
        self.chip.check_started()?;
        self.advance()
    }

    fn execute(&mut self, limit: Time) -> Result<Activity, ComponentFault> {
        if let Some(activity) = self.stand_still()? {
            return Ok(activity);
        }
        self.chip.check_started()?;
        // Until the core waits for the chip, nothing outside it can change,
        // so neither can the limit, in cycles.
        let limit = self.chip.clock().edge_at_or_after(limit);
        loop {
            let activity = self.advance()?;
            if activity != Activity::Running || self.cpu.now() >= limit {
                return Ok(activity);
            }
        }
    }

    fn resume(&mut self, cx: &mut DeviceCx) -> Result<Activity, ComponentFault> {
        let Some((cycle, request)) = self.waiting.take() else {
            // A reset or the loss of the supply has ended the instruction
            // since. The core's clock catches up with the time of its access.
            if self.chip.stands_still().is_none() {
                self.cpu.skip_until(self.chip.clock().edge_at_or_after(cx.time));
            }
            return self.step();
        };
        if let Request::Reset(what) = request {
            let mem = &mut self.mem;
            if !self.chip.perform(cx, mem, cycle, Io::reset_requested) {
                return Err(ComponentFault::Unmodelled { what });
            }
            self.chip_reset_follow();
            return self.advance();
        }
        let answer = match request {
            Request::Access(access) => self.access(cx, cycle, access),
            Request::Acknowledge(vector) => {
                self.chip.perform(cx, &mut self.mem, cycle, |io, bus| io.acknowledge(vector, bus));
                Ok(0)
            }
            Request::Sleep(mode) => {
                self.chip.clock_stopped = mode.is_some_and(C::stops_clock);
                let mem = &mut self.mem;
                self.chip.perform(cx, mem, cycle, |io, bus| io.sleep(mode, bus)).map(|()| 0)
            }
            Request::Signal(id, signal) => {
                let mem = &mut self.mem;
                self.chip.perform(cx, mem, cycle, |io, bus| io.signal(id, signal, bus)).map(|()| 0)
            }
            Request::Report(kind, by) => {
                let time = self.chip.clock().time_of_edge(cycle);
                cx.report(Finding { kind, net: None, time, by, component: () });
                Ok(0)
            }
            Request::Reset(_) => unreachable!("a reset request is served above"),
        };
        // A reset that the request set off ends the instruction, but does not
        // hide a fault.
        if self.chip_reset_follow() {
            answer?;
            return self.advance();
        }
        // The peripheral answers later: the instruction waits for that.
        if answer.is_ok() && (self.chip.deferred || self.chip.answer.is_some()) {
            self.parked = Some(Parked { asked: cycle, reached: cycle });
            return self.carry_on_parked();
        }
        self.chip.deferred = false;
        let step = self.cpu.resume(answer, &mut self.mem, &self.chip)?;
        Ok(self.activity(step))
    }

    fn idle_until(&mut self, until: Time) {
        // One whose wait is just over has not started either, and has to be at
        // `until` to stop with its fault then.
        if !self.chip.started() {
            self.stood = Some(until);
            if let Some(edge) = self.chip.stand_until(until) {
                self.cpu.skip_until(edge);
            }
            return;
        }
        let target = self.chip.clock().edge_at_or_after(until);
        // The core's own clock stays where its instruction began, until
        // the answer says how long the instruction took.
        if let Some(parked) = &mut self.parked {
            parked.reached = parked.reached.max(target);
            return;
        }
        let now = self.cpu.now();
        if target > now {
            self.cpu.skip_until(now + (target - now).div_ceil(self.idle_period) * self.idle_period);
        }
    }
}
