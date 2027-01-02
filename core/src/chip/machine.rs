//! A chip and its core, as a device in a simulation: the core runs ahead,
//! and waits for the simulation when it reaches outside itself.

use std::collections::{BTreeMap, BTreeSet};

use microsim_loader::{LoadError, Segment};

use super::crossbar::When;
use super::outage::PowerSwitch;
use super::power::{power, supplies_watch, wire_own_supplies};
use super::speed::SpeedCheck;
use super::{BuildError, Chip, Core, ForCore, Io, IoAccess, Memory, NoSuchPad, Request, Step};
use crate::fault::{ComponentFault, Fault};
use crate::finding::Finding;
use crate::lines::Lines;
use crate::part::Part;
use crate::peripheral::{BusCx, CoreReset, Reset, Rights};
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

/// How far a core has got.
struct Progress {
    /// While idle: the core is in a loop of this many cycles that changes
    /// nothing, so it may only skip time in multiples of it.
    idle_period: u64,
    /// Its last instruction was a loop that changes nothing.
    loops: bool,
    /// What the instruction being executed waits for, and its cycle.
    waiting: Option<(u64, Request)>,
    /// The instruction in progress waits for a peripheral to answer its
    /// access. See [`BusCx::defer`].
    parked: Option<Parked>,
    state: State,
}

impl Progress {
    const START: Progress = Progress {
        idle_period: 1,
        loops: false,
        waiting: None,
        parked: None,
        state: State::Running,
    };
}

/// What a core is up to, if it does not wait for an access.
#[derive(Clone, Copy, PartialEq, Eq)]
enum State {
    Running,
    /// In the middle of an instruction that lets the other core go first up to
    /// this cycle. See [`Step::Paused`].
    Paused(u64),
    /// Asleep, or in a loop that changes nothing.
    Idle,
    /// Idle, but the chip was polled, so at this cycle the core looks whether
    /// it has something to do.
    Polled(u64),
    /// Held in reset alone. See [`BusCx::core_reset`].
    ///
    /// [`BusCx::core_reset`]: crate::peripheral::BusCx::core_reset
    Held,
}

/// How a chip has its second core. See [`Machine::with_second_core`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SecondCore {
    /// The interrupt lines, among the chip's first 64, that the core does not
    /// share with the first.
    ///
    /// For each of them it has a line of its own instead: that of line n is the
    /// chip's line [`own_from`](SecondCore::own_from) + n.
    pub own: u64,
    /// Where the lines for those start. Neither core has a line from there on.
    pub own_from: u32,
    /// The core starts out held in reset, until a peripheral lets it out with
    /// [`BusCx::core_reset`].
    ///
    /// [`BusCx::core_reset`]: crate::peripheral::BusCx::core_reset
    pub held: bool,
}

impl SecondCore {
    /// The interrupt lines of the core numbered `core`.
    fn lines(&self, lines: &Lines, core: usize) -> Lines {
        let &[low, high, ..] = lines.words();
        if self.own == 0 {
            return *lines;
        }
        let all = u128::from(high) << 64 | u128::from(low);
        let shared = (all & ((1 << self.own_from) - 1)) as u64;
        let own = (all >> self.own_from) as u64 & self.own;
        Lines::from_word(if core == 0 { shared } else { shared & !self.own | own }, 0)
    }
}

/// The second core of a chip that has two.
struct Second<C> {
    cpu: C,
    progress: Progress,
    is: SecondCore,
    /// The chip's interrupt lines as the core last saw them, when it became or
    /// stayed idle. See [`Machine::sees_nothing_new`].
    seen: Option<Lines>,
}

/// A core's next step in the order in which the cores of a chip act: its cycle,
/// its rank among those of the same cycle, and the core.
///
/// A write to a peripheral takes effect at the edge with which its cycle
/// starts, so it is before what the other core does in that cycle, and a read
/// comes after. Of two alike, the first core's is first.
type Turn = (u64, Rank, usize);

/// The rank of a [`Turn`], from the first.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum Rank {
    AtEdge,
    Instruction,
    Read,
}

/// The two parts of the core numbered `core`.
fn part<'a, C>(
    cpu: &'a mut C,
    progress: &'a mut Progress,
    second: &'a mut Option<Box<Second<C>>>,
    core: usize,
) -> (&'a mut C, &'a mut Progress) {
    match second {
        Some(second) if core == 1 => (&mut second.cpu, &mut second.progress),
        _ => (cpu, progress),
    }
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
    /// The core, or the first of two. See [`Machine::core`].
    pub cpu: C,
    pub mem: C::Memory,
    pub chip: Chip,
    /// How far `cpu` has got.
    progress: Progress,
    second: Option<Box<Second<C>>>,
    /// The time at which the cores of a chip with two stand, if neither has a
    /// step at it: an access that one waits for comes later, and something may
    /// wake the other before.
    stand: Option<Time>,
    /// The time to which the chip has stood still, until it starts or an edge
    /// of its clock that was put off comes. That may be before the edge that
    /// the core has reached.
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
            progress: Progress::START,
            second: None,
            stand: None,
            stood: None,
            pads,
            supplies: BTreeMap::new(),
        }
    }

    /// Give the chip `cpu` as a second core, as `second` has it. It reaches the
    /// same memory and peripherals as the first.
    ///
    /// The cores take turns, the one furthest behind first, an instruction at a
    /// time, or a word at a time for an instruction that moves several. In the
    /// same cycle, the first core goes first.
    #[must_use]
    pub fn with_second_core(mut self, cpu: C, second: SecondCore) -> Self {
        assert!(second.own_from <= 64, "the second core's lines start in the first 64");
        let state = if second.held { State::Held } else { State::Running };
        let progress = Progress { state, ..Progress::START };
        self.second = Some(Box::new(Second { cpu, progress, is: second, seen: None }));
        self
    }

    /// How many cores the chip has: one or two.
    pub fn core_count(&self) -> usize {
        1 + usize::from(self.second.is_some())
    }

    /// The core numbered `core`, from 0: the first is [`Machine::cpu`].
    ///
    /// # Panics
    ///
    /// If the chip does not have as many.
    pub fn core(&self, core: usize) -> &C {
        match (core, &self.second) {
            (0, _) => &self.cpu,
            (1, Some(second)) => &second.cpu,
            _ => panic!("the {} has no core {core}", self.name),
        }
    }

    /// The core numbered `core`, to change it: see [`Machine::core`].
    ///
    /// # Panics
    ///
    /// If the chip does not have as many.
    pub fn core_mut(&mut self, core: usize) -> &mut C {
        match (core, &mut self.second) {
            (0, _) => &mut self.cpu,
            (1, Some(second)) => {
                // Whoever changes it may give it something to do.
                second.seen = None;
                &mut second.cpu
            }
            _ => panic!("the {} has no core {core}", self.name),
        }
    }

    /// The core numbered `core`, and how far it has got.
    fn part(&mut self, core: usize) -> (&mut C, &mut Progress) {
        part(&mut self.cpu, &mut self.progress, &mut self.second, core)
    }

    /// How far the core numbered `core` has got.
    fn progress(&self, core: usize) -> &Progress {
        match &self.second {
            Some(second) if core == 1 => &second.progress,
            _ => &self.progress,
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

    /// Load a firmware image and reset the core, or both, as at power-on. The
    /// peripherals stay as they are: load into a chip that has not run, or
    /// reset it with [`Machine::reset_in`] after.
    pub fn load(&mut self, segments: &[Segment]) -> Result<(), LoadError> {
        self.mem.load(segments, &mut self.chip.io)?;
        self.core_reset();
        Ok(())
    }

    /// Reset the core alone, or both of a chip with two. The peripherals stay
    /// as they are. An instruction that waits for one of them is abandoned, and
    /// does not get its answer.
    pub fn core_reset(&mut self) {
        for core in 0..self.core_count() {
            self.chip.instruction_abandon(core);
            self.instruction_abandon(core);
            part(&mut self.cpu, &mut self.progress, &mut self.second, core).0.reset(&mut self.mem);
        }
    }

    /// The core numbered `core` is about to start again, unless it is held in
    /// reset: forget the instruction in progress.
    fn instruction_abandon(&mut self, core: usize) {
        let (cpu, progress) = self.part(core);
        // The core's clock catches up with the wait that this ends.
        if let Some(parked) = progress.parked {
            cpu.skip_until(parked.reached);
        }
        let held = progress.state == State::Held;
        *progress =
            Progress { state: if held { State::Held } else { State::Running }, ..Progress::START };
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
        self.resets_follow(0);
        reset
    }

    /// Reset the cores if the chip was reset since the machine last looked, and
    /// then hold or let out the core that a peripheral says to.
    /// An instruction that waited for the chip is abandoned. Whether that of
    /// the core numbered `asked` was.
    fn resets_follow(&mut self, asked: usize) -> bool {
        let reset = self.chip_reset_follow();
        if self.second.is_none() {
            let restarts =
                |core: &ForCore| matches!(core.reset, None | Some((_, CoreReset::Restart)));
            let restarts = self.chip.for_cores.iter().all(restarts);
            assert!(restarts, "a peripheral holds one core of a chip that does not have two");
        }
        if self.chip.clocks_changed {
            self.counts_pass();
        }
        self.core_resets_follow(asked) || reset
    }

    /// Tell the cores that count a clock besides their own of its edges.
    #[cold]
    fn counts_pass(&mut self) {
        self.chip.clocks_changed = false;
        for core in 0..self.core_count() {
            if let Some(count) = self.chip.count_of(core) {
                self.part(core).0.count_set(count);
            }
        }
    }

    /// Reset the cores if the chip was reset since the machine last looked.
    /// Whether it was.
    fn chip_reset_follow(&mut self) -> bool {
        let powered = std::mem::take(&mut self.chip.core_powered);
        if !std::mem::take(&mut self.chip.core_reset) {
            return false;
        }
        for core in 0..self.core_count() {
            self.instruction_abandon(core);
            let reached = self.chip.last_reset().map(|(_, cycle)| cycle);
            let reached = reached.filter(|_| self.second.is_some());
            let (cpu, _) = part(&mut self.cpu, &mut self.progress, &mut self.second, core);
            // The cores have not got equally far, and one may have slept.
            if let Some(cycle) = reached {
                cpu.skip_until(cycle.max(cpu.now()));
            }
            if powered {
                cpu.power_on(&mut self.mem);
            } else {
                cpu.reset(&mut self.mem);
            }
        }
        true
    }

    /// Hold the cores in reset that a peripheral says to, let out others and
    /// restart others.
    /// Whether that ended the instruction of the core numbered `asked`.
    fn core_resets_follow(&mut self, asked: usize) -> bool {
        let mut ended = false;
        for core in 0..self.core_count() {
            let Some((cycle, reset)) = self.chip.for_cores[core].reset.take() else { continue };
            if reset == CoreReset::Restart {
                if self.progress(core).state == State::Held {
                    continue;
                }
                self.chip.instruction_abandon(core);
                self.instruction_abandon(core);
                let (cpu, _) = part(&mut self.cpu, &mut self.progress, &mut self.second, core);
                cpu.skip_until(cycle.max(cpu.now()));
                cpu.reset(&mut self.mem);
                ended |= core == asked;
            } else if reset == CoreReset::Hold {
                self.chip.instruction_abandon(core);
                self.instruction_abandon(core);
                self.part(core).1.state = State::Held;
                ended |= core == asked;
            } else if self.progress(core).state == State::Held {
                let (cpu, progress) =
                    part(&mut self.cpu, &mut self.progress, &mut self.second, core);
                progress.state = State::Running;
                cpu.skip_until(cycle.max(cpu.now()));
                let CoreReset::ReleaseWith(table) = reset else {
                    cpu.reset(&mut self.mem);
                    continue;
                };
                if let Err(fault) = cpu.reset_with(table, &mut self.mem) {
                    self.chip.fault.get_or_insert(fault);
                }
            }
        }
        ended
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

    /// Core clock cycles since power-on: of a chip with two cores, those that
    /// the one furthest behind has reached.
    pub fn cycles(&self) -> u64 {
        if self.second.is_some() {
            return self.cycles_of_both();
        }
        self.progress.parked.map_or(self.cpu.now(), |parked| parked.reached)
    }

    /// The next cycle at which something wakes the chip: a peripheral, or
    /// an idle core itself.
    fn wake_time(&self) -> Option<Time> {
        self.chip.wake_time(self.core_event())
    }

    /// The next cycle at which an idle core itself has something to do.
    fn core_event(&self) -> Option<u64> {
        let Some(second) = &self.second else { return self.cpu.next_event() };
        let cores = [(&self.cpu, &self.progress), (&second.cpu, &second.progress)];
        let idle = cores.into_iter().filter(|(_, progress)| progress.state == State::Idle);
        idle.filter_map(|(cpu, _)| cpu.next_event()).min()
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

    /// The time that the cores have got to, if what they do next waits for an
    /// edge of the clock that was put off.
    fn put_off(&self, next: u64) -> Option<Time> {
        let (_, had) = self.chip.put_off.filter(|&(edge, _)| next >= edge)?;
        Some(self.stood.unwrap_or(had))
    }

    /// `activity`, unless what it goes on with waits for an edge of the clock
    /// that was put off. Then the cores are blocked until the edge comes.
    #[inline]
    fn unless_put_off(&self, activity: Activity) -> Activity {
        // Rarely so, and this is asked after every step.
        match self.chip.put_off {
            None => activity,
            Some((edge, _)) => self.activity_put_off(activity, edge),
        }
    }

    #[cold]
    fn activity_put_off(&self, activity: Activity, edge: u64) -> Activity {
        let next = match (&self.second, self.progress.waiting) {
            (Some(_), _) => self.turn_next().map_or(0, |(cycle, ..)| cycle),
            (None, Some((cycle, _))) => cycle,
            (None, None) => self.cycles(),
        };
        if matches!(activity, Activity::Blocked { .. }) || self.put_off(next).is_none() {
            return activity;
        }
        let comes = self.chip.clock().time_of_edge(edge);
        let wake = self.chip.wake_time(None).map_or(comes, |wake| wake.min(comes));
        Activity::Blocked { wake: Some(wake) }
    }

    /// What the cores come to before they execute, if they cannot: the chip
    /// stands still or cannot start, they wait for an edge of the clock that
    /// was put off, or the only core has waited for one in an access.
    fn execute_check(&mut self) -> Result<Option<Activity>, ComponentFault> {
        if let Some(activity) = self.stand_still()? {
            return Ok(Some(activity));
        }
        self.chip.check_started()?;
        if let blocked @ Activity::Blocked { .. } = self.unless_put_off(Activity::Running) {
            return self.chip.fault.take().map_or(Ok(Some(blocked)), Err);
        }
        let waiting = self.progress.waiting.filter(|_| self.second.is_none());
        Ok(waiting.map(|(cycle, _)| Activity::Waiting(self.chip.clock().time_of_edge(cycle))))
    }

    /// See to what the chip has for the cores before they go on. What a chip
    /// that is held in reset comes to: nothing, until it is let go.
    fn chip_follow(&mut self) -> Result<Option<Activity>, ComponentFault> {
        if let Some(fault) = self.chip.fault.take() {
            return Err(fault);
        }
        self.resets_follow(0);
        if self.chip.held {
            return Ok(Some(Activity::Blocked { wake: self.wake_time() }));
        }
        if let Some(address) = self.chip.start_from.take() {
            self.cpu.start_from(address);
        }
        Ok(None)
    }

    /// Have the only core do the next thing. Everything due at the current
    /// cycle has happened.
    fn advance(&mut self) -> Result<Activity, ComponentFault> {
        if let Some(activity) = self.chip_follow()? {
            return Ok(activity);
        }
        if self.progress.parked.is_some() {
            return self.carry_on_parked(0);
        }
        self.core_advance(0)
    }

    /// Have the core numbered `core` take an interrupt, or execute an
    /// instruction.
    fn core_advance(&mut self, core: usize) -> Result<Activity, ComponentFault> {
        self.event_pass(core);
        let lines = self.chip.io.interrupts(self.core(core).now());
        let step = match &mut self.second {
            None => self.cpu.advance(lines, &mut self.mem, &self.chip)?,
            Some(second) => {
                self.chip.core = core;
                let lines = second.is.lines(lines, core).without(self.chip.hidden[core]);
                let cpu = if core == 1 { &mut second.cpu } else { &mut self.cpu };
                cpu.advance(&lines, &mut self.mem, &self.chip)?
            }
        };
        if let Some(crossbar) = &mut self.chip.crossbar {
            crossbar.notes_take(core);
        }
        Ok(self.activity(core, step))
    }

    /// Have the core numbered `core` carry on with the instruction that waits.
    fn core_resume(
        &mut self,
        core: usize,
        answer: Result<u32, ComponentFault>,
    ) -> Result<Activity, ComponentFault> {
        self.chip.core = core;
        let (cpu, _) = part(&mut self.cpu, &mut self.progress, &mut self.second, core);
        let step = cpu.resume(answer, &mut self.mem, &self.chip)?;
        if let Some(crossbar) = &mut self.chip.crossbar {
            crossbar.notes_take(core);
        }
        Ok(self.activity(core, step))
    }

    /// The instruction in progress waits for a peripheral's answer to its
    /// access: carry on with the answer if it has come. Until then the
    /// core is blocked, and a poll of the chip may bring the answer.
    fn carry_on_parked(&mut self, core: usize) -> Result<Activity, ComponentFault> {
        let Some((cycle, answer)) = self.chip.for_cores[core].answer.take() else {
            // Only a peripheral ends the wait. The core's own events,
            // such as its timer's, wait with the instruction.
            return Ok(Activity::Blocked { wake: self.chip.wake_time(None) });
        };
        // The access took that much longer, and so does the instruction.
        // The core carries on where the simulation has let the wait get
        // to, if that is later than the answer.
        let (cpu, progress) = self.part(core);
        let Parked { asked, reached } = progress.parked.take().expect("the instruction waits");
        cpu.skip_until(cpu.now() + (cycle.max(reached) - asked));
        self.core_resume(core, answer)
    }

    /// What a step of the core numbered `core` comes to for the simulation, if
    /// it is the only one.
    fn activity(&mut self, core: usize, step: Step) -> Activity {
        if self.second.is_some() && self.part(core).0.event_sent_take() {
            let other = 1 - core;
            self.chip.for_cores[other].event = true;
            let cycle = self.core(core).now();
            self.look(other, cycle);
        }
        let halt = &mut self.chip.for_cores[core].halt;
        let (cpu, progress) = part(&mut self.cpu, &mut self.progress, &mut self.second, core);
        progress.state = State::Running;
        progress.loops = matches!(step, Step::Idle(period) if period > 1);
        match step {
            Step::Waiting(cycle, request) => {
                progress.waiting = Some((cycle, request));
                return Activity::Waiting(self.chip.clock().time_of_edge(cycle));
            }
            Step::Paused(cycle) => {
                progress.state = State::Paused(cycle);
                return Activity::Running;
            }
            Step::Running | Step::Idle(_) => {}
        }
        // The instruction is over: a halt it asked for starts now.
        let halt = std::mem::take(halt);
        if halt > 0 {
            cpu.skip_until(cpu.now() + halt);
        }
        match step {
            Step::Idle(period) => self.blocked(core, period),
            _ => Activity::Running,
        }
    }

    /// Give the core numbered `core` the event that a peripheral, or the other
    /// core, sent it, if one did, and what peripherals told it.
    fn event_pass(&mut self, core: usize) {
        if std::mem::take(&mut self.chip.for_cores[core].event) {
            self.part(core).0.event_receive();
        }
        if !self.chip.for_cores[core].signals.is_empty() {
            self.signals_pass(core);
        }
    }

    #[cold]
    fn signals_pass(&mut self, core: usize) {
        for signal in std::mem::take(&mut self.chip.for_cores[core].signals) {
            self.part(core).0.signal(signal);
        }
    }

    /// The core numbered `core` is idle. It is blocked unless an interrupt ends
    /// that now.
    fn blocked(&mut self, core: usize, period: u64) -> Activity {
        if self.core_has_work(core) || period > 1 && self.fetches_matter(core) {
            return Activity::Running;
        }
        let (_, progress) = self.part(core);
        progress.idle_period = period;
        progress.state = State::Idle;
        Activity::Blocked { wake: self.wake_time() }
    }

    /// Whether others wait for the fetches of the core numbered `core`, or
    /// count them, so that it has to go round even a loop that changes nothing.
    /// Two cores in such loops do not matter to each other.
    fn fetches_matter(&self, core: usize) -> bool {
        let other = 1 - core;
        self.chip.crossbar.as_ref().is_some_and(|crossbar| {
            crossbar.concerns() || crossbar.is_live(other) && !self.progress(other).loops
        })
    }

    /// Whether an interrupt or an event ends the idling of the core numbered
    /// `core` at the cycle it has reached.
    fn core_has_work(&mut self, core: usize) -> bool {
        self.event_pass(core);
        let lines = self.chip.io.interrupts(self.core(core).now());
        match &mut self.second {
            None => self.cpu.has_work(lines),
            Some(second) => {
                let own = second.is.lines(lines, core).without(self.chip.hidden[core]);
                if core == 0 {
                    return self.cpu.has_work(&own);
                }
                second.seen = Some(*lines);
                second.cpu.has_work(&own)
            }
        }
    }

    /// Let time pass to `cycle` for the core numbered `core`, which is idle.
    fn idle_skip(&mut self, core: usize, cycle: u64) {
        let (cpu, progress) = self.part(core);
        let now = cpu.now();
        if cycle > now {
            let period = progress.idle_period;
            cpu.skip_until(now + (cycle - now).div_ceil(period) * period);
        }
    }

    /// Do what the instruction of the core numbered `core` waits for, at
    /// `cycle`, and have the core carry on with the answer. `None` if there is
    /// nothing to carry on with, as after a reset.
    fn request_serve(
        &mut self,
        cx: &mut DeviceCx,
        core: usize,
        cycle: u64,
        request: Request,
    ) -> Result<Option<Activity>, ComponentFault> {
        self.chip.core = core;
        if let Request::Reset(what) = request {
            let mem = &mut self.mem;
            if !self.chip.perform(cx, mem, cycle, Io::reset_requested) {
                return Err(ComponentFault::Unmodelled { what });
            }
            self.resets_follow(core);
            return Ok(None);
        }
        let answer = match request {
            Request::Access(access) => self.access(cx, cycle, access, Rights::ALL),
            Request::AccessAs(access, rights) => self.access(cx, cycle, access, rights),
            Request::Acknowledge(vector) => {
                self.chip.perform(cx, &mut self.mem, cycle, |io, bus| io.acknowledge(vector, bus));
                Ok(0)
            }
            Request::Sleep(mode) => {
                self.chip.clock_stopped = mode.is_some_and(C::stops_clock);
                let wakes_at = match mode {
                    Some(_) => None,
                    None => self.core(core).wakes_at(),
                };
                let sleep = |io: &mut Io, bus: &mut BusCx| {
                    bus.wakes_at_set(wakes_at);
                    io.sleep(mode, bus)
                };
                self.chip.perform(cx, &mut self.mem, cycle, sleep).map(|()| 0)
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
        if self.resets_follow(core) {
            answer?;
            return Ok(None);
        }
        // The peripheral answers later: the instruction waits for that.
        let from_chip = &mut self.chip.for_cores[core];
        if answer.is_ok() && (from_chip.deferred || from_chip.answer.is_some()) {
            self.part(core).1.parked = Some(Parked { asked: cycle, reached: cycle });
            return self.carry_on_parked(core).map(Some);
        }
        from_chip.deferred = false;
        self.core_resume(core, answer).map(Some)
    }

    /// Perform an access to the peripherals at `cycle`, in a round of the
    /// simulation's. An address no peripheral has is up to the memory.
    pub(super) fn access(
        &mut self,
        cx: &mut DeviceCx,
        cycle: u64,
        access: IoAccess,
        rights: Rights,
    ) -> Result<u32, ComponentFault> {
        let make = |io: &mut Io, bus: &mut BusCx| {
            let by = bus.rights_set(rights);
            let made = io.access(access, bus);
            bus.rights_set(by);
            made
        };
        match self.chip.perform(cx, &mut self.mem, cycle, make)? {
            Some(value) => Ok(value),
            None => self.mem.unclaimed(access),
        }
    }
}

/// What a chip with two cores does.
impl<C: Core> Machine<C> {
    /// The next step of the core numbered `core`, if it is not idle, held in
    /// reset, or waiting for a peripheral's answer that has not come.
    fn turn(&self, core: usize) -> Option<Turn> {
        let progress = self.progress(core);
        if let Some((cycle, request)) = progress.waiting {
            let reads = matches!(
                request,
                Request::Access(IoAccess::Read(..)) | Request::AccessAs(IoAccess::Read(..), _)
            );
            return Some((cycle, if reads { Rank::Read } else { Rank::AtEdge }, core));
        }
        let cycle = match (progress.parked, progress.state) {
            (Some(parked), _) => {
                let (answered, _) = self.chip.for_cores[core].answer.as_ref()?;
                parked.reached.max(*answered)
            }
            (None, State::Paused(cycle) | State::Polled(cycle)) => cycle,
            (None, State::Running) => self.core(core).now(),
            (None, State::Idle | State::Held) => return None,
        };
        Some((cycle, Rank::Instruction, core))
    }

    /// The next step of either core: also an idle one's, at the next event of
    /// its own.
    fn turn_next(&self) -> Option<Turn> {
        match (self.turn_or_event(0), self.turn_or_event(1)) {
            (Some(first), Some(second)) => Some(first.min(second)),
            (first, second) => first.or(second),
        }
    }

    /// The next step of the core numbered `core`, also if it is idle and has an
    /// event of its own to come.
    fn turn_or_event(&self, core: usize) -> Option<Turn> {
        self.turn(core).or_else(|| {
            if self.progress(core).state != State::Idle {
                return None;
            }
            let cpu = self.core(core);
            let event = cpu.next_event().filter(|&event| event > cpu.now())?;
            Some((event, Rank::Instruction, core))
        })
    }

    fn cycles_of_both(&self) -> u64 {
        if let Some(time) = self.stand {
            return self.chip.domains.chip().edge_at_or_after(time);
        }
        let turns = [self.turn(0), self.turn(1)].into_iter().flatten();
        let slept = |core| {
            let progress = self.progress(core);
            progress.parked.map_or(self.core(core).now(), |parked| parked.reached)
        };
        turns.map(|(cycle, ..)| cycle).min().unwrap_or_else(|| slept(0).max(slept(1)))
    }

    /// What the cores come to for the simulation after a step.
    fn activity_of_both(&self) -> Activity {
        if self.turn_or_event(0).is_some() || self.turn_or_event(1).is_some() {
            return Activity::Running;
        }
        Activity::Blocked { wake: self.wake_time() }
    }

    /// The core numbered `core` sees whether it has something to do at `cycle`,
    /// if it is idle.
    fn look(&mut self, core: usize, cycle: u64) {
        if !matches!(self.progress(core).state, State::Idle | State::Polled(_)) {
            return;
        }
        self.idle_skip(core, cycle);
        let cpu = self.core(core);
        let event = cpu.next_event().is_some_and(|event| event <= cpu.now());
        let changed = std::mem::take(&mut self.chip.io.memory_changed[core]);
        let loops = self.progress(core).idle_period > 1;
        let runs =
            self.core_has_work(core) || event || changed || loops && self.fetches_matter(core);
        self.part(core).1.state = if runs { State::Running } else { State::Idle };
    }

    /// Whether the core numbered `core` is idle and would find nothing to do if
    /// it looked at `cycle`, the edge up to which the chip was polled: no event
    /// was sent to it, no memory has changed, and the interrupt lines are as
    /// when it last looked.
    ///
    /// If they change at the next edge, the chip is polled again then. An event
    /// of the core's own needs no look, as it is a turn: see
    /// [`Machine::turn_or_event`].
    ///
    /// A core that sleeps throughout would otherwise look at every poll of the
    /// chip, which takes about a twentieth of the instructions of a run. This
    /// is only for the second core, as others can change the first,
    /// [`Machine::cpu`], unseen.
    fn sees_nothing_new(&self, core: usize, cycle: u64) -> bool {
        let Some(second) = self.second.as_ref().filter(|_| core == 1) else { return false };
        let Some(seen) = &second.seen else { return false };
        second.progress.state == State::Idle
            && !(second.progress.idle_period > 1 && self.fetches_matter(core))
            && !self.chip.for_cores[core].event
            && self.chip.for_cores[core].signals.is_empty()
            && !self.chip.io.memory_changed[core]
            && self.chip.io.interrupts(cycle) == seen
    }

    /// Have the cores that are idle look, at the edge `cycle`, whether a poll
    /// of the chip gave them something to do. Until that edge it can still be
    /// taken back.
    fn polled(&mut self, cycle: u64) {
        for core in [0, 1] {
            if self.sees_nothing_new(core, cycle) {
                continue;
            }
            let (cpu, progress) = self.part(core);
            if progress.state == State::Idle {
                progress.state = State::Polled(cycle.max(cpu.now()));
            }
        }
    }

    /// Have the chip know until when the core numbered `core` has the memory to
    /// itself, if nothing outside the chip happens before `limit`: until the
    /// other core's next step, or until something can wake the other.
    fn alone_set(&mut self, core: usize, limit: u64) {
        let other = 1 - core;
        let until = match self.turn(other) {
            Some((cycle, ..)) => cycle,
            None if self.progress(other).state == State::Held => u64::MAX,
            None => self.core(other).next_event().map_or(limit, |event| event.min(limit)),
        };
        // The first core goes first in the same cycle.
        self.chip.alone_until = if core == 0 { until } else { until.saturating_sub(1) };
    }

    /// Have the cores wait for each other, and for other bus masters, where the
    /// chip's crossbar says so: put what each does next off until it can. What
    /// happens at `limit` or later is not known yet. Returns whether what comes
    /// next may have to wait for longer than that.
    fn contend(&mut self, limit: u64) -> bool {
        let Some(crossbar) = &mut self.chip.crossbar else { return false };

        let states = [Some(&self.progress), self.second.as_ref().map(|second| &second.progress)];
        for (core, progress) in states.into_iter().enumerate() {
            let quiet = progress.is_none_or(|progress| {
                progress.parked.is_some() || matches!(progress.state, State::Idle | State::Held)
            });
            if quiet {
                crossbar.silence(core);
            }
        }
        for core in 0..self.core_count() {
            // A loop that changed nothing may be in somebody's way now.
            let progress = self.progress(core);
            if progress.state == State::Idle
                && progress.idle_period > 1
                && self.fetches_matter(core)
                && let Some((cycle, ..)) = self.turn(1 - core)
            {
                self.idle_skip(core, cycle);
                self.part(core).1.state = State::Running;
            }
        }
        while self.chip.crossbar.as_ref().is_some_and(|crossbar| crossbar.follows()) {
            let turns = [self.turn(0), self.turn(1)].into_iter().flatten();
            let next = turns.map(|(cycle, ..)| cycle).min().unwrap_or(limit).min(limit);
            let crossbar = self.chip.crossbar.as_mut().expect("the chip has one");
            crossbar.advance(next);
            let late = [0, 1].map(|core| self.lateness(core));
            if late.iter().all(|&(late, _)| late == 0) {
                return late.iter().any(|&(_, waits)| waits);
            }
            for (core, (late, _)) in late.into_iter().enumerate() {
                if late == 0 {
                    continue;
                }
                let (cpu, progress) = self.part(core);
                cpu.skip_until(cpu.now() + late);
                if let Some((cycle, _)) = &mut progress.waiting {
                    *cycle += late;
                }
            }
        }
        false
    }

    /// How much later than it would the core numbered `core` starts its next
    /// instruction, or makes the access that it waits for, and whether it may
    /// be later still.
    fn lateness(&self, core: usize) -> (u64, bool) {
        let (Some(crossbar), progress) = (&self.chip.crossbar, self.progress(core)) else {
            return (0, false);
        };
        let than = |when: Option<When>, after: u64, cycle: u64| {
            when.map_or((0, false), |when| {
                let late = (when.cycle() + after).saturating_sub(cycle);
                (late, matches!(when, When::NotBefore(_)))
            })
        };
        if let Some((cycle, request)) = progress.waiting {
            let (Request::Access(access) | Request::AccessAs(access, _)) = request else {
                return (0, false);
            };
            // A write takes effect at the edge that ends its cycle.
            let after = u64::from(!matches!(access, IoAccess::Read(..)));
            return than(crossbar.data_done(core, access.addr()), after, cycle);
        }
        if progress.parked.is_some() || progress.state != State::Running {
            return (0, false);
        }
        than(crossbar.next_start(core), 0, self.core(core).now())
    }

    /// Have the cores execute in turns until `limit`, or for one step, as
    /// [`Cpu::execute`] and [`Cpu::step`] do.
    fn both_execute(&mut self, limit: Time, once: bool) -> Result<Activity, ComponentFault> {
        let stood = self.stand.take();
        let limit_cycle = self.chip.clock().edge_at_or_after(limit);
        let mut stepped = false;
        loop {
            if let Some(activity) = self.chip_follow()? {
                return Ok(activity);
            }
            let put_off = self.contend(limit_cycle);
            let Some((cycle, _, core)) = self.turn_next() else {
                return Ok(self.activity_of_both());
            };
            // Until the access that a core waits for, something may wake the
            // other, and until the event that an idle core waits for, either.
            let (waits, sleeps) = (
                self.progress(core).waiting.is_some() && self.turn(1 - core).is_none(),
                self.progress(core).state == State::Idle,
            );
            if cycle > limit_cycle && (waits || sleeps) {
                let after = stood.map_or(limit, |stood| stood + Time::from_ps(1));
                self.stand = Some(limit.max(after));
                return Ok(Activity::Running);
            }
            if self.progress(core).waiting.is_some() {
                return Ok(Activity::Waiting(self.chip.clock().time_of_edge(cycle)));
            }
            // What is put off to the limit may have to wait for longer.
            if stepped && (once || cycle >= limit_cycle) || put_off && cycle >= limit_cycle {
                return Ok(Activity::Running);
            }
            stepped = true;
            self.alone_set(core, limit_cycle);
            let (_, progress) = self.part(core);
            match progress.state {
                _ if progress.parked.is_some() => _ = self.carry_on_parked(core)?,
                State::Paused(_) => _ = self.core_resume(core, Ok(0))?,
                State::Idle | State::Polled(_) => self.look(core, cycle),
                _ => {
                    let limit = if once { 0 } else { limit_cycle };
                    if let Some(activity) = self.core_run(core, limit)? {
                        return Ok(activity);
                    }
                }
            }
        }
    }

    /// Have the core numbered `core`, whose turn it is, execute an instruction,
    /// and go on until `limit` for as long as the next turn is its own too.
    ///
    /// What the other core does next stays the same meanwhile, unless this one
    /// sends it an event. So it is worked out once, not for each instruction,
    /// which makes a chip whose other core sleeps about as fast as one that
    /// does not have it.
    ///
    /// What that comes to for the simulation, if it is an access that is the
    /// next turn, and `None` if the next turn is still to be found.
    fn core_run(&mut self, core: usize, limit: u64) -> Result<Option<Activity>, ComponentFault> {
        let other = 1 - core;
        let state = self.progress(other).state;
        let until = self.turn_or_event(other).map_or(limit, |(cycle, ..)| cycle.min(limit));
        loop {
            let activity = self.core_advance(core)?;
            if self.chip.crossbar.as_ref().is_some_and(|crossbar| crossbar.follows()) {
                return Ok(None);
            }
            if let Some((cycle, _)) = self.progress(core).waiting {
                return Ok((cycle < until).then_some(activity));
            }
            if activity != Activity::Running
                || self.progress(core).state != State::Running
                || self.progress(other).state != state
                || self.core(core).now() >= until
            {
                return Ok(None);
            }
        }
    }

    /// Perform the access that the core whose turn it is waits for, and have it
    /// carry on. If the turn is not an access after all, as something woke the
    /// other core, that is for the next execution.
    fn both_resume(&mut self, cx: &mut DeviceCx) -> Result<Activity, ComponentFault> {
        if self.chip.stands_still().is_some() {
            return self.step(cx.time);
        }
        self.contend(self.chip.clock().edge_at_or_after(cx.time));
        if let Some((cycle, _, core)) = self.turn_next()
            && self.chip.clock().time_of_edge(cycle) <= cx.time
            && let Some((_, request)) = self.part(core).1.waiting.take()
        {
            self.alone_set(core, cycle);
            self.request_serve(cx, core, cycle, request)?;
            if !self.sees_nothing_new(1 - core, cycle) {
                self.look(1 - core, cycle);
            }
        }
        Ok(self.activity_of_both())
    }
}

impl<C: Core> Device for Machine<C> {
    fn poll(&mut self, cx: &mut DeviceCx) {
        self.chip.poll(cx, &mut self.mem);
        self.resets_follow(0);
        if !self.chip.started() {
            return;
        }
        // While an edge is put off, the chip stands still to here.
        self.stood = self.chip.put_off.map(|_| cx.time);
        if self.second.is_some() {
            let cycle = self.chip.clock().edge_at_or_after(cx.time);
            self.polled(cycle);
        }
        // The chip has asked for the next wake of the peripherals. Polling a
        // blocked core unblocks it, so what is due now needs no wake: the core
        // sees it when it runs.
        if let Some(event) = self.core_event() {
            let time = self.chip.clock().time_of_edge(event);
            if time > cx.time {
                cx.wake_at(time);
            }
        }
    }
}

impl<C: Core> Cpu for Machine<C> {
    fn local_time(&self) -> Time {
        if let Some(time) = self.stood.filter(|_| !self.chip.started()) {
            return time;
        }
        if let Some(time) = self.put_off(self.cycles()) {
            return time;
        }
        if let Some(time) = self.stand {
            return time;
        }
        // Edge 0 has its time before the clock has a frequency.
        self.chip.domains.chip().time_of_edge(self.cycles())
    }

    fn cycles(&self) -> u64 {
        Machine::cycles(self)
    }

    fn step(&mut self, limit: Time) -> Result<Activity, ComponentFault> {
        if let Some(activity) = self.execute_check()? {
            return Ok(activity);
        }
        let activity = match self.second.is_some() {
            true => self.both_execute(limit, true)?,
            false => self.advance()?,
        };
        Ok(self.unless_put_off(activity))
    }

    fn execute(&mut self, limit: Time) -> Result<Activity, ComponentFault> {
        if let Some(activity) = self.execute_check()? {
            return Ok(activity);
        }
        if self.second.is_some() {
            let activity = self.both_execute(limit, false)?;
            return Ok(self.unless_put_off(activity));
        }
        // Until the core waits for the chip, nothing outside it can change,
        // so neither can the limit, in cycles.
        let limit = self.chip.clock().edge_at_or_after(limit);
        loop {
            let activity = self.advance()?;
            if activity != Activity::Running || self.cpu.now() >= limit {
                return Ok(self.unless_put_off(activity));
            }
        }
    }

    fn resume(&mut self, cx: &mut DeviceCx) -> Result<Activity, ComponentFault> {
        if self.second.is_some() {
            let activity = self.both_resume(cx)?;
            return Ok(self.unless_put_off(activity));
        }
        let Some((cycle, request)) = self.progress.waiting.take() else {
            // A reset or the loss of the supply has ended the instruction
            // since. The core's clock catches up with the time of its access.
            if self.chip.stands_still().is_none() {
                self.cpu.skip_until(self.chip.clock().edge_at_or_after(cx.time));
            }
            return self.step(cx.time);
        };
        let activity = match self.request_serve(cx, 0, cycle, request)? {
            Some(activity) => activity,
            None => self.advance()?,
        };
        Ok(self.unless_put_off(activity))
    }

    fn idle_until(&mut self, until: Time) {
        // One whose wait is just over has not started either, and has to be at
        // `until` to stop with its fault then.
        if !self.chip.started() {
            self.stood = Some(until);
            if let Some(edge) = self.chip.stand_until(until) {
                for core in 0..self.core_count() {
                    self.core_mut(core).skip_until(edge);
                }
            }
            return;
        }
        self.stood = self.chip.put_off.map(|_| until);
        let target = self.chip.clock().edge_at_or_after(until);
        for core in 0..self.core_count() {
            let both = self.second.is_some();
            let (_, progress) = self.part(core);
            // The core's own clock stays where its instruction began, until
            // the answer says how long the instruction took.
            if let Some(parked) = &mut progress.parked {
                parked.reached = parked.reached.max(target);
            } else if progress.waiting.is_some() {
                // The access is yet to come, at an edge that was put off.
            } else if !both || !matches!(progress.state, State::Held | State::Paused(_)) {
                // A core that runs did nothing either: the chip was held in
                // reset.
                self.idle_skip(core, target);
            }
        }
    }
}
