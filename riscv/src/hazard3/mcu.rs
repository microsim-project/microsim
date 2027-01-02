//! A microcontroller with a Hazard3 core as a device in a [`Sim`](sim::Sim):
//! the core, its memories, and the peripherals around it.
//!
//! A chip crate describes its chip with a [`Builder`]: the config of its core,
//! and a [`Layout`] of memory regions and aliases, peripherals at address
//! ranges, and the pins they drive. What a chip is built from implements
//! [`Describe`], which makes the builder once there is a simulation to add the
//! chip's nets to.
//!
//! Running the chip in a simulation is [`microsim_core::chip`]'s part, the same
//! for every core.
//!
//! An access where the chip has neither memory nor a peripheral is a bus error,
//! which raises an access fault exception, as on the chip. A peripheral
//! without a model has to be in the layout, and stop the run. An illegal
//! instruction traps too, and is a finding of the kind
//! [`FindingKind::IllegalInstruction`], whose address is in mepc.
//!
//! The peripherals' interrupt lines 0 to 63 are the core's external
//! interrupts. A chip may have two cores. An unblock signal of either goes to
//! both, and what one writes ends the other's reservation there and unblocks
//! it. If the chip does not say how the second differs, it is like the first
//! but for its hart ID, which is one more.

use std::ops::{Deref, DerefMut, RangeInclusive};

pub use microsim_core::chip::layout::{Layout, Memory};
use microsim_core::chip::{
    self, BuildError, Core, IoAccess, Machine, Request, Step, SupplyPin, Wiring, layout,
};
pub use microsim_core::chip::{Chip, Io};
use microsim_core::{ComponentFault, FindingKind, Lines, sim};

use super::monitor::Monitor;
use super::{Bus, Cpu, Exclusive, compressed};
use crate::encoding::{imm_b, imm_j, opcode};
use crate::{Answer, Cycles, Progress, Size};

/// A sleep with msleep.POWERDOWN, for which the core releases its external
/// power request, as the chip tells the peripherals.
pub const DEEP_SLEEP: u32 = 0;

/// Any other sleep of WFI or h3.block, in which the core keeps the request, as
/// the chip tells the peripherals.
pub const STALL: u32 = 2;

/// What the chip is being told of the core.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Telling {
    Sleeps,
    Wakes,
}

/// A microcontroller with a Hazard3 core: a device in a [`Sim`](sim::Sim).
pub type Mcu = Machine<Hart>;

/// A simulation with a single such chip in it.
pub type Standalone = chip::Standalone<Hart>;

/// Describes a chip, to add it to a simulation: its [`Layout`], and the config
/// of its core. See [`layout::Builder`].
pub type Builder = layout::Builder<Config>;

/// The core of a chip, and what of the chip's bus belongs to it.
#[derive(Clone, Debug)]
pub struct Config {
    pub core: super::Config,
    /// The addresses at which the global exclusive monitor supports exclusive
    /// accesses, if any.
    ///
    /// RP2350 datasheet f6dffdf503a8, section 2.1.6.
    pub exclusive: Option<RangeInclusive<u32>>,
    /// The addresses of peripherals that code runs from, such as the window of
    /// an external flash. A peripheral there answers a fetch as it does a read
    /// of a word. A fetch from elsewhere outside memory is a bus error.
    pub code: Vec<RangeInclusive<u32>>,
    /// What a load or store of any other peripheral with U-mode's privilege
    /// stops the run with, where the chip's filter for them has no model.
    pub user_unmodelled: Option<&'static str>,
    /// The addresses of peripherals that the chip refuses to U-mode, where a
    /// fetch, a load or a store with its privilege is a bus error.
    pub user_refused: Vec<RangeInclusive<u32>>,
}

impl Config {
    /// A chip with `core`, without exclusive accesses, that filters nothing.
    pub fn new(core: super::Config) -> Config {
        Config {
            core,
            exclusive: None,
            code: Vec::new(),
            user_unmodelled: None,
            user_refused: Vec::new(),
        }
    }
}

/// What a chip is built from, such as a vendor's description of it, or a
/// [`Builder`] itself.
///
/// [`Standalone::new`](chip::Standalone::new) and [`Mcu::builder`] take
/// anything that implements it.
pub trait Describe: Send + 'static {
    /// Describe the chip, adding the nets and drivers its peripherals need to
    /// its component, through `sim`, with its pins on the board's nets that
    /// `wiring` names.
    fn describe(
        self: Box<Self>,
        sim: &mut sim::Builder,
        wiring: Wiring,
    ) -> Result<Builder, BuildError>;

    /// The supply pins of the chip's package, if its description has them.
    fn supplies(&self) -> Vec<SupplyPin> {
        Vec::new()
    }
}

impl<D: Describe> From<D> for Box<dyn Describe> {
    fn from(describe: D) -> Self {
        Box::new(describe)
    }
}

impl Describe for Builder {
    fn describe(self: Box<Self>, _: &mut sim::Builder, _: Wiring) -> Result<Builder, BuildError> {
        Ok(*self)
    }
}

/// A Hazard3 core in a chip, with its reservation in the chip's global
/// exclusive monitor. It dereferences to the [`Cpu`].
pub struct Hart {
    cpu: Cpu,
    config: Config,
    monitor: Monitor,
    /// The core waits for the chip to take a finding, and not for an access.
    reporting: bool,
    /// The chip knows that the core sleeps.
    told: bool,
    /// The core waits for the chip to be told of its sleep.
    telling: Option<Telling>,
    /// The cycles of the jump to itself that the core goes round, if it does.
    spinning: Option<Cycles>,
    /// The access before which the instruction in progress has let the chip's
    /// other core go first.
    paused: Option<Pause>,
    /// The core has an event for the other that it has not been asked for.
    event_sent: bool,
}

/// An access that waits for the chip's other core to go first.
#[derive(Clone, Copy, Debug)]
struct Pause {
    /// The cycle up to which the other goes first, in which the access goes
    /// out.
    turn: u64,
    /// The access, and its cycle in the instruction. None if the core makes it
    /// once its turn has come.
    access: Option<(IoAccess, Cycles)>,
}

/// What the instruction in progress leaves to whoever runs the core.
#[derive(Clone, Copy, Debug)]
enum IoRequest {
    /// An access to a peripheral, and the clock edge it happens at.
    Access(u64, IoAccess),
    Pause(Pause),
}

impl Deref for Hart {
    type Target = Cpu;

    fn deref(&self) -> &Cpu {
        &self.cpu
    }
}

impl DerefMut for Hart {
    fn deref_mut(&mut self) -> &mut Cpu {
        &mut self.cpu
    }
}

/// What an instruction reaches: the chip's memory at once, and its peripherals
/// through requests, which the chip performs while the instruction waits. A
/// read that a peripheral can answer ahead of its cycle, with [`Chip::peek`],
/// is answered at once too.
struct InstructionBus<'a> {
    mem: &'a mut Memory,
    chip: &'a Chip,
    config: &'a Config,
    monitor: &'a mut Monitor,
    /// Loads and stores have U-mode's privilege.
    user: bool,
    /// Fetches have it.
    user_fetches: bool,
    /// The cycle the instruction started at.
    start: u64,
    /// The cycle up to which the other core has gone first, if it has.
    reached: u64,
    /// Set when the core ends the other's reservation.
    event_sent: &'a mut bool,
}

impl InstructionBus<'_> {
    /// The pause before the access in cycle `cycle` of the instruction, if the
    /// chip's other core has something to do before that.
    ///
    /// One in an instruction's first cycle never waits, as the cores' next
    /// instructions are in the order of their starts.
    fn pause(&self, cycle: Cycles, access: Option<IoAccess>) -> Option<IoRequest> {
        let turn = self.start + u64::from(cycle);
        let waits = cycle > 0 && turn > self.chip.alone_until().max(self.reached);
        let access = access.map(|access| (access, cycle));
        waits.then_some(IoRequest::Pause(Pause { turn, access }))
    }

    /// Make the access before which the instruction has paused, now that its
    /// turn has come.
    fn paused_access(
        &mut self,
        access: IoAccess,
        cycle: Cycles,
    ) -> Result<Answer<u32, IoRequest>, ComponentFault> {
        match access {
            IoAccess::Read(addr, size) => self.read(addr, size, cycle),
            IoAccess::Write(addr, size, value) => {
                Ok(match self.write(addr, size, value, cycle)? {
                    Answer::Now(()) => Answer::Now(0),
                    Answer::Io(request) => Answer::Io(request),
                })
            }
            _ => unreachable!("a Hazard3 writes no single bits"),
        }
    }

    fn exclusive_support(&self, addr: u32) -> bool {
        self.config.exclusive.as_ref().is_some_and(|range| range.contains(&addr))
    }

    /// Whether code runs from the peripheral at `addr`.
    fn is_code(&self, addr: u32) -> bool {
        self.config.code.iter().any(|range| range.contains(&addr))
    }

    /// Whether the chip refuses U-mode what is at `addr`.
    fn is_refused(&self, addr: u32) -> bool {
        self.config.user_refused.iter().any(|range| range.contains(&addr))
    }

    /// Whether an access to `addr`, where there is no memory, may go on to the
    /// peripherals.
    fn check_user(&self, addr: u32) -> Result<(), ComponentFault> {
        if self.user && self.is_refused(addr) {
            return Err(ComponentFault::BadDataAddress { addr });
        }
        match self.config.user_unmodelled {
            Some(what) if self.user && !self.is_code(addr) => {
                Err(ComponentFault::Unmodelled { what })
            }
            _ => Ok(()),
        }
    }
}

impl Bus for InstructionBus<'_> {
    type Io = IoRequest;

    fn fetch(&mut self, addr: u32) -> Result<Answer<u16, Self::Io>, ComponentFault> {
        if let Some(half) = self.mem.fetch(addr, Size::Half) {
            return Ok(Answer::Now(half as u16));
        }
        if !self.is_code(addr) || self.user_fetches && self.is_refused(addr) {
            return Err(ComponentFault::BadProgramAddress { word_addr: addr });
        }
        Ok(match self.chip.peek(addr, Size::Half, self.start) {
            Some(half) => Answer::Now(half as u16),
            None => {
                Answer::Io(IoRequest::Access(self.start, IoAccess::Read(addr & !3, Size::Word)))
            }
        })
    }

    fn read(
        &mut self,
        addr: u32,
        size: Size,
        cycle: Cycles,
    ) -> Result<Answer<u32, Self::Io>, ComponentFault> {
        self.mem.access_check(addr, size, false)?;
        if let Some(pause) = self.pause(cycle, Some(IoAccess::Read(addr, size))) {
            return Ok(Answer::Io(pause));
        }
        if let Some(value) = self.mem.fetch(addr, size) {
            return Ok(Answer::Now(value));
        }
        self.check_user(addr)?;
        let at = self.start + u64::from(cycle);
        if let Some(value) = self.chip.peek(addr, size, at) {
            return Ok(Answer::Now(value));
        }
        Ok(Answer::Io(IoRequest::Access(at, IoAccess::Read(addr, size))))
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cycle: Cycles,
    ) -> Result<Answer<(), Self::Io>, ComponentFault> {
        self.mem.access_check(addr, size, true)?;
        if let Some(pause) = self.pause(cycle, Some(IoAccess::Write(addr, size, value))) {
            return Ok(Answer::Io(pause));
        }
        if let Some(result) = self.mem.store(addr, size, value) {
            let core = Some(self.chip.core_number());
            *self.event_sent |= self.mem.reservations_end(core, addr, size);
            return result.map(Answer::Now);
        }
        self.check_user(addr)?;
        // The write takes effect at the edge that ends its cycle.
        let edge = self.start + u64::from(cycle) + 1;
        Ok(Answer::Io(IoRequest::Access(edge, IoAccess::Write(addr, size, value))))
    }

    fn turn_wait(&mut self, cycle: Cycles) -> Option<IoRequest> {
        self.pause(cycle, None)
    }

    fn reserve(&mut self, addr: u32) -> bool {
        let supported = self.exclusive_support(addr);
        let reserved = self.monitor.reserve(addr, supported);
        self.mem.reservation_set(self.chip.core_number(), self.monitor.reserved());
        reserved
    }

    fn exclusive_write(&mut self, addr: u32) -> Exclusive {
        let core = self.chip.core_number();
        if !self.mem.has_reservation(core) {
            self.monitor.lose();
        }
        self.mem.reservation_set(core, None);
        let supported = self.exclusive_support(addr);
        self.monitor.exclusive_write(addr, supported)
    }
}

/// Whether the instruction at `addr` is a jump or branch to itself, which
/// changes nothing but the PC. One that links writes the same address each time
/// round.
fn is_jump_to_itself(mem: &Memory, chip: &Chip, addr: u32, cycle: u64) -> bool {
    let half = |addr| mem.fetch(addr, Size::Half).or_else(|| chip.peek(addr, Size::Half, cycle));
    let Some(low) = half(addr) else { return false };
    let op = match low & 3 {
        3 => half(addr.wrapping_add(2)).map(|high| high << 16 | low),
        _ => compressed::expand(low as u16).ok(),
    };
    op.is_some_and(|op| match op & 0x7F {
        opcode::JAL => imm_j(op) == 0,
        opcode::BRANCH => imm_b(op) == 0,
        _ => false,
    })
}

impl Hart {
    /// The core after reset, for a chip that makes a [`Core`] of its own around
    /// it, such as one whose Hazard3 has the place of another core.
    pub fn new(config: Config) -> Hart {
        Hart {
            cpu: Cpu::new(config.core),
            config,
            monitor: Monitor::default(),
            reporting: false,
            told: false,
            telling: None,
            spinning: None,
            paused: None,
            event_sent: false,
        }
    }

    /// The core, and what its instruction reaches, before whose next access the
    /// other core has gone first up to the cycle `reached`.
    fn parts<'a>(
        &'a mut self,
        mem: &'a mut Memory,
        chip: &'a Chip,
        reached: u64,
    ) -> (&'a mut Cpu, InstructionBus<'a>) {
        let bus = InstructionBus {
            mem,
            chip,
            config: &self.config,
            monitor: &mut self.monitor,
            user: self.cpu.is_data_user(),
            user_fetches: self.cpu.is_user(),
            start: self.cpu.now(),
            reached,
            event_sent: &mut self.event_sent,
        };
        (&mut self.cpu, bus)
    }

    /// What the instruction in progress waits for.
    fn waiting(&mut self, request: IoRequest) -> Step {
        match request {
            IoRequest::Access(cycle, access) => Step::Waiting(cycle, Request::Access(access)),
            IoRequest::Pause(pause) => {
                self.paused = Some(pause);
                Step::Paused(pause.turn)
            }
        }
    }

    /// Take an unblock signal that the core sent, which goes back to itself and
    /// to the chip's other core.
    ///
    /// RP2350 datasheet f6dffdf503a8, section 3.4.
    fn unblock_feed_back(&mut self) {
        if self.cpu.unblock_take() {
            self.cpu.unblock();
            self.event_sent = true;
        }
    }
}

impl Core for Hart {
    type Memory = Memory;
    type Config = Box<dyn Describe>;

    fn supplies(describe: &Box<dyn Describe>) -> Vec<SupplyPin> {
        describe.supplies()
    }

    fn build(
        sim: &mut sim::Builder,
        describe: Box<dyn Describe>,
        wiring: Wiring,
    ) -> Result<Mcu, BuildError> {
        let mut builder = describe.describe(sim, wiring)?;
        let second = builder.second_config_take();
        let (config, layout) = builder.into_parts();
        let refuse = |why: String| Err(BuildError::Config { chip: layout.name().into(), why });
        let second = layout.has_second_core().then(|| {
            second.unwrap_or_else(|| {
                let mut second = config.clone();
                second.core.hart_id += 1;
                second
            })
        });
        for config in [Some(&config), second.as_ref()].into_iter().flatten() {
            let vector = config.core.reset_vector;
            if layout.memories().peek(vector, Size::Half).is_none() {
                let why = format!("the core starts at {vector:#010x}, where there is no memory");
                return refuse(why);
            }
        }
        if layout.core_hearer().is_some() {
            return refuse("a peripheral hears the core, but a Hazard3 tells it nothing".into());
        }
        Ok(layout.machine(Hart::new(config), second.map(Hart::new)))
    }

    fn now(&self) -> u64 {
        self.cpu.now()
    }

    fn reset(&mut self, _: &mut Memory) {
        self.cpu.reset();
        self.monitor = Monitor::default();
        self.reporting = false;
        (self.told, self.telling) = (false, None);
        self.spinning = None;
        self.paused = None;
        self.event_sent = false;
    }

    /// An unblock signal from the chip's other core, or of the global monitor.
    ///
    /// RP2350 datasheet f6dffdf503a8, section 3.4.
    fn event_receive(&mut self) {
        self.cpu.unblock();
    }

    fn event_sent_take(&mut self) -> bool {
        std::mem::take(&mut self.event_sent)
    }

    fn advance(
        &mut self,
        lines: &Lines,
        mem: &mut Memory,
        chip: &Chip,
    ) -> Result<Step, ComponentFault> {
        self.cpu.irq_lines_set(lines.low());
        if self.told {
            if !self.cpu.has_work() {
                return Ok(Step::Idle(1));
            }
            self.telling = Some(Telling::Wakes);
            return Ok(Step::Waiting(self.cpu.now(), Request::Sleep(None)));
        }
        self.spinning = None;
        let (at, start) = (self.cpu.pc, self.cpu.now());
        // What guards a memory goes by where the code runs, and not by where
        // the frontend fetches ahead.
        mem.code_enter(at)?;
        let mut parts = self.parts(mem, chip, 0);
        let progress = parts.0.begin(&mut parts.1);
        self.unblock_feed_back();
        let progress = progress?;
        match progress {
            Progress::Asleep => {
                let mode = if self.cpu.has_released_power() { DEEP_SLEEP } else { STALL };
                self.telling = Some(Telling::Sleeps);
                Ok(Step::Waiting(self.cpu.now(), Request::Sleep(Some(mode))))
            }
            Progress::Waiting(request) => Ok(self.waiting(request)),
            Progress::Illegal { .. } => {
                self.reporting = true;
                let report = Request::Report(FindingKind::IllegalInstruction, "a Hazard3");
                Ok(Step::Waiting(self.cpu.now(), report))
            }
            // Its repetitions can be skipped, as long as the skipping stops
            // where one of them would have ended anyway.
            Progress::Done(cycles)
                if self.cpu.pc == at && is_jump_to_itself(mem, chip, at, start) =>
            {
                self.spinning = Some(cycles);
                Ok(Step::Idle(u64::from(cycles)))
            }
            Progress::Done(_) => Ok(Step::Running),
        }
    }

    fn resume(
        &mut self,
        answer: Result<u32, ComponentFault>,
        mem: &mut Memory,
        chip: &Chip,
    ) -> Result<Step, ComponentFault> {
        if std::mem::take(&mut self.reporting) {
            return answer.map(|_| Step::Running);
        }
        if let Some(telling) = self.telling.take() {
            answer?;
            self.told = telling == Telling::Sleeps;
            return Ok(if self.told { Step::Idle(1) } else { Step::Running });
        }
        let mut answer = answer;
        let mut reached = 0;
        if let Some(Pause { turn, access }) = self.paused.take() {
            reached = turn;
            if let Some((access, cycle)) = access {
                let (_, mut bus) = self.parts(mem, chip, reached);
                answer = match bus.paused_access(access, cycle) {
                    Ok(Answer::Now(value)) => Ok(value),
                    Ok(Answer::Io(request)) => return Ok(self.waiting(request)),
                    Err(fault) => Err(fault),
                };
            }
        }
        let (cpu, mut bus) = self.parts(mem, chip, reached);
        Ok(match cpu.resume(&mut bus, answer)? {
            Progress::Waiting(request) => self.waiting(request),
            _ => Step::Running,
        })
    }

    fn has_work(&mut self, lines: &Lines) -> bool {
        self.cpu.irq_lines_set(lines.low());
        self.cpu.has_work()
    }

    fn skip_until(&mut self, cycle: u64) {
        match self.spinning {
            Some(period) => self.cpu.spin_until(cycle, period),
            None => self.cpu.skip_until(cycle),
        }
    }
}
