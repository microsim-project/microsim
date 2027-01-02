//! A microcontroller with an ESP-RISC-V CPU as a device in a
//! [`Sim`](sim::Sim): the core, its memories, and the peripherals around it.
//!
//! A chip crate describes its chip with a [`Builder`]: the config of its core,
//! and a [`Layout`] of memory regions and aliases, peripherals at address
//! ranges, and the pins they drive. What a chip is built from implements
//! [`Describe`], which makes the builder once there is a simulation to add the
//! chip's nets to.
//!
//! Running the chip in a simulation is [`microsim_core::chip`]'s part, the same
//! for every core. The interrupt matrix and the interrupt controller are part
//! of the core here, with their registers at [`Config::matrix`]. A peripheral's
//! interrupt lines are the sources of the matrix, 0 to 61. On a chip without
//! the matrix line n is the interrupt with ID n: see
//! [`Cpu::lines_set`](super::Cpu::lines_set).
//!
//! An illegal instruction traps, and is a finding of the kind
//! [`FindingKind::IllegalInstruction`], whose address is in mepc.

use std::ops::{Deref, DerefMut, RangeInclusive};

pub use microsim_core::chip::layout::{Layout, Memory};
use microsim_core::chip::{
    self, BuildError, Core, IoAccess, Machine, Request, Step, SupplyPin, Wiring, layout,
};
pub use microsim_core::chip::{Chip, Io};
use microsim_core::{ComponentFault, FindingKind, Lines, sim};

pub use super::assist::Config as AssistConfig;
use super::assist::{self, Assist};
use super::matrix::Matrix;
use super::{Bus, Cpu, Occupancy};
use crate::encoding::{imm_j, opcode};
use crate::{Answer, Cycles, Progress, Size, compressed};

/// A microcontroller with an ESP-RISC-V CPU: a device in a [`Sim`](sim::Sim).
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
    /// The addresses of peripherals that code runs from, such as the window of
    /// an external flash. A peripheral there answers a fetch as it does a read
    /// of a word. A fetch from elsewhere outside memory stops the run.
    pub code: Vec<RangeInclusive<u32>>,
    /// The address of the interrupt matrix's registers, if the chip has it.
    pub matrix: Option<u32>,
    /// The addresses where loads and stores keep the core waiting. The first
    /// that has an address counts. Elsewhere each takes a cycle.
    pub waits: Vec<Waits>,
    /// The highest frequency of the peripherals' bus. It runs at the core's
    /// clock up to that, and above it at a part of it.
    pub bus_hz: u64,
    /// The Debug Assistant, if the chip has it.
    pub assist: Option<assist::Config>,
}

/// How long loads and stores at some addresses take, which
/// [`Bus::occupancy`] is for.
#[derive(Clone, Debug)]
pub struct Waits {
    pub addresses: RangeInclusive<u32>,
    pub load: Wait,
    pub store: Wait,
}

/// The time of an access: cycles of the core, and cycles of the peripherals'
/// bus. An access that takes any of those ends with one.
#[derive(Clone, Copy, Debug)]
pub struct Wait {
    pub core: Cycles,
    pub bus: Cycles,
}

/// The size of the interrupt matrix's block of registers. ESP32-C3 TRM 1.4,
/// table 3.3-3.
const MATRIX_SIZE: u32 = 0x1000;

impl Config {
    /// A chip with `core`, whose code runs from memory only, without an
    /// interrupt matrix and the Debug Assistant, and whose accesses do not
    /// wait.
    pub fn new(core: super::Config) -> Config {
        Config {
            core,
            code: Vec::new(),
            matrix: None,
            waits: Vec::new(),
            bus_hz: u64::MAX,
            assist: None,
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

/// An ESP-RISC-V CPU in a chip. It dereferences to the [`Cpu`].
pub struct Hart {
    cpu: Cpu,
    config: Config,
    /// The interrupt matrix, if the chip has it.
    matrix: Option<Matrix>,
    assist: Option<Assist>,
    /// The core waits for the chip to take a finding, and not for an access.
    reporting: bool,
    /// The cycles of the jump to itself that the core goes round, if it does.
    spinning: Option<Cycles>,
}

impl Hart {
    /// Tell the core of the interrupts that the peripherals' `lines` request.
    #[inline]
    fn lines_pass(&mut self, lines: &Lines) {
        let now = self.cpu.now();
        let lines = match &mut self.matrix {
            Some(matrix) => {
                let own = self.assist.as_ref().map_or(0, Assist::sources);
                // A store that requests an interrupt does so as it ends on the
                // bus.
                let since = now.max(self.cpu.store_end());
                matrix.sources_set(lines.low() | own, since);
                matrix.lines(now)
            }
            None => lines.low() as u32,
        };
        self.cpu.lines_set(lines);
    }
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
    matrix: Option<&'a mut Matrix>,
    assist: Option<&'a mut Assist>,
    /// The PC of the instruction.
    pc: u32,
    /// The cycle the instruction started at, or went on at.
    start: u64,
}

impl InstructionBus<'_> {
    /// Fetch from a peripheral that code runs from.
    fn fetch_elsewhere(&self, addr: u32) -> Result<Answer<u16, <Self as Bus>::Io>, ComponentFault> {
        if !self.config.code.iter().any(|range| range.contains(&addr)) {
            return Err(ComponentFault::BadProgramAddress { word_addr: addr });
        }
        Ok(match self.chip.peek(addr, Size::Half, self.start) {
            Some(half) => Answer::Now(half as u16),
            None => Answer::Io((self.start, IoAccess::Read(addr & !3, Size::Word))),
        })
    }

    /// The interrupt matrix and the offset of its register at `addr`, if it is
    /// there.
    #[inline]
    fn matrix_at(&mut self, addr: u32) -> Option<(&mut Matrix, u32)> {
        let offset = addr.checked_sub(self.config.matrix?)?;
        let matrix = self.matrix.as_deref_mut()?;
        (offset < MATRIX_SIZE).then_some((matrix, offset))
    }

    /// The Debug Assistant and the offset of its register at `addr`, if the
    /// core has it.
    #[inline]
    fn assist_at(&mut self, addr: u32) -> Option<(&mut Assist, u32)> {
        let assist = self.assist.as_deref_mut()?;
        assist.offset(addr).map(|offset| (assist, offset))
    }
}

impl Bus for InstructionBus<'_> {
    /// An access to a peripheral, and the clock edge it happens at.
    type Io = (u64, IoAccess);

    #[inline]
    fn fetch(&mut self, addr: u32) -> Result<Answer<u16, Self::Io>, ComponentFault> {
        match self.mem.fetch(addr, Size::Half) {
            Some(half) => Ok(Answer::Now(half as u16)),
            None => self.fetch_elsewhere(addr),
        }
    }

    fn read(
        &mut self,
        addr: u32,
        size: Size,
        cycle: Cycles,
    ) -> Result<Answer<u32, Self::Io>, ComponentFault> {
        self.mem.access_check(addr, size, false)?;
        if let Some(value) = self.mem.fetch(addr, size) {
            return Ok(Answer::Now(value));
        }
        if let Some((matrix, offset)) = self.matrix_at(addr) {
            return matrix.read(offset, size).map(Answer::Now);
        }
        let at = self.start + u64::from(cycle);
        let (pc, chip) = (self.pc, self.chip);
        if let Some((assist, offset)) = self.assist_at(addr) {
            let word = assist.read(offset & !3, pc, chip, at)?;
            let part = word >> (8 * (addr & 3));
            return Ok(Answer::Now(match size {
                Size::Byte => part & 0xFF,
                Size::Half => part & 0xFFFF,
                Size::Word => part,
            }));
        }
        if let Some(value) = self.chip.peek(addr, size, at) {
            return Ok(Answer::Now(value));
        }
        Ok(Answer::Io((at, IoAccess::Read(addr, size))))
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cycle: Cycles,
    ) -> Result<Answer<(), Self::Io>, ComponentFault> {
        self.mem.access_check(addr, size, true)?;
        if let Some(result) = self.mem.store(addr, size, value) {
            return result.map(Answer::Now);
        }
        // The write takes effect at the edge that ends its cycle.
        let edge = self.start + u64::from(cycle) + 1;
        if let Some((matrix, offset)) = self.matrix_at(addr) {
            return matrix.write(offset, size, value, edge).map(Answer::Now);
        }
        let chip = self.chip;
        // Others go to the chip, which cannot take them either.
        if size == Size::Word
            && let Some((assist, offset)) = self.assist_at(addr)
        {
            return assist.write(offset, value, chip, edge).map(Answer::Now);
        }
        if let Some(assist) = &mut self.assist {
            assist.write_elsewhere(addr, value);
        }
        Ok(Answer::Io((edge, IoAccess::Write(addr, size, value))))
    }

    #[inline]
    fn occupancy(&self, addr: u32, stores: bool) -> Occupancy {
        let waits = self.config.waits.iter().find(|waits| waits.addresses.contains(&addr));
        let Some(waits) = waits else { return Occupancy::ONE };
        let Wait { core, bus } = if stores { waits.store } else { waits.load };
        let ratio = self.chip.clock().hz().div_ceil(self.config.bus_hz) as Cycles;
        Occupancy { cycles: core + bus * ratio, grid: if bus == 0 { 1 } else { ratio } }
    }
}

/// Whether the instruction at `addr` is a jump to itself that links nowhere,
/// which changes nothing.
fn is_jump_to_itself(mem: &Memory, chip: &Chip, addr: u32, cycle: u64) -> bool {
    let half = |addr| mem.fetch(addr, Size::Half).or_else(|| chip.peek(addr, Size::Half, cycle));
    let Some(low) = half(addr) else { return false };
    let op = match low & 3 {
        3 => half(addr.wrapping_add(2)).map(|high| high << 16 | low),
        _ => compressed::expand(low as u16),
    };
    op.is_some_and(|op| op & 0xFFF == opcode::JAL && imm_j(op) == 0)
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
        let (config, layout) = describe.describe(sim, wiring)?.into_parts();
        let refuse = |why: String| Err(BuildError::Config { chip: layout.name().into(), why });
        let vector = config.core.reset_vector;
        if layout.memories().peek(vector, Size::Half).is_none() {
            return refuse(format!("the core starts at {vector:#010x}, where there is no memory"));
        }
        if layout.has_second_core() {
            return refuse("a second core is not modelled for an ESP-RISC-V CPU".into());
        }
        if layout.core_hearer().is_some() {
            let why = "a peripheral hears the core, but an ESP-RISC-V CPU tells it nothing";
            return refuse(why.into());
        }
        let cpu = Cpu::new(config.core);
        let matrix = config.matrix.map(|_| Matrix::new());
        let assist = config.assist.map(Assist::new);
        let hart = Hart { cpu, config, matrix, assist, reporting: false, spinning: None };
        Ok(layout.machine(hart, None))
    }

    fn now(&self) -> u64 {
        self.cpu.now()
    }

    fn reset(&mut self, _: &mut Memory) {
        if let Some(assist) = &mut self.assist {
            assist.reset(self.cpu.pc);
        }
        self.cpu.reset();
        self.matrix = self.config.matrix.map(|_| Matrix::new());
        self.reporting = false;
        self.spinning = None;
    }

    fn advance(
        &mut self,
        lines: &Lines,
        mem: &mut Memory,
        chip: &Chip,
    ) -> Result<Step, ComponentFault> {
        self.lines_pass(lines);
        self.spinning = None;
        if let Some(matrix) = &mut self.matrix
            && self.cpu.interrupt_is_next()
        {
            matrix.claim();
        }
        let (at, start) = (self.cpu.pc, self.cpu.now());
        mem.code_enter(at)?;
        let (config, matrix, assist) = (&self.config, self.matrix.as_mut(), self.assist.as_mut());
        let bus = &mut InstructionBus { mem, chip, config, matrix, assist, pc: at, start };
        let progress = self.cpu.begin(bus)?;
        if let Some(assist) = &mut self.assist {
            assist.sp_check(self.cpu.x(2), at);
        }
        match progress {
            Progress::Asleep => Ok(Step::Idle(1)),
            Progress::Waiting((cycle, access)) => Ok(Step::Waiting(cycle, Request::Access(access))),
            Progress::Illegal { .. } => {
                self.reporting = true;
                let report = Request::Report(FindingKind::IllegalInstruction, "an ESP-RISC-V CPU");
                Ok(Step::Waiting(self.cpu.now(), report))
            }
            // Its repetitions can be skipped, as long as the skipping stops
            // where one of them would have ended anyway.
            Progress::Done(_) if self.cpu.pc == at && is_jump_to_itself(mem, chip, at, start) => {
                let period = self.cpu.spin_period();
                self.spinning = Some(period);
                Ok(Step::Idle(u64::from(period)))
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
        let start = self.cpu.now();
        let pc = self.cpu.pc;
        let (config, matrix, assist) = (&self.config, self.matrix.as_mut(), self.assist.as_mut());
        let bus = &mut InstructionBus { mem, chip, config, matrix, assist, pc, start };
        Ok(match self.cpu.resume(bus, answer)? {
            Progress::Waiting((cycle, access)) => Step::Waiting(cycle, Request::Access(access)),
            _ => Step::Running,
        })
    }

    fn has_work(&mut self, lines: &Lines) -> bool {
        self.lines_pass(lines);
        self.cpu.has_work()
    }

    /// The cycle at which an interrupt comes out of the interrupt controller.
    fn next_event(&self) -> Option<u64> {
        let event = self.matrix.as_ref().and_then(Matrix::next_event);
        event.filter(|&cycle| cycle > self.cpu.now())
    }

    fn skip_until(&mut self, cycle: u64) {
        match self.spinning {
            Some(period) => self.cpu.spin_until(cycle, period),
            None => self.cpu.skip_until(cycle),
        }
    }
}
