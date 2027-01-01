//! A microcontroller with a QingKe V2A core as a device in a [`Sim`](sim::Sim):
//! the core, its memories, and the peripherals around it.
//!
//! A chip crate describes its chip with a [`Builder`]: the config of its core,
//! and a [`Layout`] of memory regions and aliases, peripherals at address
//! ranges, and the pins they drive. What a chip is built from implements
//! [`Describe`], which makes the builder once there is a simulation to add the
//! chip's nets to.
//!
//! Running the chip in a simulation is [`microsim_core::chip`]'s part, the same
//! for every core. A peripheral requests the interrupt with number n of the
//! vector table on line n, and 2 is the NMI.
//!
//! A core whose config has `deep_sleep` tells the peripherals with
//! [`Request::Sleep`] as it goes into deep sleep, with [`DEEP_SLEEP`], and as
//! it wakes. One that knows how long the chip takes to wake then halts the
//! core for that time, with [`BusCx::core_halt`].
//!
//! The peripheral that [`Layout::hears_core`] names is the chip's debug module,
//! which puts the core in its debug mode: see [`debug`](super::debug).
//!
//! [`BusCx::core_halt`]: microsim_core::peripheral::BusCx::core_halt

pub use microsim_core::chip::layout::{Layout, Memory};
use microsim_core::chip::{
    self, BuildError, Core, IoAccess, Machine, Request, Step, SupplyPin, Wiring, layout,
};
pub use microsim_core::chip::{Chip, Io};
use microsim_core::peripheral::Signal;
use microsim_core::{ComponentFault, Lines, sim};

use super::cpu::DeepSleep;
use super::debug::DebugStep;
use super::{Bus, Config, Cpu, DEEP_SLEEP};
use crate::encoding::opcode;
use crate::{Answer, Cycles, Progress, Size};

/// A microcontroller with a QingKe V2A core: a device in a [`Sim`](sim::Sim).
pub type Mcu = Machine<Cpu>;

/// A simulation with a single such chip in it.
pub type Standalone = chip::Standalone<Cpu>;

/// Describes a chip, to add it to a simulation: its [`Layout`], and the config
/// of its core. See [`layout::Builder`].
pub type Builder = layout::Builder<Config>;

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

/// What an instruction reaches: the chip's memory at once, and its peripherals
/// through requests, which the chip performs while the instruction waits. A
/// read that a peripheral can answer ahead of its cycle, with [`Chip::peek`],
/// is answered at once too.
struct InstructionBus<'a> {
    mem: &'a mut Memory,
    chip: &'a Chip,
    /// The cycle the instruction started at.
    start: u64,
}

impl InstructionBus<'_> {
    /// Fetch from a peripheral, or from a memory that is closed, such as the
    /// flash while it is programmed: that waits for the peripheral that closed
    /// it.
    #[cold]
    fn fetch_elsewhere(&self, addr: u32) -> Result<Answer<u16, <Self as Bus>::Io>, ComponentFault> {
        if let Some(half) = self.chip.peek(addr, Size::Half, self.start) {
            return Ok(Answer::Now(half as u16));
        }
        if self.mem.is_closed(addr, Size::Half) {
            return Ok(Answer::Io((self.start, IoAccess::Read(addr, Size::Half))));
        }
        Err(ComponentFault::BadProgramAddress { word_addr: addr })
    }
}

impl Bus for InstructionBus<'_> {
    /// An access to a peripheral, and the clock edge it happens at.
    type Io = (u64, IoAccess);

    #[inline]
    fn fetch(&mut self, addr: u32) -> Result<Answer<u16, Self::Io>, ComponentFault> {
        self.mem.code_enter(addr)?;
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
        let at = self.start + u64::from(cycle);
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
        Ok(Answer::Io((edge, IoAccess::Write(addr, size, value))))
    }
}

/// Whether the instruction that starts with `half` changes nothing but the PC,
/// if it jumps to itself: a jump or branch that takes its target from the
/// instruction. One that links writes the same address each time round.
fn is_direct_jump(half: u32) -> bool {
    // Of the compressed instructions, quadrant 1 has the direct jumps, and no
    // others that jump. RISC-V unprivileged ISA 20191213, table 16.6.
    half & 0b11 == 0b01 || matches!(half & 0x7F, opcode::JAL | opcode::BRANCH)
}

impl Core for Cpu {
    type Memory = Memory;
    type Config = Box<dyn Describe>;

    fn supplies(describe: &Box<dyn Describe>) -> Vec<SupplyPin> {
        describe.supplies()
    }

    fn stops_clock(mode: u32) -> bool {
        mode == DEEP_SLEEP
    }

    fn build(
        sim: &mut sim::Builder,
        describe: Box<dyn Describe>,
        wiring: Wiring,
    ) -> Result<Mcu, BuildError> {
        let (config, layout) = describe.describe(sim, wiring)?.into_parts();
        let refuse = |why: String| Err(BuildError::Config { chip: layout.name().into(), why });
        let vector = config.reset_vector;
        if layout.memories().peek(vector, Size::Half).is_none() {
            return refuse(format!("the core starts at {vector:#010x}, where there is no memory"));
        }
        if !(16..=64).contains(&config.vectors) {
            return refuse("the vector table of a QingKe V2A has 16 to 64 entries".into());
        }
        if layout.has_second_core() {
            return refuse("a second core is not modelled for a QingKe V2A".into());
        }
        let mut cpu = Cpu::new(config);
        if let Some(module) = layout.core_hearer() {
            cpu.debug_module_set(module);
        }
        Ok(layout.machine(cpu, None))
    }

    fn now(&self) -> u64 {
        Cpu::now(self)
    }

    fn reset(&mut self, _: &mut Memory) {
        Cpu::reset(self);
    }

    fn advance(
        &mut self,
        lines: &Lines,
        mem: &mut Memory,
        chip: &Chip,
    ) -> Result<Step, ComponentFault> {
        if self.reset_request_take() {
            let what = "a system reset request (PFIC_CFGR.RESETSYS or PFIC_SCTLR.SYSRESET)";
            return Ok(Step::Waiting(Cpu::now(self), Request::Reset(what)));
        }
        self.lines_set(lines.low());
        if self.debug.active {
            let start = Cpu::now(self);
            match self.debug_advance(&mut InstructionBus { mem, chip, start })? {
                Some(DebugStep::Running) => return Ok(Step::Running),
                Some(DebugStep::Idle) => return Ok(Step::Idle(1)),
                Some(DebugStep::Waiting((cycle, access))) => {
                    return Ok(Step::Waiting(cycle, Request::Access(access)));
                }
                Some(DebugStep::Tell(request)) => return Ok(Step::Waiting(start, request)),
                None => {}
            }
        }
        let was_deep = self.deep_sleep();
        match self.deep_sleep_advance()? {
            Some(DeepSleep::Asleep) if was_deep == Some(DeepSleep::Asleep) => {
                return Ok(Step::Idle(1));
            }
            Some(DeepSleep::Asleep) => {
                return Ok(Step::Waiting(Cpu::now(self), Request::Sleep(Some(DEEP_SLEEP))));
            }
            Some(_) => return Ok(Step::Waiting(Cpu::now(self), Request::Sleep(None))),
            None => {}
        }
        let (at, nesting, start) = (self.pc, self.nesting(), Cpu::now(self));
        match self.begin(&mut InstructionBus { mem, chip, start })? {
            Progress::Asleep => Ok(Step::Idle(1)),
            Progress::Waiting((cycle, access)) => Ok(Step::Waiting(cycle, Request::Access(access))),
            Progress::Illegal { pc, opcode, .. } => {
                Err(ComponentFault::InvalidOpcode { pc, opcode })
            }
            // Its repetitions can be skipped, as long as the skipping stops
            // where one of them would have ended anyway.
            Progress::Done(cycles)
                if self.pc == at
                    && self.nesting() == nesting
                    && mem.fetch(at, Size::Half).is_some_and(is_direct_jump) =>
            {
                Ok(Step::Idle(u64::from(cycles)))
            }
            Progress::Done(_) => Ok(Step::Running),
        }
    }

    fn resume(
        &mut self,
        answer: Result<u32, ComponentFault>,
        _: &mut Memory,
        _: &Chip,
    ) -> Result<Step, ComponentFault> {
        if self.debug_told() {
            return answer.map(|_| Step::Running);
        }
        match self.deep_sleep() {
            // The peripherals have heard of it.
            Some(DeepSleep::Asleep) => answer.map(|_| Step::Idle(1)),
            Some(DeepSleep::Waking) => answer.map(|_| Step::Running),
            Some(DeepSleep::Entering) | None => Cpu::resume(self, answer).map(|_| Step::Running),
        }
    }

    /// An event from outside the core, for WFI with PFIC_SCTLR.WFITOWFE set.
    /// QingKeV2_Processor_Manual V1.3, section 5.2.
    fn event_receive(&mut self) {
        Cpu::event_receive(self);
    }

    /// The chip's debug module has something for the core: see
    /// [`to_core`](super::debug::to_core).
    fn signal(&mut self, signal: Signal) {
        self.debug_signal(signal);
    }

    fn has_work(&mut self, lines: &Lines) -> bool {
        self.lines_set(lines.low());
        Cpu::has_work(self)
    }

    /// SysTick.
    fn next_event(&self) -> Option<u64> {
        Cpu::next_event(self)
    }

    fn skip_until(&mut self, cycle: u64) {
        Cpu::skip_until(self, cycle);
    }
}
