//! A Cortex-M microcontroller as a device in a [`Sim`](sim::Sim): the core, its
//! memories, and whatever peripherals the vendor put around it.
//!
//! Nothing here knows about any vendor. A chip crate describes its chip
//! with a [`Builder`]: the config of its core, and a [`Layout`] of memory
//! regions and aliases, peripherals at address ranges, and the pins they
//! drive. The layout is the same for each core. What a chip is built from
//! implements [`Describe`], which makes the builder once there is a simulation
//! to add the chip's nets to. Peripherals ask for interrupts with
//! bit n of [`Peripheral::interrupts`] for IRQ n of the NVIC.
//!
//! Running the chip in a simulation is [`microsim_core::chip`]'s part, the
//! same for every core.
//!
//! [`Peripheral::interrupts`]: microsim_core::peripheral::Peripheral::interrupts

use std::convert::Infallible;
use std::ops::RangeInclusive;
#[cfg(feature = "armv8m")]
use std::sync::Arc;

use microsim_core::chip::crossbar::Run;
pub use microsim_core::chip::layout::{Layout, Memory};
use microsim_core::chip::{
    BuildError, Core, DomainCount, IoAccess, Machine, Request, Step, SupplyPin, Wiring, layout,
};
pub use microsim_core::chip::{Chip, Io};
use microsim_core::peripheral::{PeripheralId, Rights};
use microsim_core::{ComponentFault, FindingKind, Lines, sim};

use crate::deep_sleep::{self, DeepSleep};
use crate::fp_flags::{self, FpOutput};
use crate::step::Slowly;
#[cfg(feature = "armv7m")]
use crate::v7m;
#[cfg(feature = "armv8m")]
use crate::v8m;
use crate::wait_states::WaitStates;
use crate::{Answer, Bus, Cycles, Size};
#[cfg(feature = "armv6m")]
use crate::{Config, Cpu};

/// A Cortex-M0+ microcontroller: a device in a [`Sim`](sim::Sim). One with
/// an ARMv7-M core is a [`v7m::Mcu`], and one with an ARMv8-M core a
/// [`v8m::Mcu`].
#[cfg(feature = "armv6m")]
pub type Mcu = Machine<Cpu>;

/// A simulation with a single Cortex-M0+ chip in it.
#[cfg(feature = "armv6m")]
pub type Standalone = microsim_core::chip::Standalone<Cpu>;

/// An access that the instruction leaves to the chip.
#[derive(Clone, Copy)]
enum IoRequest {
    /// An access to a peripheral, and the clock edge it happens at.
    Access(u64, IoAccess, Rights),
    /// An access to memory, before which the chip's other core goes first, up
    /// to this cycle.
    Pause(Pause),
}

/// An access to memory that waits for the chip's other core to go first.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Pause {
    /// The cycle up to which the other goes first.
    cycle: u64,
    access: IoAccess,
    rights: Rights,
}

/// What an instruction reaches: the chip's memory at once, and its
/// peripherals through requests, which the chip performs while the
/// instruction waits. Code that is not in memory is fetched through
/// requests too.
///
/// A read that a peripheral can answer ahead of its cycle, with
/// [`Chip::peek`], is answered at once too. Code in the RP2040's external
/// flash runs from its cache that way, nearly 7 times as fast as when
/// every fetch is a request: 35 against 5.3 million cycles a second.
struct InstructionBus<'a> {
    mem: &'a mut Memory,
    chip: &'a Chip,
    /// The cycle the instruction started at.
    start: u64,
    /// It has written to what the chip's other core had reserved.
    reservation_ended: bool,
}

impl<'a> InstructionBus<'a> {
    fn new(mem: &'a mut Memory, chip: &'a Chip, start: u64) -> Self {
        InstructionBus { mem, chip, start, reservation_ended: false }
    }

    /// Write to memory, which ends the other core's reservation there. `None`
    /// if no memory is there.
    fn store(&mut self, addr: u32, size: Size, value: u32) -> Option<Result<(), ComponentFault>> {
        let result = self.mem.store(addr, size, value)?;
        let core = Some(self.chip.core_number());
        self.reservation_ended |= self.mem.reservations_end(core, addr, size);
        Some(result)
    }

    /// The pause before the access to memory in cycle `cycle` of the
    /// instruction, if the chip's other core has something to do before that.
    ///
    /// Only an instruction that makes several accesses pauses, from the second
    /// on. A single one is in its instruction's second cycle whichever core
    /// makes it, so that instructions in the order of their starts have their
    /// accesses in order too. The cycle of a pause is that of the start of an
    /// instruction that would make the access.
    fn pause(
        &self,
        cycle: Cycles,
        access: IoAccess,
        rights: &dyn Fn() -> Rights,
    ) -> Option<IoRequest> {
        let turn = self.start + u64::from(cycle.saturating_sub(1));
        (cycle > 1 && turn > self.chip.alone_until())
            .then(|| IoRequest::Pause(Pause { cycle: turn, access, rights: rights() }))
    }

    /// Make the access before which the instruction has paused, now that its
    /// turn has come. A peripheral may have it all the same, or the memory have
    /// come to refuse it meanwhile.
    fn paused_access(
        &mut self,
        access: IoAccess,
        rights: Rights,
    ) -> Result<Answer<u32, IoRequest>, ComponentFault> {
        let (IoAccess::Read(addr, size) | IoAccess::Write(addr, size, _)) = access else {
            unreachable!("an Arm core writes no single bits")
        };
        // A write takes effect at the edge that ends its cycle.
        let at = self.start + u64::from(matches!(access, IoAccess::Write(..)));
        if self.mem.refuses(addr, size, || rights) {
            return Ok(Answer::Io(IoRequest::Access(at, access, rights)));
        }
        match access {
            IoAccess::Write(addr, size, value) => match self.store(addr, size, value) {
                Some(result) => result.map(|()| Answer::Now(0)),
                None => Ok(Answer::Io(IoRequest::Access(at, access, rights))),
            },
            _ => Ok(match self.mem.fetch(addr, size) {
                Some(value) => Answer::Now(value),
                None => match self.chip.peek(addr, size, self.start) {
                    Some(value) => Answer::Now(value),
                    None => Answer::Io(IoRequest::Access(at, access, rights)),
                },
            }),
        }
    }
}

impl Bus for InstructionBus<'_> {
    type Io = IoRequest;

    fn fetch(
        &mut self,
        addr: u32,
        rights: &dyn Fn() -> Rights,
    ) -> Result<Answer<u16, IoRequest>, ComponentFault> {
        let chip = self.chip;
        let rights = &|| chip.rights(rights);
        self.mem.code_enter(addr)?;
        self.mem.fetch_check(addr, Size::Half, rights)?;
        if let Some(half) = self.mem.fetch(addr, Size::Half) {
            return Ok(Answer::Now(half as u16));
        }
        if let Some(half) = self.chip.peek(addr, Size::Half, self.start) {
            return Ok(Answer::Now(half as u16));
        }
        // The fetch comes before the instruction's first cycle is over.
        Ok(Answer::Io(IoRequest::Access(self.start, IoAccess::Read(addr, Size::Half), rights())))
    }

    fn read(
        &mut self,
        addr: u32,
        size: Size,
        rights: &dyn Fn() -> Rights,
        cycle: Cycles,
    ) -> Result<Answer<u32, IoRequest>, ComponentFault> {
        self.mem.access_check(addr, size, false)?;
        let chip = self.chip;
        let rights = &|| chip.rights(rights);
        let access = IoAccess::Read(addr, size);
        let at = self.start + u64::from(cycle);
        if self.mem.refuses(addr, size, rights) {
            return Ok(Answer::Io(IoRequest::Access(at, access, rights())));
        }
        if let Some(pause) = self.pause(cycle, access, rights) {
            return Ok(Answer::Io(pause));
        }
        if let Some(value) = self.mem.fetch(addr, size) {
            return Ok(Answer::Now(value));
        }
        if let Some(value) = self.chip.peek(addr, size, at) {
            return Ok(Answer::Now(value));
        }
        Ok(Answer::Io(IoRequest::Access(at, access, rights())))
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        rights: &dyn Fn() -> Rights,
        cycle: Cycles,
    ) -> Result<Answer<(), IoRequest>, ComponentFault> {
        self.mem.access_check(addr, size, true)?;
        let chip = self.chip;
        let rights = &|| chip.rights(rights);
        let access = IoAccess::Write(addr, size, value);
        // The write takes effect at the edge that ends its cycle.
        let edge = self.start + u64::from(cycle) + 1;
        if self.mem.refuses(addr, size, rights) {
            return Ok(Answer::Io(IoRequest::Access(edge, access, rights())));
        }
        if let Some(pause) = self.pause(cycle, access, rights) {
            return Ok(Answer::Io(pause));
        }
        if let Some(result) = self.store(addr, size, value) {
            return result.map(Answer::Now);
        }
        Ok(Answer::Io(IoRequest::Access(edge, access, rights())))
    }

    fn reservation_set(&mut self, range: Option<RangeInclusive<u32>>) {
        self.mem.reservation_set(self.chip.core_number(), range);
    }

    fn has_reservation(&self) -> bool {
        self.mem.has_reservation(self.chip.core_number())
    }

    fn wait_states(&mut self) -> Option<&mut dyn WaitStates> {
        self.mem.wait_states()
    }

    fn has_wait_states(&self, addr: u32) -> bool {
        self.mem.has_wait_states(addr)
    }

    fn store_delays_load(&self, store: u32, load: u32) -> bool {
        self.mem.store_delays_load(store, load)
    }

    fn run_note(&mut self, addr: u32, count: u32, write: bool) {
        if let Some(crossbar) = self.chip.crossbar() {
            crossbar.note_run(self.chip.core_number(), Run { addr, count, write });
        }
    }

    fn delay(&mut self, cycles: Cycles) {
        self.start += u64::from(cycles);
    }
}

/// Only memory, for reset, when nothing runs yet.
struct MemoryBus<'a>(&'a mut Memory);

impl Bus for MemoryBus<'_> {
    type Io = Infallible;

    fn fetch(
        &mut self,
        addr: u32,
        _: &dyn Fn() -> Rights,
    ) -> Result<Answer<u16, Infallible>, ComponentFault> {
        self.0
            .peek(addr, Size::Half)
            .map(|half| Answer::Now(half as u16))
            .ok_or(ComponentFault::BadProgramAddress { word_addr: addr })
    }

    fn read(
        &mut self,
        addr: u32,
        size: Size,
        _: &dyn Fn() -> Rights,
        _: Cycles,
    ) -> Result<Answer<u32, Infallible>, ComponentFault> {
        self.0.peek(addr, size).map(Answer::Now).ok_or(ComponentFault::BadDataAddress { addr })
    }

    fn write(
        &mut self,
        addr: u32,
        _: Size,
        _: u32,
        _: &dyn Fn() -> Rights,
        _: Cycles,
    ) -> Result<Answer<(), Infallible>, ComponentFault> {
        Err(ComponentFault::BadDataAddress { addr })
    }
}

/// The config of the core that a [`Builder`] is for if it names none.
#[cfg(feature = "armv6m")]
type DefaultConfig = Config;
#[cfg(not(feature = "armv6m"))]
type DefaultConfig = Infallible;

/// Describes a chip, to add it to a simulation: its [`Layout`], and the
/// config of its core, `K`. See [`layout::Builder`].
pub type Builder<K = DefaultConfig> = layout::Builder<K>;

/// What a chip is built from, such as a vendor's description of it, or a
/// [`Builder`] itself, for a core whose config is `K`.
///
/// That is [`Config`] for the ARMv6-M core, [`v7m::Config`] for the ARMv7-M
/// one and [`v8m::Config`] for the ARMv8-M one.
///
/// [`Standalone::new`](microsim_core::chip::Standalone::new) and [`Mcu::builder`] take
/// anything that implements it.
pub trait Describe<K = DefaultConfig>: Send + 'static {
    /// Describe the chip, adding the nets and drivers its peripherals need
    /// to its component, through `sim`, with its pins on the board's nets
    /// that `wiring` names.
    fn describe(
        self: Box<Self>,
        sim: &mut sim::Builder,
        wiring: Wiring,
    ) -> Result<Builder<K>, BuildError>;

    /// The supply pins of the chip's package, if its description has them.
    fn supplies(&self) -> Vec<SupplyPin> {
        Vec::new()
    }
}

#[cfg(feature = "armv6m")]
impl<D: Describe> From<D> for Box<dyn Describe> {
    fn from(describe: D) -> Self {
        Box::new(describe)
    }
}

#[cfg(feature = "armv7m")]
impl<D: Describe<v7m::Config>> From<D> for Box<dyn Describe<v7m::Config>> {
    fn from(describe: D) -> Self {
        Box::new(describe)
    }
}

#[cfg(feature = "armv8m")]
impl<D: Describe<v8m::Config>> From<D> for Box<dyn Describe<v8m::Config>> {
    fn from(describe: D) -> Self {
        Box::new(describe)
    }
}

impl<K: Send + 'static> Describe<K> for Builder<K> {
    fn describe(
        self: Box<Self>,
        _: &mut sim::Builder,
        _: Wiring,
    ) -> Result<Builder<K>, BuildError> {
        Ok(*self)
    }
}

/// What the chip around an Arm core needs of it, whichever architecture
/// it has. Each core's [`Core`] impl hands its work to the functions
/// below, which do it alike for each.
pub(crate) trait Cortex: Sized + Send + 'static {
    type Config: Clone;

    fn new(config: Self::Config) -> Self;
    /// Where a core configured as `config` has its vector table after reset.
    fn vector_table(_config: &Self::Config) -> u32 {
        0
    }
    fn now(&self) -> u64;
    /// The chip's interrupt request lines, line n for IRQ n.
    fn lines_set(&mut self, lines: &Lines);
    /// Whether the program asked for a system reset since this was last
    /// asked, as AIRCR.SYSRESETREQ does.
    fn reset_request_take(&mut self) -> bool;
    /// What tells an instruction that branches to itself from one that
    /// changes something: the PC, the SP, IPSR, and whether a lazy save of
    /// the floating-point state is to come, which keeps the others.
    fn place(&self) -> (u32, u32, u32, bool);
    fn sleeping(&self) -> bool;
    /// Where the core stands in deep sleep, if it sleeps that way.
    fn deep_sleep(&mut self) -> &mut Option<DeepSleep>;
    /// Have the peripheral `to` hear FPSCR's flags: false if the core has no
    /// FPU that outputs them.
    fn output_fp_flags(&mut self, _to: PeripheralId) -> bool {
        false
    }
    /// What the peripheral that hears FPSCR's flags was told, with the flags
    /// as they are, if one hears them.
    fn fp_output(&mut self) -> Option<(&mut FpOutput, u32)> {
        None
    }
    /// The pause of the instruction in progress, for a core that can share its
    /// chip with another.
    fn paused(&mut self) -> Option<&mut Option<Pause>> {
        None
    }
    /// Have the chip's other core get an event, as SEV does.
    fn event_send(&mut self) {}
    /// What the core has found, for the chip to be told. It waits for that,
    /// until [`Cortex::reported`].
    fn finding_take(&mut self) -> Option<(FindingKind, &'static str)> {
        None
    }
    /// Whether the answer the core waited for is that to a finding.
    fn reported(&mut self) -> bool {
        false
    }
    /// The halfwords of the last instruction, and where it branched to, if it
    /// did: for a core that can be on a bus with a crossbar.
    fn went_on(&self) -> (u8, Option<u32>) {
        (1, None)
    }
    /// Whether something wakes the core, with its lines as they were set.
    fn wakes(&mut self) -> bool;
    /// Whether an instruction that branches to itself takes as long each time.
    fn is_steady(&self) -> bool {
        true
    }
    /// Stop SysTick's clocks at the current cycle.
    fn systick_stop(&mut self);
    /// Start SysTick's clocks again at the current cycle.
    fn systick_start(&mut self);
    /// Have SysTick's reference clock be `count`, for a core whose SysTick can
    /// have one that is not a fraction of the core's clock.
    fn reference_set(&mut self, _count: DomainCount) {
        panic!("SysTick of this core has no reference clock of its own");
    }
    fn begin(&mut self, bus: &mut impl Bus) -> Option<Cycles>;
    fn finish<B: Bus>(&mut self, bus: &mut B) -> Slowly<B::Io>
    where
        B::Io: Send + 'static;
    fn resume<B: Bus>(&mut self, bus: &mut B, answer: Result<u32, ComponentFault>) -> Slowly<B::Io>
    where
        B::Io: 'static;
}

#[cfg(feature = "armv6m")]
impl Cortex for Cpu {
    type Config = Config;

    fn new(config: Config) -> Self {
        Cpu::new(config)
    }

    fn now(&self) -> u64 {
        Cpu::now(self)
    }

    fn lines_set(&mut self, lines: &Lines) {
        let (irqs, nmi) = nvic_lines(lines);
        self.irq_lines_set(irqs);
        self.nmi_line_set(nmi);
    }

    fn reset_request_take(&mut self) -> bool {
        std::mem::take(&mut self.reset_requested)
    }

    fn place(&self) -> (u32, u32, u32, bool) {
        (self.pc, self.sp(), self.ipsr, false)
    }

    fn sleeping(&self) -> bool {
        Cpu::sleeping(self)
    }

    fn deep_sleep(&mut self) -> &mut Option<DeepSleep> {
        &mut self.deep_sleep
    }

    fn paused(&mut self) -> Option<&mut Option<Pause>> {
        Some(&mut self.paused)
    }

    fn went_on(&self) -> (u8, Option<u32>) {
        Cpu::went_on(self)
    }

    fn wakes(&mut self) -> bool {
        Cpu::has_work(self)
    }

    fn systick_stop(&mut self) {
        if !self.config.sleeps_alike {
            self.scs.systick_stop(Cpu::now(self));
        }
    }

    fn systick_start(&mut self) {
        self.scs.systick_start(Cpu::now(self));
    }

    fn begin(&mut self, bus: &mut impl Bus) -> Option<Cycles> {
        Cpu::begin(self, bus)
    }

    fn finish<B: Bus>(&mut self, bus: &mut B) -> Slowly<B::Io>
    where
        B::Io: Send + 'static,
    {
        Cpu::finish(self, bus)
    }

    fn resume<B: Bus>(&mut self, bus: &mut B, answer: Result<u32, ComponentFault>) -> Slowly<B::Io>
    where
        B::Io: 'static,
    {
        Cpu::resume(self, bus, answer)
    }
}

#[cfg(feature = "armv7m")]
impl Cortex for v7m::Cpu {
    type Config = v7m::Config;

    fn new(config: v7m::Config) -> Self {
        v7m::Cpu::new(config)
    }

    fn now(&self) -> u64 {
        v7m::Cpu::now(self)
    }

    fn lines_set(&mut self, lines: &Lines) {
        self.irq_lines_set(lines.words());
    }

    fn reset_request_take(&mut self) -> bool {
        std::mem::take(&mut self.reset_requested)
    }

    fn place(&self) -> (u32, u32, u32, bool) {
        (self.pc, self.sp(), self.ipsr, self.scs.lspact())
    }

    fn sleeping(&self) -> bool {
        v7m::Cpu::sleeping(self)
    }

    fn deep_sleep(&mut self) -> &mut Option<DeepSleep> {
        &mut self.deep_sleep
    }

    fn output_fp_flags(&mut self, to: PeripheralId) -> bool {
        self.fp_output = self.config.fpu.then(|| FpOutput::new(to));
        self.config.fpu
    }

    fn fp_output(&mut self) -> Option<(&mut FpOutput, u32)> {
        Some((self.fp_output.as_mut()?, self.fpscr & fp_flags::FLAGS))
    }

    fn wakes(&mut self) -> bool {
        v7m::Cpu::has_work(self)
    }

    fn is_steady(&self) -> bool {
        v7m::Cpu::is_steady(self)
    }

    fn systick_stop(&mut self) {
        self.scs.systick_stop(v7m::Cpu::now(self));
    }

    fn systick_start(&mut self) {
        self.scs.systick_start(v7m::Cpu::now(self));
    }

    fn begin(&mut self, bus: &mut impl Bus) -> Option<Cycles> {
        v7m::Cpu::begin(self, bus)
    }

    fn finish<B: Bus>(&mut self, bus: &mut B) -> Slowly<B::Io>
    where
        B::Io: Send + 'static,
    {
        v7m::Cpu::finish(self, bus)
    }

    fn resume<B: Bus>(&mut self, bus: &mut B, answer: Result<u32, ComponentFault>) -> Slowly<B::Io>
    where
        B::Io: 'static,
    {
        v7m::Cpu::resume(self, bus, answer)
    }
}

#[cfg(feature = "armv8m")]
impl Cortex for v8m::Cpu {
    type Config = v8m::Config;

    fn new(config: v8m::Config) -> Self {
        v8m::Cpu::new(config)
    }

    fn vector_table(config: &v8m::Config) -> u32 {
        config.init_vtor
    }

    fn now(&self) -> u64 {
        v8m::Cpu::now(self)
    }

    fn lines_set(&mut self, lines: &Lines) {
        self.irq_lines_set(lines.words());
    }

    fn reset_request_take(&mut self) -> bool {
        std::mem::take(&mut self.reset_requested)
    }

    fn place(&self) -> (u32, u32, u32, bool) {
        (self.pc, self.sp(), self.ipsr, self.scs.lspact(self.is_secure()))
    }

    fn event_send(&mut self) {
        self.event_sent = true;
    }

    fn finding_take(&mut self) -> Option<(FindingKind, &'static str)> {
        let finding = self.finding.take();
        self.reporting = finding.is_some();
        finding
    }

    fn reported(&mut self) -> bool {
        std::mem::take(&mut self.reporting)
    }

    fn paused(&mut self) -> Option<&mut Option<Pause>> {
        Some(&mut self.paused)
    }

    fn sleeping(&self) -> bool {
        v8m::Cpu::sleeping(self)
    }

    fn deep_sleep(&mut self) -> &mut Option<DeepSleep> {
        &mut self.deep_sleep
    }

    fn output_fp_flags(&mut self, to: PeripheralId) -> bool {
        self.fp_output = self.config.fpu.then(|| FpOutput::new(to));
        self.config.fpu
    }

    fn fp_output(&mut self) -> Option<(&mut FpOutput, u32)> {
        Some((self.fp_output.as_mut()?, self.fpscr & fp_flags::FLAGS))
    }

    fn wakes(&mut self) -> bool {
        v8m::Cpu::has_work(self)
    }

    fn systick_stop(&mut self) {
        // It counts on in sleep that is not deep.
        if self.deep_sleep != Some(DeepSleep::Entering(deep_sleep::SLEEP)) {
            self.scs.systick_stop(v8m::Cpu::now(self));
        }
    }

    fn systick_start(&mut self) {
        self.scs.systick_start(v8m::Cpu::now(self));
    }

    fn reference_set(&mut self, count: DomainCount) {
        self.scs.reference_set(Arc::new(count));
    }

    fn begin(&mut self, bus: &mut impl Bus) -> Option<Cycles> {
        v8m::Cpu::begin(self, bus)
    }

    fn finish<B: Bus>(&mut self, bus: &mut B) -> Slowly<B::Io>
    where
        B::Io: Send + 'static,
    {
        v8m::Cpu::finish(self, bus)
    }

    fn resume<B: Bus>(&mut self, bus: &mut B, answer: Result<u32, ComponentFault>) -> Slowly<B::Io>
    where
        B::Io: 'static,
    {
        v8m::Cpu::resume(self, bus, answer)
    }
}

/// Build the chip that `describe` describes, around a core of type `C`.
fn build<C: Cortex + Core<Memory = Memory>>(
    sim: &mut sim::Builder,
    describe: Box<dyn Describe<<C as Cortex>::Config>>,
    wiring: Wiring,
) -> Result<Machine<C>, BuildError> {
    let mut builder = describe.describe(sim, wiring)?;
    let second_config = builder.second_config_take();
    let (config, layout) = builder.into_parts();
    let table = C::vector_table(&config);
    let readable = |addr: u32| layout.memories().peek(addr, Size::Word).is_some();
    if !readable(table) || !readable(table.wrapping_add(4)) {
        return Err(BuildError::Config {
            chip: layout.name().into(),
            why: format!("a Cortex-M core needs memory at {table:#010x} for its vector table"),
        });
    }
    let second_config = second_config.unwrap_or_else(|| config.clone());
    let second = layout.has_second_core().then(|| C::new(second_config));
    let mut core = C::new(config);
    if second.is_some() && core.paused().is_none() {
        return Err(BuildError::Config {
            chip: layout.name().into(),
            why: "a second core is not modelled for an ARMv7-M core".into(),
        });
    }
    if let Some(to) = layout.core_hearer()
        && !core.output_fp_flags(to)
    {
        return Err(BuildError::Config {
            chip: layout.name().into(),
            why: "a peripheral hears FPSCR's flags, but the core has no FPU that outputs them"
                .into(),
        });
    }
    Ok(layout.machine(core, second))
}

/// Take an interrupt, or execute one instruction, as [`Core::advance`].
fn advance<C: Cortex>(
    core: &mut C,
    lines: &Lines,
    mem: &mut Memory,
    chip: &Chip,
) -> Result<Step, ComponentFault> {
    if core.reset_request_take() {
        let what = "a system reset request (AIRCR.SYSRESETREQ)";
        return Ok(Step::Waiting(core.now(), Request::Reset(what)));
    }
    if let Some((kind, by)) = core.finding_take() {
        return Ok(Step::Waiting(core.now(), Request::Report(kind, by)));
    }
    core.lines_set(lines);
    if let Some(step) = fp_flags::advance(core) {
        return Ok(step);
    }
    if let Some(step) = deep_sleep::advance(core) {
        return Ok(step);
    }
    let (place, start, slept) = (core.place(), core.now(), core.sleeping());
    if let Some(crossbar) = chip.crossbar() {
        crossbar.note_start(chip.core_number(), start, place.0);
    }
    let mut bus = InstructionBus::new(mem, chip, start);
    let cycles = match core.begin(&mut bus) {
        Some(cycles) => Slowly::Done(Ok(cycles)),
        None => core.finish(&mut bus),
    };
    if bus.reservation_ended {
        core.event_send();
    }
    let cycles = match cycles {
        Slowly::Done(result) => result?,
        Slowly::Waiting(request) => return Ok(waiting(core, request)),
    };
    // An instruction may take no cycles too, such as one that pipelines.
    if cycles == 0 && core.sleeping() {
        if let Some(crossbar) = chip.crossbar() {
            crossbar.note_drop(chip.core_number());
        }
        return Ok(Step::Idle(1));
    }
    note_end(core, chip, mem, cycles);
    // An instruction that branches to itself changes nothing, so its
    // repetitions can be skipped, as long as the skipping stops where
    // an iteration would have ended anyway.
    if core.place() == place && !slept && !core.sleeping() && core.is_steady() {
        return Ok(Step::Idle(core.now() - start));
    }
    Ok(Step::Running)
}

/// Carry on with the instruction that waited, as [`Core::resume`].
///
/// An instruction that waited for a peripheral never branches to itself
/// unchanged, so it is never idle.
fn resume<C: Cortex>(
    core: &mut C,
    answer: Result<u32, ComponentFault>,
    mem: &mut Memory,
    chip: &Chip,
) -> Result<Step, ComponentFault> {
    if core.reported() || fp_flags::heard(core) {
        return answer.map(|_| Step::Running);
    }
    if let Some(step) = deep_sleep::heard(core) {
        return answer.map(|_| step);
    }
    let mut answer = answer;
    if let Some(Pause { cycle, access, rights }) = core.paused().and_then(Option::take) {
        let mut bus = InstructionBus::new(&mut *mem, chip, cycle + 1);
        let made = bus.paused_access(access, rights);
        if bus.reservation_ended {
            core.event_send();
        }
        answer = match made {
            Ok(Answer::Now(value)) => Ok(value),
            Ok(Answer::Io(request)) => return Ok(waiting(core, request)),
            Err(fault) => Err(fault),
        };
    }
    let mut bus = InstructionBus::new(&mut *mem, chip, core.now());
    let result = core.resume(&mut bus, answer);
    if bus.reservation_ended {
        core.event_send();
    }
    match result {
        Slowly::Done(result) => {
            note_end(core, chip, mem, result?);
            Ok(Step::Running)
        }
        Slowly::Waiting(request) => Ok(waiting(core, request)),
    }
}

/// Tell the chip's crossbar, if it has one, that the instruction is over, which
/// took `cycles`.
fn note_end<C: Cortex>(core: &C, chip: &Chip, mem: &Memory, cycles: Cycles) {
    if let Some(crossbar) = chip.crossbar() {
        let (halves, target) = core.went_on();
        crossbar.note_end(chip.core_number(), cycles, halves, target);
        let (next, ..) = core.place();
        // B, BX and BLX, and POP into PC.
        let branches = |op: u32| op >> 11 == 0x1C || op >> 8 == 0x47 || op >> 8 == 0xBD;
        if crossbar.follows()
            && target.is_none()
            && next & 2 != 0
            && mem.peek(next, Size::Half).is_some_and(branches)
        {
            crossbar.note_branch_next(chip.core_number());
        }
    }
}

/// What the instruction in progress waits for.
fn waiting<C: Cortex>(core: &mut C, request: IoRequest) -> Step {
    match request {
        IoRequest::Access(cycle, access, rights) => {
            Step::Waiting(cycle, Request::AccessAs(access, rights))
        }
        IoRequest::Pause(pause) => {
            let paused = core.paused().expect("only a core that shares its chip pauses");
            *paused = Some(pause);
            Step::Paused(pause.cycle)
        }
    }
}

#[cfg(feature = "armv6m")]
impl Core for Cpu {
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
        build(sim, describe, wiring)
    }

    fn now(&self) -> u64 {
        Cpu::now(self)
    }

    /// Reset from the vector table.
    fn reset(&mut self, mem: &mut Memory) {
        // Reset only reads the vector table's two words from memory, which
        // the builder made sure exists.
        Cpu::reset(self, &mut MemoryBus(mem)).expect("the vector table is readable");
    }

    fn advance(
        &mut self,
        lines: &Lines,
        mem: &mut Memory,
        chip: &Chip,
    ) -> Result<Step, ComponentFault> {
        advance(self, lines, mem, chip)
    }

    fn resume(
        &mut self,
        answer: Result<u32, ComponentFault>,
        mem: &mut Memory,
        chip: &Chip,
    ) -> Result<Step, ComponentFault> {
        resume(self, answer, mem, chip)
    }

    /// The RXEV input, which brings events from outside the core, as from
    /// another processor's SEV (DDI 0419E section B1.5.18).
    fn event_receive(&mut self) {
        Cpu::event_receive(self);
    }

    fn event_sent_take(&mut self) -> bool {
        std::mem::take(&mut self.event_sent)
    }

    fn wakes_at(&self) -> Option<u32> {
        Some(self.pc)
    }

    fn has_work(&mut self, lines: &Lines) -> bool {
        Cortex::lines_set(self, lines);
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

#[cfg(feature = "armv7m")]
impl Core for v7m::Cpu {
    type Memory = Memory;
    type Config = Box<dyn Describe<v7m::Config>>;

    fn supplies(describe: &Box<dyn Describe<v7m::Config>>) -> Vec<SupplyPin> {
        describe.supplies()
    }

    fn build(
        sim: &mut sim::Builder,
        describe: Box<dyn Describe<v7m::Config>>,
        wiring: Wiring,
    ) -> Result<Machine<v7m::Cpu>, BuildError> {
        build(sim, describe, wiring)
    }

    fn now(&self) -> u64 {
        v7m::Cpu::now(self)
    }

    /// Reset from the vector table.
    fn reset(&mut self, mem: &mut Memory) {
        // Reset only reads the vector table's two words from memory, which
        // the builder made sure exists.
        v7m::Cpu::reset(self, &mut MemoryBus(mem)).expect("the vector table is readable");
    }

    fn power_on(&mut self, mem: &mut Memory) {
        v7m::Cpu::power_on(self);
        Core::reset(self, mem);
    }

    fn advance(
        &mut self,
        lines: &Lines,
        mem: &mut Memory,
        chip: &Chip,
    ) -> Result<Step, ComponentFault> {
        advance(self, lines, mem, chip)
    }

    fn resume(
        &mut self,
        answer: Result<u32, ComponentFault>,
        mem: &mut Memory,
        chip: &Chip,
    ) -> Result<Step, ComponentFault> {
        resume(self, answer, mem, chip)
    }

    /// The RXEV input, which brings events from outside the core, as from
    /// another processor's SEV (DDI 0403E.e section B1.5.18).
    fn event_receive(&mut self) {
        v7m::Cpu::event_receive(self);
    }

    fn has_work(&mut self, lines: &Lines) -> bool {
        Cortex::lines_set(self, lines);
        v7m::Cpu::has_work(self)
    }

    /// SysTick.
    fn next_event(&self) -> Option<u64> {
        v7m::Cpu::next_event(self)
    }

    fn skip_until(&mut self, cycle: u64) {
        v7m::Cpu::skip_until(self, cycle);
    }
}

#[cfg(feature = "armv8m")]
impl Core for v8m::Cpu {
    type Memory = Memory;
    type Config = Box<dyn Describe<v8m::Config>>;

    fn supplies(describe: &Box<dyn Describe<v8m::Config>>) -> Vec<SupplyPin> {
        describe.supplies()
    }

    fn build(
        sim: &mut sim::Builder,
        describe: Box<dyn Describe<v8m::Config>>,
        wiring: Wiring,
    ) -> Result<Machine<v8m::Cpu>, BuildError> {
        build(sim, describe, wiring)
    }

    fn now(&self) -> u64 {
        v8m::Cpu::now(self)
    }

    /// Reset from the vector table.
    fn reset(&mut self, mem: &mut Memory) {
        // Reset only reads the vector table's two words from memory, which
        // the builder made sure exists.
        v8m::Cpu::reset(self, &mut MemoryBus(mem)).expect("the vector table is readable");
    }

    fn power_on(&mut self, mem: &mut Memory) {
        v8m::Cpu::power_on(self);
        Core::reset(self, mem);
    }

    /// From the vector table at `table`, as the INITNSVTOR input or INITSVTOR
    /// has it for this reset alone.
    fn reset_with(&mut self, table: u32, mem: &mut Memory) -> Result<(), ComponentFault> {
        for addr in [table, table.wrapping_add(4)] {
            mem.access_check(addr, Size::Word, false)?;
            mem.fetch(addr, Size::Word).ok_or(ComponentFault::BadDataAddress { addr })?;
        }
        let init_vtor = std::mem::replace(&mut self.config.init_vtor, table);
        Core::reset(self, mem);
        self.config.init_vtor = init_vtor;
        Ok(())
    }

    fn advance(
        &mut self,
        lines: &Lines,
        mem: &mut Memory,
        chip: &Chip,
    ) -> Result<Step, ComponentFault> {
        advance(self, lines, mem, chip)
    }

    fn resume(
        &mut self,
        answer: Result<u32, ComponentFault>,
        mem: &mut Memory,
        chip: &Chip,
    ) -> Result<Step, ComponentFault> {
        resume(self, answer, mem, chip)
    }

    /// SysTick's reference clock.
    fn count_set(&mut self, count: DomainCount) {
        Cortex::reference_set(self, count);
    }

    /// The RXEV input, which brings events from outside the core, as from
    /// another processor's SEV (DDI 0553B.z, SEV and WFE).
    fn event_receive(&mut self) {
        v8m::Cpu::event_receive(self);
    }

    fn event_sent_take(&mut self) -> bool {
        std::mem::take(&mut self.event_sent)
    }

    fn has_work(&mut self, lines: &Lines) -> bool {
        Cortex::lines_set(self, lines);
        self.finding.is_some() || v8m::Cpu::has_work(self)
    }

    fn next_event(&self) -> Option<u64> {
        v8m::Cpu::next_event(self)
    }

    fn skip_until(&mut self, cycle: u64) {
        v8m::Cpu::skip_until(self, cycle);
    }
}

/// The line with which a peripheral of an ARMv6-M chip requests the NMI, past
/// IRQ0 to IRQ31. That of an ARMv7-M or ARMv8-M chip is
/// [`nvic::NMI_LINE`](crate::nvic::NMI_LINE).
pub const NMI_LINE: u32 = 32;

/// The chip's interrupt request lines as the NVIC takes them, IRQ0 to IRQ31,
/// and whether the chip requests the NMI.
///
/// DDI 0419E section B3.4: "The ARMv6-M NVIC architecture supports up to 32
/// discrete interrupts, IRQ[31:0]". A chip whose peripherals request more
/// is built wrong.
#[cfg(feature = "armv6m")]
fn nvic_lines(lines: &Lines) -> (u32, bool) {
    let nmi = 1 << NMI_LINE;
    let low = match lines.words() {
        &[low, 0, 0, 0] => u32::try_from(low & !nmi).ok().map(|irqs| (irqs, low & nmi != 0)),
        _ => None,
    };
    low.expect("an ARMv6-M NVIC has no IRQ past IRQ31")
}

#[cfg(all(test, feature = "armv6m"))]
mod tests {
    use super::*;

    /// DDI 0419E section B3.4: an ARMv6-M NVIC has IRQ0 to IRQ31. The next line
    /// is the NMI's.
    #[test]
    fn line_32_of_an_armv6m_chip_is_the_nmi() {
        assert_eq!(nvic_lines(&Lines::line(31)), (1 << 31, false));
        assert_eq!(nvic_lines(&(Lines::line(NMI_LINE) | Lines::line(0))), (1, true));
    }

    #[test]
    #[should_panic(expected = "no IRQ past IRQ31")]
    fn an_armv6m_chip_has_no_line_past_the_nmi() {
        nvic_lines(&Lines::line(33));
    }
}
