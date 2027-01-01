//! What every peripheral of an nRF52 has in common: tasks, events, shortcuts
//! and interrupts.
//!
//! 4413_417 v1.11 section 6.1. A task starts something in a peripheral, and an
//! event says that something has happened. Each has a register: writing 1 to a
//! task's triggers it, and an event's reads as 1 from when it was generated
//! until firmware writes 0 to it. Shortcuts connect events with tasks of the
//! same peripheral. An event whose bit in INTEN is set requests the
//! peripheral's interrupt for as long as its register reads as 1.
//!
//! [`Block`] has all that, and a [`Model`] is what the peripheral does of its
//! own.
//!
//! # Timing
//!
//! A shortcut triggers its task at the cycle of the event, and the PPI those of
//! its channels later: see [`crate::ppi`]. An event requests
//! its interrupt from the next cycle.
//!
//! An event that is cleared, or an interrupt that is disabled, stops requesting
//! from the next cycle too. On the chip that "can take up to four CPU clock
//! cycles to take effect" (section 6.1.8), so that a handler that clears its
//! event last may run twice. That does not happen here.
// TODO: measure on hardware how many cycles it takes.
//!
//! # What is a fault
//!
//! What the document does not define: writing anything but 1 or 0 to a task, or
//! but 0 to an event, reading a task but the USBD's, setting a reserved bit of
//! SHORTS or INTEN, and an access of fewer than 32 bits. A 0 written to a task
//! does nothing. The workaround for erratum 20 does that (4413_679 v1.4 section
//! 3.1).

use std::collections::VecDeque;

use microsim_core::chip::oscillator::Unrecognised;
use microsim_core::peripheral::task::{Cx, Registers as Behaviour};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Signal, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::NetId;
use microsim_core::{ComponentId, Finding, PeripheralFault};

use crate::nvmc::Area;
use crate::ppi::{EVENT, event_tell};
use crate::unmodelled::{Group, Registers};

/// The signal that triggers a task, the one whose register is at the address in
/// the first word of its data.
pub(crate) const TASK: u32 = 1;

/// The signal that has a peripheral's function look at its registers, and at
/// what the peripherals share, once more.
pub(crate) const WAKE: u32 = 3;

/// The signal that tells the GPIOTE of a rising edge of a port's DETECT signal,
/// and POWER that one is high in System OFF.
pub(crate) const DETECT: u32 = 4;

/// The signal that tells POWER of the ANADETECT signal of the LPCOMP.
pub(crate) const ANADETECT: u32 = 5;

/// The signal that tells the LPCOMP that the chip has left System OFF.
pub(crate) const WOKEN: u32 = 6;

const EVENTS: u32 = 0x100;
const SHORTS: u32 = 0x200;
const INTEN: u32 = 0x300;
const INTENSET: u32 = 0x304;
const INTENCLR: u32 = 0x308;

/// Why a model refuses an access or a task.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Refused {
    /// The register has no model, or there is none at the offset.
    NoModel,
    /// What is asked of the peripheral has no model.
    Unmodelled(&'static str),
    /// The component `part` of the board is `what`, which the peripheral cannot
    /// work with.
    Circuit { part: ComponentId, what: &'static str },
    /// The document leaves what is asked of the peripheral undefined.
    Undefined(&'static str),
}

impl From<Unrecognised> for Refused {
    fn from(Unrecognised { component, why }: Unrecognised) -> Refused {
        Refused::Circuit { part: component, what: why.what() }
    }
}

/// The bit of the event whose register is at `offset`.
pub(crate) fn event_bit(offset: u32) -> u32 {
    1 << ((offset - EVENTS) / 4)
}

/// A shortcut: its bit in SHORTS, and the offsets of the registers of its event
/// and its task.
pub(crate) type Short = (u32, u32, u32);

/// What a peripheral does of its own.
///
/// It names registers by their offsets from the peripheral's base, tasks and
/// events too. It only sees the registers that are not the interface's.
pub(crate) trait Model: Clone + Send + 'static {
    const SHORTS: &'static [Short] = &[];

    /// The bits of the shortcuts that this one of its kind has, of those whose
    /// events it has.
    fn shortcuts(&self) -> u32 {
        u32::MAX
    }

    /// Whether a task can be read, and reads as 0. The document only has them
    /// written.
    const READS_TASKS: bool = false;

    /// Do the task whose register is at `task`, one that the description has.
    fn task(&mut self, task: u32, io: &mut Io) -> Result<(), Refused>;

    /// An event of another peripheral that an enabled channel waits for has
    /// come, the one whose register has the address `event`. Only the PPI hears
    /// of any.
    fn event(&mut self, event: u32, io: &mut Io) {
        let _ = (event, io);
        unreachable!("only the PPI is told of events");
    }

    /// The DETECT signal of a port has risen, which the GPIOTE hears of, or is
    /// high in System OFF, which POWER hears of.
    fn detected(&mut self, io: &mut Io) {
        let _ = io;
        unreachable!("only the GPIOTE and POWER are told of the DETECT signal");
    }

    /// The LPCOMP has given its ANADETECT signal, which POWER hears of.
    fn compared(&mut self, io: &mut Io) {
        let _ = io;
        unreachable!("only POWER is told of the ANADETECT signal");
    }

    /// The chip has left System OFF, which the LPCOMP hears of.
    fn woken(&mut self) {
        unreachable!("only the LPCOMP is told of the end of System OFF");
    }

    /// Whether the model hears of the core's sleep.
    const HEARS_SLEEP: bool = false;

    /// The core has gone to sleep, or it wakes.
    fn sleep(&mut self, is_asleep: bool, io: &mut Io) -> Result<(), Refused> {
        let _ = (is_asleep, io);
        Ok(())
    }

    /// Whether a transfer by EasyDMA has yet to end.
    fn is_transferring(&self) -> bool {
        false
    }

    /// The nets that the model waits for.
    fn nets(&self, bus: &BusCx) -> Vec<NetId> {
        let _ = bus;
        Vec::new()
    }

    /// One of the nets may have changed, or a register was written.
    fn wake(&mut self, io: &mut Io) -> Result<(), Refused> {
        let _ = io;
        Ok(())
    }

    /// The cycle at which the model does something by itself next.
    fn next(&self, io: &Io) -> Option<u64> {
        let _ = io;
        None
    }

    /// Do what is due first, once [`Model::next`] has come.
    fn step(&mut self, io: &mut Io) -> Result<(), Refused> {
        let _ = io;
        Ok(())
    }

    /// Nothing is due up to the cycle being processed.
    fn settle(&mut self, io: &Io) {
        let _ = io;
    }

    fn read(&mut self, offset: u32, io: &mut Io) -> Result<u32, Refused> {
        let _ = (offset, io);
        Err(Refused::NoModel)
    }

    fn write(&mut self, offset: u32, value: u32, io: &mut Io) -> Result<(), Refused> {
        let _ = (offset, value, io);
        Err(Refused::NoModel)
    }

    /// Begin a read of what is at `offset` in the block's window, which the
    /// model's function answers.
    fn window_read(&mut self, offset: u32, size: Size, io: &mut Io) -> Result<(), Refused> {
        let _ = (offset, size, io);
        unreachable!("only the QSPI has a window");
    }

    /// The events whose registers a reset by `cause` leaves as they are.
    fn retained(cause: Reset) -> &'static [u32] {
        let _ = cause;
        &[]
    }

    /// Whether a reset by `cause` leaves the registers of the interface as they
    /// are.
    fn survives(cause: Reset) -> bool {
        let _ = cause;
        false
    }

    /// Return to the state after a reset by `cause`. `initial` is the model as
    /// it was built.
    fn reset(&mut self, initial: &Self, cause: Reset, bus: &mut BusCx) {
        let _ = (cause, bus);
        self.clone_from(initial);
    }
}

/// The registers of the interface.
#[derive(Clone)]
struct Interface {
    /// The registers of the block, for their names and for which there are.
    registers: Registers,
    /// The address of the PPI.
    ppi: u32,
    /// The number of the interrupt, if it has one.
    irq: Option<u32>,
    /// The events that there are: bit n is the one with the nth register.
    events: u32,
    /// Two events whose connections to the PPI are swapped, if any are.
    swapped: Option<[u32; 2]>,
    /// The bits that SHORTS has.
    shortcuts: u32,
    /// The events that were generated and not cleared since.
    generated: u32,
    /// INTEN: "Each event implemented in the peripheral is associated with a
    /// specific bit position", which is that of the event in `events`.
    enabled: u32,
    shorts: u32,
    /// The tasks that shortcuts triggered and that are still to be done.
    triggered: VecDeque<u32>,
    requests: Requests,
}

/// Whether the interrupt is requested, which changes from the edge after the
/// one of its cause.
#[derive(Clone, Copy, Default)]
struct Requests {
    /// The edge of the latest change.
    since: u64,
    /// Whether it is requested up to that edge, and after it.
    before: bool,
    after: bool,
}

impl Requests {
    fn at(self, cycle: u64) -> bool {
        if cycle <= self.since { self.before } else { self.after }
    }

    fn set(&mut self, cycle: u64, requested: bool) {
        if requested == self.after {
            return;
        }
        if cycle != self.since {
            (self.before, self.since) = (self.after, cycle);
        }
        self.after = requested;
    }
}

/// What a model reaches besides its own registers: the interface, and the chip.
pub(crate) struct Io<'a, 'b> {
    interface: &'a mut Interface,
    shorts: &'static [Short],
    pub bus: &'a mut BusCx<'b>,
}

impl Io<'_, '_> {
    /// Generate the event whose register is at `event`, at the cycle being
    /// processed. The tasks that shortcuts connect it with are done once the
    /// model returns, and the PPI hears of it.
    pub fn event(&mut self, event: u32) {
        let bit = event_bit(event);
        assert!(self.interface.events & bit != 0, "the description has the event at {event:#x}");
        self.interface.generated |= bit;
        for &(short, from, task) in self.shorts {
            if from == event && self.interface.shorts & 1 << short != 0 {
                self.interface.triggered.push_back(task);
            }
        }
        let routed = match self.interface.swapped {
            Some([one, other]) if one == event => other,
            Some([one, other]) if other == event => one,
            _ => event,
        };
        event_tell(self.interface.ppi, self.interface.registers.base + routed, self.bus);
    }

    /// Generate the event whose register is at `event` in a peripheral that has
    /// a register EVTEN, in which the event is enabled if `routed`. It has no
    /// shortcuts.
    ///
    /// By figure 140 (4413_417 v1.11 section 6.22.6) the event reaches its
    /// register if it is enabled in EVTEN or INTEN, and the PPI only if it is
    /// in EVTEN.
    pub fn event_routed(&mut self, event: u32, routed: bool) {
        if routed {
            self.event(event);
        } else {
            self.interface.generated |= self.interface.enabled & event_bit(event);
        }
    }

    /// Report that firmware did `by`, which the document does not define, where
    /// the model does what the chip was measured to do.
    pub fn undocumented(&mut self, by: &'static str) {
        self.bus.report(Finding::undocumented(self.bus.time(), by));
    }

    /// Have the peripheral's function look at its registers once more, as it
    /// does after they were written.
    pub fn wake(&mut self) {
        let base = self.interface.registers.base;
        self.bus.peripheral_signal(base, Signal { number: WAKE, data: [base, 0] });
    }

    /// Reset the registers of the interface, as a peripheral that firmware
    /// turned off does.
    pub fn reset(&mut self) {
        let interface = &mut *self.interface;
        (interface.generated, interface.enabled, interface.shorts) = (0, 0, 0);
    }

    /// Whether the shortcut with this bit in SHORTS is enabled.
    pub fn is_short(&self, bit: u32) -> bool {
        self.interface.shorts >> bit & 1 == 1
    }

    /// The bits of the events whose interrupts are enabled.
    pub fn enabled(&self) -> u32 {
        self.interface.enabled
    }
}

/// A peripheral on the bus, or the peripherals that share a base address: the
/// common interface, and its model.
#[derive(Clone)]
pub(crate) struct Block<M> {
    interface: Interface,
    pub model: M,
    /// Where the peripheral has memory of its own, if it does.
    window: Option<Area>,
    /// The chip went into System OFF during a transfer by EasyDMA.
    is_interrupted: bool,
}

impl<M: Model> Block<M> {
    /// The peripherals of `group`, with `model`, on a chip whose PPI is at
    /// `ppi`. The tasks and events are those that the description has.
    pub fn new(group: &Group, ppi: u32, model: M) -> Block<M> {
        let registers = group.registers();
        let events = (0..32).filter(|n| registers.name(EVENTS + 4 * n).is_some());
        let events = events.fold(0, |bits, n| bits | 1 << n);
        let shortcuts = M::SHORTS.iter().filter(|(_, event, _)| registers.name(*event).is_some());
        let shortcuts = shortcuts.fold(0, |bits, &(short, ..)| bits | 1 << short);
        let shortcuts = shortcuts & model.shortcuts();
        let interface = Interface {
            swapped: None,
            ppi,
            irq: group.irq(),
            events,
            registers,
            shortcuts,
            generated: 0,
            enabled: 0,
            shorts: 0,
            triggered: VecDeque::new(),
            requests: Requests::default(),
        };
        Block { interface, model, window: None, is_interrupted: false }
    }

    /// It with memory of its own at `window`.
    pub fn with_window(mut self, window: Area) -> Block<M> {
        self.window = Some(window);
        self
    }

    /// The offset of `address` in the window, if it is there.
    fn window_offset(&self, address: u32) -> Option<u32> {
        let (start, size) = self.window?;
        address.checked_sub(start).filter(|&offset| offset < size)
    }

    /// It with the connections of `events` to the PPI swapped.
    pub fn with_swapped(mut self, events: [u32; 2]) -> Block<M> {
        self.interface.swapped = Some(events);
        self
    }

    /// Have the model do something, then the tasks that shortcuts triggered
    /// with it.
    fn act<T>(
        &mut self,
        bus: &mut BusCx,
        act: impl FnOnce(&mut M, &mut Io) -> Result<T, Refused>,
    ) -> Result<T, Refused> {
        let mut io = Io { interface: &mut self.interface, shorts: M::SHORTS, bus };
        let result = act(&mut self.model, &mut io)?;
        while let Some(task) = io.interface.triggered.pop_front() {
            self.model.task(task, &mut io)?;
            io.wake();
        }
        self.request(bus);
        Ok(result)
    }

    /// Have the model do what is due by now.
    fn catch_up(&mut self, bus: &mut BusCx) -> Result<(), Refused> {
        while self.next(bus).is_some_and(|cycle| cycle <= bus.cycle) {
            self.act(bus, M::step)?;
        }
        let io = Io { interface: &mut self.interface, shorts: M::SHORTS, bus };
        self.model.settle(&io);
        Ok(())
    }

    /// The cycle at which the model does something by itself next.
    fn next(&mut self, bus: &mut BusCx) -> Option<u64> {
        self.model.next(&Io { interface: &mut self.interface, shorts: M::SHORTS, bus })
    }

    /// Have the model do something, after what was due before.
    fn run<T>(
        &mut self,
        bus: &mut BusCx,
        act: impl FnOnce(&mut M, &mut Io) -> Result<T, Refused>,
    ) -> Result<T, Refused> {
        self.catch_up(bus)?;
        let result = self.act(bus, act)?;
        // What it did may be due at once.
        self.catch_up(bus)?;
        Ok(result)
    }

    /// Have the model do something as the peripheral is polled. What it refuses
    /// stops the run.
    pub fn drive(
        &mut self,
        bus: &mut BusCx,
        act: impl FnOnce(&mut M, &mut Io) -> Result<(), Refused>,
    ) {
        if let Err(refused) = self.run(bus, act) {
            bus.fault(self.fault(self.interface.registers.base, refused));
        }
    }

    /// Request the interrupt, or stop to.
    fn request(&mut self, bus: &BusCx) {
        let interface = &mut self.interface;
        interface.requests.set(bus.cycle, interface.generated & interface.enabled != 0);
    }

    fn task(&mut self, task: u32, bus: &mut BusCx) -> Result<(), Refused> {
        self.run(bus, |model, io| model.task(task, io))
    }

    fn fault(&self, address: u32, refused: Refused) -> PeripheralFault {
        match refused {
            Refused::NoModel => self.interface.registers.no_model(address),
            Refused::Unmodelled(what) => PeripheralFault::Unmodelled { what },
            Refused::Circuit { part, what } => PeripheralFault::Circuit { part, what },
            Refused::Undefined(what) => PeripheralFault::Undefined { what },
        }
    }

    /// Read a register of the interface, if the one at `offset` is one.
    fn interface_read(&self, offset: u32) -> Option<Result<u32, Refused>> {
        let interface = &self.interface;
        interface.registers.name(offset)?;
        Some(Ok(match offset {
            0..EVENTS if M::READS_TASKS => 0,
            0..EVENTS => return Some(Err(Refused::Undefined("a read of a task"))),
            EVENTS..SHORTS => u32::from(interface.generated & event_bit(offset) != 0),
            SHORTS => interface.shorts,
            // "reading back the INTENSET or INTENCLR register returns the same
            // information as in INTEN."
            INTEN | INTENSET | INTENCLR => interface.enabled,
            _ => return None,
        }))
    }

    /// Write a register of the interface, if the one at `offset` is one.
    fn interface_write(
        &mut self,
        offset: u32,
        value: u32,
        bus: &mut BusCx,
    ) -> Option<Result<(), Refused>> {
        let interface = &mut self.interface;
        interface.registers.name(offset)?;
        let reserved = value & !interface.events != 0;
        match offset {
            0..EVENTS if value == 0 => return Some(Ok(())),
            0..EVENTS if value == 1 => return Some(self.task(offset, bus)),
            0..EVENTS => {
                return Some(Err(Refused::Undefined("a write of other than 0 or 1 to a task")));
            }
            // "An event register is only cleared when firmware writes 0 to it."
            EVENTS..SHORTS if value == 0 => {
                interface.generated &= !event_bit(offset);
            }
            EVENTS..SHORTS => {
                return Some(Err(Refused::Undefined("a write of other than 0 to an event")));
            }
            SHORTS if value & !interface.shortcuts != 0 => {
                return Some(Err(Refused::Undefined("a write of 1 to a reserved bit of SHORTS")));
            }
            SHORTS => interface.shorts = value,
            INTEN | INTENSET if reserved => {
                return Some(Err(Refused::Undefined("a write of 1 to a reserved bit of INTEN")));
            }
            INTEN => interface.enabled = value,
            INTENSET => interface.enabled |= value,
            // Section 6.1.2 has firmware write 0xFFFF_FFFF.
            INTENCLR => interface.enabled &= !value,
            _ => return None,
        }
        self.request(bus);
        Some(Ok(()))
    }

    fn check(&self, size: Size) -> Result<(), PeripheralFault> {
        match size {
            Size::Word => Ok(()),
            _ => Err(PeripheralFault::Undefined { what: "an access of fewer than 32 bits" }),
        }
    }
}

impl<M: Model> MemoryMapped for Block<M> {
    fn read(&mut self, address: u32, size: Size, bus: &mut BusCx) -> Result<u32, PeripheralFault> {
        if let Some(offset) = self.window_offset(address) {
            bus.defer()?;
            let begun = self.run(bus, |model, io| model.window_read(offset, size, io));
            return begun.map(|()| 0).map_err(|refused| self.fault(address, refused));
        }
        self.check(size)?;
        let offset = address - self.interface.registers.base;
        self.catch_up(bus).map_err(|refused| self.fault(address, refused))?;
        let read = self
            .interface_read(offset)
            .unwrap_or_else(|| self.run(bus, |model, io| model.read(offset, io)));
        read.map_err(|refused| self.fault(address, refused))
    }

    fn write(
        &mut self,
        address: u32,
        size: Size,
        value: u32,
        bus: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if self.window_offset(address).is_some() {
            return Err(PeripheralFault::BadDataAddress { addr: address });
        }
        self.check(size)?;
        let offset = address - self.interface.registers.base;
        self.catch_up(bus).map_err(|refused| self.fault(address, refused))?;
        let written = self
            .interface_write(offset, value, bus)
            .unwrap_or_else(|| self.run(bus, |model, io| model.write(offset, value, io)));
        written.map_err(|refused| self.fault(address, refused))
    }
}

impl<M: Model> Behaviour for Block<M> {
    fn interrupts(&self, cycle: u64) -> u64 {
        match self.interface.irq {
            Some(irq) if self.interface.requests.at(cycle) => 1 << irq,
            _ => 0,
        }
    }

    fn signal(&mut self, signal: Signal, bus: &mut BusCx) -> Result<(), PeripheralFault> {
        let address = signal.data[0];
        let done = match signal.number {
            TASK => self.task(address - self.interface.registers.base, bus),
            EVENT => self.run(bus, |model, io| {
                model.event(address, io);
                Ok(())
            }),
            DETECT => self.run(bus, |model, io| {
                model.detected(io);
                Ok(())
            }),
            ANADETECT => self.run(bus, |model, io| {
                model.compared(io);
                Ok(())
            }),
            WOKEN => {
                self.model.woken();
                Ok(())
            }
            WAKE => Ok(()),
            number => unreachable!("no peripheral is told of {number}"),
        };
        done.map_err(|refused| self.fault(address, refused))
    }

    fn sleep(&mut self, mode: Option<u32>, bus: &mut BusCx) -> Result<bool, PeripheralFault> {
        if M::HEARS_SLEEP {
            let slept = self.run(bus, |model, io| model.sleep(mode.is_some(), io));
            slept.map_err(|refused| self.fault(self.interface.registers.base, refused))?;
        }
        Ok(M::HEARS_SLEEP)
    }

    fn reset(&mut self, initial: &Self, cause: Reset, bus: &mut BusCx) {
        if !M::survives(cause) {
            let retained = M::retained(cause).iter();
            let retained = retained.fold(0, |bits, event| bits | event_bit(*event));
            let generated = self.interface.generated & retained;
            self.interface.clone_from(&initial.interface);
            self.interface.generated |= generated;
        }
        self.is_interrupted = cause == Reset::Standby && self.model.is_transferring();
        self.model.reset(&initial.model, cause, bus);
    }
}

/// Have the model of a peripheral do what is due, when it is, and see its nets
/// change.
pub(crate) async fn run<M: Model>(cx: Cx<Block<M>>) {
    // Section 5.3.3: "Before entering System OFF mode, all on-going EasyDMA
    // transactions need to have completed."
    if cx.regs(|block| block.is_interrupted) {
        cx.fault(PeripheralFault::Undefined { what: "System OFF during a transfer by EasyDMA" });
    }
    loop {
        let (next, nets) = cx.access(|block, bus| {
            block.drive(bus, M::wake);
            (block.next(bus), block.model.nets(bus))
        });
        let waits = nets.into_iter().map(|net| cx.changed(net));
        first(waits.chain(next.map(|cycle| cx.until(cycle))).chain([cx.written()])).await;
    }
}
