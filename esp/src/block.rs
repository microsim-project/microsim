//! What every peripheral on the bus has in common: its registers' names, and
//! the accesses that it takes.
//!
//! "Access to all of ESP32-C3's modules/peripherals is word aligned" (TRM 1.4
//! section 14.7.6). Reading a byte or a halfword gives that part of the word,
//! as the same section has it succeed. Writing one does not, and can raise an
//! interrupt, which has no model: it is a fault here.

use std::collections::BTreeMap;
use std::sync::Arc;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Cx, Registers as Behaviour};
use microsim_core::peripheral::{BusCx, MemoryMapped, PeekCx, Peripheral, Reset, Signal, Size};
use microsim_core::sim::Time;
use microsim_desc::Peripheral as Description;

use crate::system::Gate;

/// The size of a peripheral's block of addresses (TRM 1.4 table 3.3-3).
const BLOCK: u32 = 0x1000;

/// The signal that has a peripheral's function look at what the peripherals
/// share once more.
pub(crate) const WAKE: u32 = 1;

/// The signal that asks the RTC controller for a reset, and with which that
/// tells the permission control of a reset of the CPU alone.
pub(crate) const RESET: u32 = 2;

/// The signal that tells a peripheral that it is let out of a reset of its own.
pub(crate) const RELEASED: u32 = 3;

/// The signal that tells a peripheral that its clock is turned off.
pub(crate) const CLOCK_OFF: u32 = 4;

/// The first cycle of the chip at or after `time`.
pub(crate) fn cycle_of<M: Model>(cx: &Cx<Block<M>>, time: Time) -> u64 {
    cx.nets(|_, clock| clock.edge_at_or_after(time))
}

/// Why a model refuses an access.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Refused {
    /// The register has no model, or there is none at the offset.
    NoModel,
    /// What is asked of the peripheral has no model.
    Unmodelled(&'static str),
    /// The manual leaves what is asked of the peripheral undefined.
    Undefined(&'static str),
}

/// Reading a register that can only be written.
pub(crate) const WRITE_ONLY: Refused = Refused::Undefined("a read of a write-only register");

/// Writing a register that can only be read.
pub(crate) const READ_ONLY: Refused = Refused::Undefined("a write to a read-only register");

/// The names of a peripheral's registers.
#[derive(Clone)]
pub(crate) struct Names {
    base: u32,
    /// By address.
    names: Arc<BTreeMap<u32, String>>,
}

impl Names {
    /// The address of the first register.
    pub fn base(&self) -> u32 {
        self.base
    }

    /// The fault for what a model refuses at `addr`.
    pub fn fault(&self, addr: u32, refused: Refused) -> PeripheralFault {
        match refused {
            Refused::NoModel => {
                let register = self.names.get(&(addr & !3)).cloned();
                PeripheralFault::NoModel { register, offset: addr - self.base }
            }
            Refused::Unmodelled(what) => PeripheralFault::Unmodelled { what },
            Refused::Undefined(what) => PeripheralFault::Undefined { what },
        }
    }
}

/// The addresses of a peripheral on the bus, or of two that have the same base.
pub(crate) struct Place<'a> {
    pub first: u32,
    pub last: u32,
    pub peripherals: Vec<&'a Description>,
}

impl Place<'_> {
    /// Its name on the bus: those of its peripherals, with slashes between.
    pub fn name(&self) -> String {
        let names: Vec<_> =
            self.peripherals.iter().map(|peripheral| &peripheral.name[..]).collect();
        names.join("/")
    }

    /// The names of its registers.
    pub fn names(&self) -> Names {
        let registers = self.peripherals.iter().flat_map(|peripheral| &peripheral.registers);
        let names = registers.map(|register| (register.address, register.name.clone()));
        Names { base: self.first, names: Arc::new(names.collect()) }
    }
}

/// Where `peripherals` are, in the order of their addresses. Each has the rest
/// of its block, up to the next.
pub(crate) fn places(peripherals: &[Description]) -> Vec<Place<'_>> {
    let mut by_base: BTreeMap<u32, Vec<&Description>> = BTreeMap::new();
    for peripheral in peripherals {
        let base = peripheral.base.expect("every peripheral of the chip has a base");
        by_base.entry(base).or_default().push(peripheral);
    }
    let mut places: Vec<Place> = Vec::new();
    for (first, peripherals) in by_base {
        if let Some(before) = places.last_mut() {
            before.last = before.last.min(first - 1);
        }
        places.push(Place { first, last: first | (BLOCK - 1), peripherals });
    }
    places
}

/// Whether a reset after `cause` is one of the whole chip (section 6.1.3),
/// which comes from the supply or from CHIP_EN.
pub(crate) fn is_chip_reset(cause: Reset) -> bool {
    matches!(cause, Reset::PowerOn | Reset::External | Reset::BrownOut)
}

/// What a peripheral does of its own. It names registers by their offsets.
pub(crate) trait Model: Clone + Send + 'static {
    /// A write while its clock is off does nothing, and a read gives what the
    /// register has. With any other peripheral either is a fault.
    const IS_SILENT_WITHOUT_CLOCK: bool = false;

    /// An access while it is held in reset, whether or not its clock is off,
    /// does nothing and reads 0. With any other peripheral it is a fault.
    const IS_SILENT_IN_RESET: bool = false;

    /// A write of a byte or a halfword changes only that. With any other
    /// peripheral it is a fault.
    const TAKES_NARROW_WRITES: bool = false;

    fn read(&mut self, offset: u32, bus: &mut BusCx) -> Result<u32, Refused>;

    fn write(&mut self, offset: u32, value: u32, bus: &mut BusCx) -> Result<(), Refused>;

    /// What a read at `offset` gives, if only the core changes that and reading
    /// does nothing else, for a register that the core looks at.
    fn peek(&self, offset: u32) -> Option<u32> {
        let _ = offset;
        None
    }

    /// The sources of the interrupt matrix that request an interrupt at
    /// `cycle`.
    fn interrupts(&self, cycle: u64) -> u64 {
        let _ = cycle;
        0
    }

    /// Another peripheral says `data` to it, by the signal [`RESET`]: one that
    /// asks the RTC controller for a reset, or the RTC controller that tells
    /// the permission control of one.
    fn signal(&mut self, data: [u32; 2], bus: &mut BusCx) {
        let _ = (data, bus);
        unreachable!("only these two take a signal with data");
    }

    /// Return to the state after a reset by `cause`. `initial` is the model as
    /// it was built.
    fn reset(&mut self, initial: &Self, cause: Reset, bus: &mut BusCx) {
        let _ = (cause, bus);
        self.clone_from(initial);
    }

    /// Return to the state after a reset of the peripheral alone.
    fn reset_alone(&mut self, initial: &Self, bus: &mut BusCx) {
        let _ = bus;
        self.clone_from(initial);
    }

    /// Start to run, as a reset of the peripheral alone ends.
    fn released(&mut self, bus: &mut BusCx) {
        let _ = bus;
    }

    /// Lose the clock that SYSTEM_PERIP_CLK_ENn_REG gates.
    fn clock_stop(&self) -> Result<(), Refused> {
        Ok(())
    }
}

/// A peripheral on the bus: its model and the names of its registers.
#[derive(Clone)]
pub(crate) struct Block<M> {
    names: Names,
    /// Its bits in the registers of [`crate::system`], if it has any.
    gate: Option<Gate>,
    pub model: M,
}

impl<M: Model> Block<M> {
    pub fn new(place: &Place, model: M) -> Block<M> {
        Block { names: place.names(), gate: Gate::of(&place.name()), model }
    }

    /// Whether a read, or an access that `writes`, reaches the peripheral.
    ///
    /// The manual does not say what one does while the clock is off or during a
    /// reset. An ESP32-C3 of revision 0.4 takes it without a trap. Without the
    /// clock UART0, UART1, TIMG1, SYSTIMER, I2C0, SPI2, LEDC and the DMA ignore
    /// writes and read what they have, and SHA reads 0. In reset all of them
    /// ignore writes and read 0. Firmware that relies on that has almost always
    /// forgotten a clock, so it is a fault but where known firmware does it.
    fn is_reached(&self, addr: u32, writes: bool, bus: &BusCx) -> Result<bool, PeripheralFault> {
        match self.gate {
            Some(gate) if gate.is_held(bus) && M::IS_SILENT_IN_RESET => Ok(false),
            Some(gate) if !gate.is_open(bus) && M::IS_SILENT_WITHOUT_CLOCK => Ok(!writes),
            Some(gate) if !gate.is_open(bus) => {
                let what = "an access while the peripheral's clock is off (SYSTEM_PERIP_CLK_EN)";
                Err(self.names.fault(addr, Refused::Undefined(what)))
            }
            // The chip itself only knows of a reset that a write began, and
            // some peripherals are held in reset from the start.
            Some(gate) if gate.is_held(bus) => {
                let what = "an access while the peripheral is held in reset (SYSTEM_PERIP_RST_EN)";
                Err(self.names.fault(addr, Refused::Undefined(what)))
            }
            _ => Ok(true),
        }
    }
}

/// What an access of `size` at `addr` reads of `word`, the word around it.
pub(crate) fn lanes(word: u32, addr: u32, size: Size) -> u32 {
    let part = word >> (8 * (addr & 3));
    match size {
        Size::Byte => part & 0xFF,
        Size::Half => part & 0xFFFF,
        Size::Word => part,
    }
}

impl<M: Model> MemoryMapped for Block<M> {
    fn peek(&self, addr: u32, size: Size, _: &PeekCx) -> Option<u32> {
        self.model.peek((addr & !3) - self.names.base).map(|word| lanes(word, addr, size))
    }

    fn is_reached_in_reset(&self) -> bool {
        M::IS_SILENT_IN_RESET
    }

    fn read(&mut self, addr: u32, size: Size, bus: &mut BusCx) -> Result<u32, PeripheralFault> {
        if !self.is_reached(addr, false, bus)? {
            return Ok(0);
        }
        let offset = (addr & !3) - self.names.base;
        let word = self.model.read(offset, bus).map_err(|why| self.names.fault(addr, why))?;
        Ok(lanes(word, addr, size))
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        bus: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if !self.is_reached(addr, true, bus)? {
            return Ok(());
        }
        let offset = (addr & !3) - self.names.base;
        let result = match size {
            Size::Word => self.model.write(offset, value, bus),
            _ if M::TAKES_NARROW_WRITES => {
                let mask = lanes(u32::MAX, 0, size) << (8 * (addr & 3));
                let word = self.model.read(offset, bus);
                word.and_then(|word| {
                    let value = word & !mask | value << (8 * (addr & 3)) & mask;
                    self.model.write(offset, value, bus)
                })
            }
            _ => Err(Refused::Undefined("a write of less than a word to a peripheral")),
        };
        result.map_err(|why| self.names.fault(addr, why))
    }
}

impl<M: Model> Behaviour for Block<M> {
    fn interrupts(&self, cycle: u64) -> u64 {
        self.model.interrupts(cycle)
    }

    /// Another peripheral has changed what they share, or asks for a reset.
    fn signal(&mut self, signal: Signal, bus: &mut BusCx) -> Result<(), PeripheralFault> {
        match signal.number {
            WAKE => {}
            RESET => self.model.signal(signal.data, bus),
            RELEASED => self.model.released(bus),
            CLOCK_OFF => {
                let stopped = self.model.clock_stop();
                return stopped.map_err(|why| self.names.fault(self.names.base, why));
            }
            _ => unreachable!("the peripherals have no other signal"),
        }
        Ok(())
    }

    fn reset(&mut self, initial: &Self, cause: Reset, bus: &mut BusCx) {
        self.model.reset(&initial.model, cause, bus);
    }

    /// A reset of the peripheral by its bit in SYSTEM_PERIP_RST_ENn_REG.
    fn reset_alone(&mut self, initial: &Self, bus: &mut BusCx) -> Result<(), PeripheralFault> {
        self.model.reset_alone(&initial.model, bus);
        Ok(())
    }
}

/// A peripheral without a model: touching it stops the run with a fault that
/// names the register.
pub(crate) struct Unmodelled(pub Names);

impl MemoryMapped for Unmodelled {
    fn read(&mut self, addr: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Err(self.0.fault(addr, Refused::NoModel))
    }

    fn write(&mut self, addr: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Err(self.0.fault(addr, Refused::NoModel))
    }
}

impl Peripheral for Unmodelled {
    fn poll(&mut self, _: &mut BusCx) {}

    /// It has no state to reset.
    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}
