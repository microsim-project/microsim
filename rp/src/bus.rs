//! What every peripheral of an RP2040 or an RP2350 has in common on the bus.

use std::task::Waker;

use microsim_core::chip::BuildError;
use microsim_core::chip::oscillator::Unrecognised;
#[cfg(all(test, feature = "rp2040"))]
use microsim_core::chip::{Wiring, oscillator::Pins};
use microsim_core::peripheral::task::Registers;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Signal, Size};
use microsim_core::{ComponentId, Finding, PeripheralFault};
use microsim_desc::Peripheral as Described;

use crate::clocks::gates::Mask;
use crate::{BLOCK, Shared};

/// The fault of an access to the RP2350's second copy of a peripheral.
pub(crate) const UNREPLICATED: &str = "an access without replicated data, at 0x4000 and up";

/// The names of a peripheral's registers, for the faults it raises. The
/// chip names the peripheral.
#[derive(Clone, Debug)]
pub(crate) struct Names {
    base: u32,
    /// The offset, size in bytes and name of each register.
    registers: Vec<(u32, u32, String)>,
}

impl Names {
    pub(crate) fn new(peripheral: &Described, base: u32) -> Self {
        let registers = peripheral
            .registers
            .iter()
            .map(|register| (register.address - base, register.size / 8, register.name.clone()))
            .collect();
        Names { base, registers }
    }

    /// The address of the peripheral.
    pub(crate) fn base(&self) -> u32 {
        self.base
    }

    /// The offset of `address` from the peripheral's base.
    pub(crate) fn offset(&self, address: u32) -> u32 {
        address - self.base
    }

    /// The fault for an access at `address` that has no model, naming the
    /// register the description has there. At an alias for atomic access
    /// it names the register the alias is of.
    pub(crate) fn no_model(&self, address: u32) -> PeripheralFault {
        let offset = self.offset(address);
        let register = self
            .registers
            .iter()
            .find(|(start, size, _)| (*start..start + size).contains(&(offset % BLOCK)))
            .map(|(_, _, name)| name.clone());
        PeripheralFault::NoModel { register, offset }
    }
}

/// The wait states of a data access to `addr` on the RP2040, by a processor or
/// the DMA.
///
/// The registers on the APB cost some: an access takes "two cycles minimum",
/// and "the bridge adds an additional cycle to read accesses" and "two
/// additional cycles to write accesses" (section 2.1.3). The first of them is
/// no wait state, as the "AHB-Lite fabric offers zero-wait-state access
/// everywhere". The sums agree with an RP2040 B1, on which a loop that writes
/// and reads RESETS takes 14 cycles, of which 9 are the core's.
///
/// At an alias for atomic access of an I2C, UART or SPI, and of the SSI, "a bus
/// interposer" makes a write "downstream read-modify-write sequences" and
/// "extends the access time by two system clock cycles" (section 2.1.2).
// TODO: measure on hardware what an access to the SSI costs besides, which the
// datasheet does not say, and that those of the interposers cost two.
#[cfg(feature = "rp2040")]
pub(crate) fn wait_states(addr: u32, write: bool) -> u32 {
    let apb = match (addr >> 28 == 4, write) {
        (false, _) => 0,
        (true, false) => 2,
        (true, true) => 3,
    };
    // UART0, UART1, SPI0, SPI1, I2C0 and I2C1 follow each other, and XIP_SSI is
    // on the AHB.
    let interposed = matches!(addr, 0x4003_4000..0x4004_C000 | 0x1800_0000..0x1800_4000);
    let alias = addr & 0x3000 != 0;
    if write && alias && interposed { apb + 2 } else { apb }
}

/// The port of the flash, its cache and the registers of both.
#[cfg(feature = "rp2040")]
const XIP: usize = 8;

/// The ports of the RP2040's crossbar, by the number of their events in table 4
/// of its datasheet, of which each has two.
///
/// The address map is that of section 2.2.1, and the banks that of section
/// 2.6.2: SRAM0 to SRAM3 have a word each in turn from 0x20000000, and are
/// whole from 0x21000000. The registers of the XIP block are on the flash's
/// port.
#[cfg(feature = "rp2040")]
pub(crate) fn port(addr: u32) -> Option<usize> {
    const SRAM0: usize = 7;
    Some(match addr >> 24 {
        0x00 => 9,
        0x10..0x20 => XIP,
        0x20 if addr < 0x2004_0000 => SRAM0 - (addr as usize >> 2 & 3),
        0x20 if addr < 0x2004_1000 => 3,
        0x20 => 2,
        0x21 => SRAM0 - (addr as usize >> 16 & 3),
        0x40..0x50 => 0,
        0x50..0x60 => 1,
        _ => return None,
    })
}

/// The wait states more of a read on `port` that follows a write at once: one
/// for the XIP cache as SRAM, whose "consecutive write-read sequences" have
/// one, as "there is no write forwarding buffer" (section 2.6.3.1). An RP2040
/// B1 has it.
///
/// A core that has the bus for itself is not held up by it, which matters to
/// code that runs from the cache and writes to it.
// TODO: nor is that measured.
#[cfg(feature = "rp2040")]
pub(crate) fn read_after_write(port: usize) -> u32 {
    u32::from(port == XIP)
}

/// A register that a model implements. The peripheral's description has to
/// have it, checked, at the same offset.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Modelled {
    pub name: &'static str,
    pub offset: u32,
    /// Its value after reset, which has to agree with the bits the
    /// description defines. None where the model supplies a value the
    /// datasheet leaves undefined.
    pub reset: Option<u32>,
}

/// Check that the description of `peripheral`, at `base` of `chip`, has each
/// of a model's `registers` as the model has it, and checked against the
/// datasheet.
pub(crate) fn check(
    chip: &str,
    peripheral: &Described,
    base: u32,
    registers: &[Modelled],
) -> Result<(), BuildError> {
    let name = &peripheral.name;
    let error = |why: String| Err(BuildError::Config { chip: chip.into(), why });
    if !peripheral.checked {
        return error(format!("{name} has a model, but its description is not checked"));
    }
    for modelled in registers {
        let register = modelled.name;
        let Some(described) = peripheral.registers.iter().find(|other| other.name == register)
        else {
            return error(format!("{name} has no {register}, which its model implements"));
        };
        if !described.checked {
            return error(format!("{name}.{register} has a model, but is not checked"));
        }
        let offset = described.address - base;
        if offset != modelled.offset {
            return error(format!(
                "{name}.{register} is at offset {offset:#x}, but its model has it at {:#x}",
                modelled.offset
            ));
        }
        let reset = described.reset;
        if let Some(value) = modelled.reset
            && (value ^ reset.value) & reset.defined != 0
        {
            return error(format!(
                "{name}.{register} resets to {:#010x}, but its model to {value:#010x}",
                reset.value
            ));
        }
    }
    Ok(())
}

/// The interrupts a block requests, as they change at a clock edge.
///
/// A change at one edge is requested from the next, as the timer's and
/// the UART's are, or from a later one.
#[derive(Clone, Copy, Default)]
pub(crate) struct Requests {
    /// The latest changes, the oldest first: the edge of each, and the
    /// interrupts requested after it.
    changes: [(u64, u32); CHANGES],
    /// The interrupts requested before them.
    before: u32,
}

/// The changes that can be on their way at a time: one an edge, each of which
/// takes at most two edges longer than the next.
const CHANGES: usize = 4;

impl Requests {
    /// The interrupts requested at the edge `cycle`.
    pub(crate) fn at(&self, cycle: u64) -> u32 {
        let past = self.changes.iter().rev().find(|&&(since, _)| since < cycle);
        past.map_or(self.before, |&(_, lines)| lines)
    }

    /// The edge of the next change, if one is after the edge `cycle`.
    pub(crate) fn coming(&self, cycle: u64) -> Option<u64> {
        self.changes.iter().map(|&(since, _)| since).find(|&since| since > cycle)
    }

    /// Request `lines` from the edge after `cycle`, or `passing` edges later if
    /// that raises one.
    ///
    /// How long after its cause a line falls has not been measured.
    //
    // TODO: on an RP2040 B1 NVIC_ISPR has an interrupt of a PIO pending a cycle
    // before the core acts on it. Here the line itself is as late as the
    // handler. The other peripherals' interrupts seem to have that cycle too.
    pub(crate) fn raise_late(&mut self, cycle: u64, lines: u32, passing: u64) {
        let (_, latest) = self.changes[CHANGES - 1];
        let passing = if lines & !latest != 0 { passing } else { 0 };
        self.set(cycle + passing, lines);
    }

    /// Request `lines` from the edge after `cycle`.
    pub(crate) fn set(&mut self, cycle: u64, lines: u32) {
        let (since, latest) = self.changes[CHANGES - 1];
        if lines == latest {
            return;
        }
        // It does not overtake the one before.
        let cycle = cycle.max(since);
        if cycle != since {
            self.before = self.changes[0].1;
            self.changes.rotate_left(1);
        }
        self.changes[CHANGES - 1] = (cycle, lines);
    }
}

/// Why a block of registers refuses an access.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Refused {
    /// The register has no model, or there is none at the offset.
    NoModel,
    /// The peripheral answers with an error of the bus, as on the chip.
    BusError,
    /// The access asks for something of the peripheral that has no model.
    Unmodelled(&'static str),
    /// The component `part` of the board is `what`, which the peripheral cannot
    /// work with. See [`PeripheralFault::Circuit`].
    Circuit { part: ComponentId, what: &'static str },
}

impl From<Unrecognised> for Refused {
    fn from(Unrecognised { component, why }: Unrecognised) -> Refused {
        Refused::Circuit { part: component, what: why.what() }
    }
}

/// The model of a peripheral's registers, as [`Bus`] shows them to it:
/// whole registers of 32 bits, by their offset in the block.
pub(crate) trait Block: Send + 'static {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused>;

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused>;

    /// Take a write of a byte or a halfword to the register at `offset`, whose
    /// lowest bits are `value`. None if the register ignores the width, as all
    /// but a few do, and takes the data repeated across it.
    fn write_narrow(
        &mut self,
        _offset: u32,
        _value: u32,
        _size: Size,
        _cx: &mut BusCx,
    ) -> Option<Result<(), Refused>> {
        None
    }

    /// Whether a write of `data` to the register at `offset` has the password
    /// that it needs. One without is ignored. At an alias for atomic access,
    /// `data` is what is written there.
    fn password_check(&mut self, _offset: u32, _data: u32) -> Result<bool, Refused> {
        Ok(true)
    }

    /// Whether a read at the aliases for atomic access is known to be harmless
    /// on the chip. It then reads the register, as at its own address.
    fn reads_at_aliases(&self) -> bool {
        false
    }

    /// The bits of the register at `offset` that a write of 1 clears (the
    /// type WC), or `!0` if no write changes the others. A write at the alias
    /// for the atomic clear clears those it names, and one at any alias keeps
    /// those it does not.
    fn clears(&self, _offset: u32) -> u32 {
        0
    }

    /// Return to the state after reset. RESETS holds the peripheral in
    /// reset, or the chip is reset.
    fn reset(&mut self);

    /// Return to the state after a reset of the chip, as after `cause`.
    /// Only for a block that records the cause.
    fn chip_reset(&mut self, cause: Reset, cx: &mut BusCx) {
        let _ = (cause, cx);
        self.reset();
    }

    /// Return to the state after reset, as RESETS puts the peripheral into it.
    /// Only for a block that the rest of the chip has to hear of.
    fn reset_alone(&mut self, _cx: &mut BusCx) {
        self.reset();
    }

    /// Whether the registers can be read while RESETS holds the peripheral
    /// in reset. They then read as after reset. Only for a peripheral that
    /// is known to be read so on the chip.
    fn reads_in_reset(&self) -> bool {
        false
    }

    /// Take a write that would change the register at `offset` to `value`
    /// while RESETS holds the peripheral in reset. Returns whether it is known
    /// to do no harm on the chip. If not, it is a fault.
    fn write_in_reset(&mut self, _offset: u32, _value: u32) -> bool {
        false
    }

    /// Do whatever is due at `cx.cycle`. See [`Peripheral::poll`].
    fn poll(&mut self, _cx: &mut BusCx) {}

    /// Whether the chip polls the block after a change of what the peripherals
    /// share. See [`Peripheral::polled_when_shared_changes`].
    fn polled_when_shared_changes(&self) -> bool {
        true
    }

    /// Take the waker that has the chip poll the block. See
    /// [`Peripheral::waker_set`].
    fn waker_set(&mut self, _waker: Waker) {}

    /// The interrupts requested at the clock edge `cycle`. See
    /// [`Peripheral::interrupts`].
    fn interrupts(&self, _cycle: u64) -> u64 {
        0
    }

    /// The core that `cx` has has gone to sleep, or woken with `None`. See
    /// [`Peripheral::sleep`].
    fn sleep(&mut self, _mode: Option<u32>, _cx: &mut BusCx) -> Result<(), Refused> {
        Ok(())
    }
}

/// A peripheral on the bus: a [`Block`] with the rules that all of the chip's
/// registers follow. Sections are the RP2040's. Those of the RP2350 are
/// sections 2.1.3 and 2.1.5.
///
/// Registers "ignore the width of bus read/write accesses" (section
/// 2.1.4). A narrow read picks its bytes out of the register. A narrow
/// write writes the whole register, with the data repeated across it, as
/// "the Cortex-M0+ and DMA on RP2040 will always replicate narrow data
/// across the bus".
///
/// A block that the chip gives 16 kB has itself again at 0x1000, 0x2000 and
/// 0x3000, where a write is an "atomic XOR", "atomic bitmask set" and "atomic
/// bitmask clear" of the register (section 2.1.2). The datasheet does not
/// say what a read there gives. It is 0 on an RP2040 B1, in BUS_PRIORITY. On
/// the RP2350 it is a fault, but for a block that is known to be read there on
/// the chip. The change is made from what a read of the register gives.
///
/// A bit that a write of 1 clears is cleared by the bitmask clear and the XOR
/// that name it, and by no bitmask set, as in the timer's INTR on an RP2040 B1.
/// On the RP2350 the XOR and the set are faults. See [`Block::clears`].
///
/// The RP2350 has all four once more from 0x4000 on, where narrow data is not
/// replicated. That has no model.
///
/// A peripheral that RESETS holds in reset has its registers at their
/// reset values, and they are not "ready to be accessed" (table 202). What
/// an access does then, the datasheet does not say. A read is a fault,
/// unless the block is known to be read so on the chip. A write is a fault
/// too, unless it writes what the register holds already: the boot ROM
/// clears the NMI masks while SYSCFG is still in reset. The block can take
/// others that are known to do no harm.
///
/// An access while the peripheral's clock is gated is a finding or a fault: see
/// [`gates`](crate::clocks::gates).
#[derive(Clone)]
pub(crate) struct Bus<B> {
    pub block: B,
    pub names: Names,
    /// The peripheral's bit in the registers of RESETS, as a mask, if it
    /// has one.
    pub reset: Option<u32>,
    /// The gates of the clocks that its registers need.
    pub gate: Mask,
}

impl<B: Block> Bus<B> {
    /// Refuse an access while the peripheral's clock is gated.
    pub(crate) fn clock_check(&self, cx: &BusCx) -> Result<(), PeripheralFault> {
        match cx.shared::<Shared>().clocks.gates.has(self.gate) {
            true => Ok(()),
            false => {
                Err(PeripheralFault::Unmodelled { what: "an access while its clock is gated" })
            }
        }
    }

    /// Report an access while the peripheral's clock is gated. Returns whether
    /// a read gives the register then, as [`Layout::without_clock`](crate::clocks::gates::Layout::without_clock) has it, or
    /// None if the clock runs. An access of which that is not known is refused.
    fn without_clock(&self, cx: &mut BusCx) -> Result<Option<bool>, PeripheralFault> {
        let refused = self.clock_check(cx);
        let layout = cx.shared::<Shared>().clocks.gates.layout;
        let Some((by, reads)) = refused.is_err().then(|| layout.without_clock(self.gate)).flatten()
        else {
            return refused.map(|()| None);
        };
        cx.report(Finding::clock_stopped(cx.time(), by));
        Ok(Some(reads))
    }

    /// Whether RESETS holds the peripheral in reset, which resets the
    /// block.
    pub(crate) fn in_reset(&mut self, cx: &BusCx) -> bool {
        let held = self.reset.is_some_and(|bit| cx.shared::<Shared>().held & bit != 0);
        if held {
            self.block.reset();
        }
        held
    }

    fn fault(&self, address: u32, refused: Refused) -> PeripheralFault {
        match refused {
            Refused::NoModel => self.names.no_model(address),
            Refused::BusError => PeripheralFault::BadDataAddress { addr: address },
            Refused::Unmodelled(what) => PeripheralFault::Unmodelled { what },
            Refused::Circuit { part, what } => PeripheralFault::Circuit { part, what },
        }
    }
}

impl<B: Block> MemoryMapped for Bus<B> {
    fn read(&mut self, address: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let value = self.register_read(address, size, cx);
        // It is complete, so a counter that it read did not have it yet.
        cx.shared::<Shared>().accesses.count(address);
        value
    }

    fn write(
        &mut self,
        address: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        cx.shared::<Shared>().accesses.count(address);
        self.register_write(address, size, value, cx)
    }
}

impl<B: Block> Bus<B> {
    fn register_read(
        &mut self,
        address: u32,
        size: Size,
        cx: &mut BusCx,
    ) -> Result<u32, PeripheralFault> {
        if let Some(false) = self.without_clock(cx)? {
            return Ok(0);
        }
        if self.in_reset(cx) && !self.block.reads_in_reset() {
            let what = "a read while RESETS holds it in reset";
            return Err(PeripheralFault::Unmodelled { what });
        }
        let offset = (address - self.names.base) & !3;
        if offset >= 4 * BLOCK {
            return Err(PeripheralFault::Unmodelled { what: UNREPLICATED });
        }
        if offset >= BLOCK && !self.block.reads_at_aliases() {
            return match cx.shared::<Shared>().accesses_measured {
                true => Ok(0),
                false => Err(PeripheralFault::Unmodelled {
                    what: "a read at an alias for atomic access",
                }),
            };
        }
        let register =
            self.block.read(offset % BLOCK, cx).map_err(|refused| self.fault(address, refused))?;
        let lanes = register >> (8 * (address & 3));
        Ok(match size {
            Size::Byte => lanes & 0xFF,
            Size::Half => lanes & 0xFFFF,
            Size::Word => lanes,
        })
    }

    fn register_write(
        &mut self,
        address: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let replicated = match size {
            Size::Byte => (value & 0xFF) * 0x0101_0101,
            Size::Half => (value & 0xFFFF) * 0x0001_0001,
            Size::Word => value,
        };
        let offset = (address - self.names.base) & !3;
        if offset >= 4 * BLOCK {
            return Err(PeripheralFault::Unmodelled { what: UNREPLICATED });
        }
        if self.without_clock(cx)?.is_some() {
            return Ok(());
        }
        let (alias, offset) = (offset / BLOCK, offset % BLOCK);
        let in_reset = self.in_reset(cx);
        if !self
            .block
            .password_check(offset, replicated)
            .map_err(|refused| self.fault(address, refused))?
        {
            return Ok(());
        }
        let held = |bus: &mut Self, cx: &mut BusCx| {
            bus.block.read(offset, cx).map_err(|refused| bus.fault(address, refused))
        };
        let clears = self.block.clears(offset);
        let new = match alias {
            0 => replicated,
            1 | 2 if replicated & clears != 0 && !cx.shared::<Shared>().accesses_measured => {
                return Err(PeripheralFault::Unmodelled {
                    what: "an atomic XOR or set of a bit that a write of 1 clears",
                });
            }
            2 if clears == !0 => 0,
            _ if clears == !0 => replicated,
            1 => held(self, cx)? & !clears ^ replicated,
            2 => (held(self, cx)? | replicated) & !clears,
            _ => held(self, cx)? & !clears & !replicated | replicated & clears,
        };
        if in_reset {
            // A flag that is clear in reset stays so, whatever is written.
            let unchanged = (held(self, cx)? ^ new) & !clears == 0;
            self.block.reset();
            return match unchanged || self.block.write_in_reset(offset, new) {
                true => Ok(()),
                false => Err(PeripheralFault::Unmodelled {
                    what: "a write that changes a register while RESETS holds it in reset",
                }),
            };
        }
        let narrow = match alias == 0 && size != Size::Word {
            true => self.block.write_narrow(offset, value, size, cx),
            false => None,
        };
        let written = narrow.unwrap_or_else(|| self.block.write(offset, new, cx));
        written.map_err(|refused| self.fault(address, refused))
    }
}

impl<B: Block> Peripheral for Bus<B> {
    fn poll(&mut self, cx: &mut BusCx) {
        if !self.in_reset(cx) {
            self.block.poll(cx);
        }
    }

    fn polled_when_shared_changes(&self) -> bool {
        self.block.polled_when_shared_changes()
    }

    fn interrupts(&self, cycle: u64) -> u64 {
        self.block.interrupts(cycle)
    }

    fn waker_set(&mut self, waker: Waker) {
        self.block.waker_set(waker);
    }

    /// One whose clock runs again looks at what it has to do: see
    /// [`crate::clocks::gates::CLOCK_RUNS`].
    fn signal(&mut self, _: Signal, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.poll(cx);
        Ok(())
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.block.sleep(mode, cx).map_err(|refused| self.fault(self.names.base, refused))
    }

    fn reset(&mut self, cause: Reset, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.block.chip_reset(cause, cx);
        Ok(())
    }

    /// RESETS puts it into reset.
    fn reset_alone(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.block.reset_alone(cx);
        Ok(())
    }
}

/// So that a block with a function that runs alongside it can be an
/// [`Async`](microsim_core::peripheral::task::Async) peripheral.
impl<B: Block> Registers for Bus<B> {
    fn interrupts(&self, cycle: u64) -> u64 {
        self.block.interrupts(cycle)
    }

    /// RESETS puts it into reset.
    fn reset_alone(&mut self, initial: &Self, _: &mut BusCx) -> Result<(), PeripheralFault>
    where
        Self: Clone,
    {
        self.clone_from(initial);
        Ok(())
    }

    /// IO_BANK0 gets one, and has nothing to do but look at the pins again, as
    /// after a write: see [`crate::pads_bank0::INPUTS_CHANGED`]. So do those
    /// whose clock runs again: see [`crate::clocks::gates::CLOCK_RUNS`].
    fn signal(&mut self, _: Signal, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}

/// A peripheral without a model: touching it stops the run, naming the
/// register.
pub(crate) struct Unmodelled(pub Names);

impl MemoryMapped for Unmodelled {
    fn read(&mut self, address: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Err(self.0.no_model(address))
    }

    fn write(
        &mut self,
        address: u32,
        _: Size,
        _: u32,
        _: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        Err(self.0.no_model(address))
    }
}

impl Peripheral for Unmodelled {
    fn poll(&mut self, _: &mut BusCx) {}

    /// It has no state to reset.
    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}

#[cfg(all(test, feature = "rp2040"))]
mod tests {
    use microsim_arm::Config;
    use microsim_arm::mcu::{Builder, Describe, Standalone};
    use microsim_asm::thumb_asm;
    use microsim_core::{Component, ComponentFault, Fault, sim};
    use microsim_desc::PadDrivers;

    use super::*;
    use crate::clocks::{Start, Tree, outputs, variant};
    use crate::pad::Characteristics;
    use crate::resets::{self, Resets};
    use crate::tests::{chip_running, code};
    use crate::{Common, Outputs};

    const BASE: u32 = 0x4000_0000;
    const RESETS: u32 = 0x4000_C000;

    /// A register with [`FLAGS`], which a write of 1 clears, beside plain bits.
    const MIXED: u32 = 0x10;
    /// A write sets the flags it names.
    const RAISE: u32 = 0x14;
    const FLAGS: u32 = 0xFF00;

    /// Two registers that hold what was last written to them, and `MIXED` and
    /// `RAISE`.
    #[derive(Default)]
    struct Plain {
        registers: [u32; 2],
        mixed: u32,
    }

    impl Block for Plain {
        fn read(&mut self, offset: u32, _: &mut BusCx) -> Result<u32, Refused> {
            if offset == MIXED {
                return Ok(self.mixed);
            }
            self.registers.get((offset / 4) as usize).copied().ok_or(Refused::NoModel)
        }

        fn write(&mut self, offset: u32, value: u32, _: &mut BusCx) -> Result<(), Refused> {
            match offset {
                MIXED => self.mixed = self.mixed & FLAGS & !value | value & !FLAGS,
                RAISE => self.mixed |= value & FLAGS,
                _ => {
                    let register = self.registers.get_mut((offset / 4) as usize);
                    *register.ok_or(Refused::NoModel)? = value;
                }
            }
            Ok(())
        }

        fn clears(&self, offset: u32) -> u32 {
            if offset == MIXED { FLAGS } else { 0 }
        }

        fn reset(&mut self) {
            *self = Plain::default();
        }
    }

    fn names(base: u32) -> Names {
        Names { base, registers: vec![(4, 4, "SECOND".into())] }
    }

    /// A chip with the two registers at `BASE`, with aliases, on bit 0 of
    /// RESETS, which holds them in reset if `held`.
    fn chip(held: bool) -> Standalone {
        Standalone::new(Sample { held }).unwrap()
    }

    struct Sample {
        held: bool,
    }

    impl Describe for Sample {
        fn describe(
            self: Box<Self>,
            sim: &mut sim::Builder,
            _: Wiring,
        ) -> Result<Builder, BuildError> {
            let mut builder = Builder::new("SAMPLE", Config::cortex_m0plus(), 1_000_000);
            builder.memory("ram", 0, 0x100, true, 0);
            let plain =
                Bus { block: Plain::default(), names: names(BASE), reset: Some(1), gate: 0 };
            builder.peripheral("PLAIN", BASE, BASE + 4 * BLOCK - 1, plain);
            let resets =
                Bus { block: Resets::default(), names: names(RESETS), reset: None, gate: 0 };
            builder.peripheral("RESETS", RESETS, RESETS + 4 * BLOCK - 1, resets);
            let nets = crate::pad::QSPI.map(|name| sim.net_add(name));
            let gpios = crate::rp2040::GPIOS.map(|name| sim.net_add(name));
            let pio = [0, 1].map(|block| crate::pio::Outputs::new(sim, block));
            let pwm = crate::pwm::Outputs::new(sim);
            let spi =
                [0, 1].map(|index| crate::spi::Outputs::new(sim, index, crate::spi::TX_DRIVEN));
            let i2c = [0, 1].map(|index| crate::i2c::Outputs::new(sim, index));
            let uart = [0, 1].map(|index| crate::uart::Outputs::new(sim, index));
            let clocks = outputs::wires(sim);
            let outputs = Outputs { xip: nets, uart, pio, pwm, spi, i2c, clocks };
            let [input, output, ground] = [nets[0]; 3];
            let crystal = Pins { input, output, ground };
            let pins = Characteristics {
                thresholds: Vec::new(),
                low_thresholds: Vec::new(),
                xin_thresholds: Vec::new(),
                pad_drivers: PadDrivers::default(),
            };
            let debug = [crate::pad::input_add(sim, nets[0], &[]); 2];
            let start = Start { rosc_hz: 6_500_000, lposc_hz: None, sys_ctrl: 0 };
            let common = Common {
                resets: &resets::RP2040,
                clocks: Tree::new(&variant::RP2040, start),
                crystal: (crystal, crate::pad::input_add(sim, input, &pins.xin_thresholds)),
                voltage_select: crate::voltage_select::Settings::new(sim, Some(debug)),
                timers: crate::timer::RP2040.counters(crate::rp2040::device()),
                run: nets[0],
            };
            let mut shared = Shared::rp2040(sim, (nets, gpios), &pins, outputs, common);
            shared.held = u32::from(self.held);
            builder.shared(shared);
            Ok(builder)
        }
    }

    /// The fault `fault` of the block PLAIN in U1, the sample chip.
    fn in_plain(fault: PeripheralFault) -> Fault {
        let component = Component { reference: "U1".into(), value: Some("SAMPLE".into()) };
        let fault = ComponentFault::Peripheral { peripheral: "PLAIN".into(), fault };
        Fault::Component { component, fault }
    }

    fn unmodelled(what: &'static str) -> Fault {
        in_plain(PeripheralFault::Unmodelled { what })
    }

    /// A narrow read picks its bytes out of the whole register.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f section 2.1.4, in the comments of
    /// its example: "IO registers treat this as a 32 bit read", and the
    /// processor picks out the byte lanes "based on transfer size and address
    /// LSBs". The example reads 0xdeadbeef back as the bytes ef, be, ad, de.
    #[test]
    fn a_narrow_read_picks_its_bytes_out_of_the_register() {
        let mut chip = chip(false);
        chip.write(BASE + 4, Size::Word, 0xDEAD_BEEF).unwrap();
        let bytes = [0, 1, 2, 3].map(|byte| chip.read(BASE + 4 + byte, Size::Byte).unwrap());
        assert_eq!(bytes, [0xEF, 0xBE, 0xAD, 0xDE]);
        assert_eq!(chip.read(BASE + 4, Size::Half), Ok(0xBEEF));
        assert_eq!(chip.read(BASE + 6, Size::Half), Ok(0xDEAD));
        assert_eq!(chip.read(BASE, Size::Word), Ok(0));
    }

    /// A narrow write writes the whole register, with its data repeated across
    /// the 32 bits.
    ///
    /// Section 2.1.4: "any write to an address where the 30 address MSBs match
    /// the register address will affect the contents of the entire register",
    /// and the core "will always replicate narrow data across the bus". Its
    /// example writes the byte 0xa5 and reads 0xa5a5a5a5 back.
    #[test]
    fn a_narrow_write_writes_the_whole_register_with_its_data_repeated() {
        let mut chip = chip(false);
        chip.write(BASE + 4, Size::Word, 0xDEAD_BEEF).unwrap();
        chip.write(BASE + 5, Size::Byte, 0xA5).unwrap();
        assert_eq!(chip.read(BASE + 4, Size::Word), Ok(0xA5A5_A5A5));
        chip.write(BASE + 6, Size::Half, 0x1234).unwrap();
        assert_eq!(chip.read(BASE + 4, Size::Word), Ok(0x1234_1234));
        assert_eq!(chip.read(BASE, Size::Word), Ok(0));
    }

    /// A write at an alias for atomic access XORs, sets or clears only the bits
    /// it names.
    ///
    /// Section 2.1.2: "Addr + 0x1000 : atomic XOR on write", "Addr + 0x2000 :
    /// atomic bitmask set on write" and "Addr + 0x3000 : atomic bitmask clear
    /// on write".
    #[test]
    fn a_write_at_an_alias_changes_only_the_bits_it_names() {
        let mut chip = chip(false);
        chip.write(BASE + 4, Size::Word, 0x0000_FF00).unwrap();
        chip.write(BASE + 0x1004, Size::Word, 0x0000_0FF0).unwrap();
        assert_eq!(chip.read(BASE + 4, Size::Word), Ok(0x0000_F0F0));
        chip.write(BASE + 0x2004, Size::Word, 0x8000_0001).unwrap();
        assert_eq!(chip.read(BASE + 4, Size::Word), Ok(0x8000_F0F1));
        chip.write(BASE + 0x3004, Size::Word, 0x0000_F001).unwrap();
        assert_eq!(chip.read(BASE + 4, Size::Word), Ok(0x8000_00F0));
        assert_eq!(chip.read(BASE, Size::Word), Ok(0));
    }

    /// The atomic clear clears the flags it names of those that a write of 1
    /// clears, and keeps the others.
    ///
    /// Section 2.1.2: the aliases allow "individual fields of a control
    /// register to be modified". The datasheet's USB example clears its flags
    /// so (section 4.1.3).
    #[test]
    fn an_atomic_clear_clears_the_flags_it_names_and_keeps_the_others() {
        let mut chip = chip(false);
        chip.write(BASE + MIXED, Size::Word, 0x0F).unwrap();
        chip.write(BASE + RAISE, Size::Word, 0x0700).unwrap();
        chip.write(BASE + 0x3000 + MIXED, Size::Word, 0x0201).unwrap();
        assert_eq!(chip.read(BASE + MIXED, Size::Word), Ok(0x050E));
    }

    /// A write at any alias keeps the flags that it does not name.
    ///
    /// Section 2.1.2, as above.
    #[test]
    fn a_write_at_an_alias_keeps_the_flags_it_does_not_name() {
        let mut chip = chip(false);
        chip.write(BASE + RAISE, Size::Word, 0x0700).unwrap();
        chip.write(BASE + 0x2000 + MIXED, Size::Word, 0x0F).unwrap();
        assert_eq!(chip.read(BASE + MIXED, Size::Word), Ok(0x070F));
        chip.write(BASE + 0x1000 + MIXED, Size::Word, 0x3C).unwrap();
        assert_eq!(chip.read(BASE + MIXED, Size::Word), Ok(0x0733));
        chip.write(BASE + 0x3000 + MIXED, Size::Word, 0x03).unwrap();
        assert_eq!(chip.read(BASE + MIXED, Size::Word), Ok(0x0730));
    }

    /// An atomic XOR clears the flags it names of those that a write of 1
    /// clears, and an atomic set clears none. The datasheet does not say so: an
    /// RP2040 B1 did with two flags of the timer's INTR.
    #[test]
    fn an_atomic_xor_clears_a_flag_that_a_1_clears_and_a_set_does_not() {
        for (alias, left) in [(0x1000, 0x0201), (0x2000, 0x0301)] {
            let mut chip = chip(false);
            chip.write(BASE + RAISE, Size::Word, 0x0300).unwrap();
            chip.write(BASE + alias + MIXED, Size::Word, 0x0101).unwrap();
            assert_eq!(chip.read(BASE + MIXED, Size::Word), Ok(left), "{alias:#x}");
        }
    }

    /// Clearing flags of a peripheral that is held in reset is harmless: they
    /// are clear, whether the write is taken or ignored.
    #[test]
    fn clearing_flags_in_reset_is_harmless() {
        let mut chip = chip(true);
        assert_eq!(chip.write(BASE + MIXED, Size::Word, FLAGS), Ok(()));
        assert_eq!(chip.write(BASE + 0x3000 + MIXED, Size::Word, FLAGS), Ok(()));
        chip.write(RESETS + 0x3000, Size::Word, 1).unwrap();
        assert_eq!(chip.read(BASE + MIXED, Size::Word), Ok(0));
    }

    /// A read at an alias for atomic access gives 0.
    ///
    /// Section 2.1.2 gives the aliases for writes only, and does not say what a
    /// read returns. On an RP2040 B1 it was 0 at all three of BUS_PRIORITY,
    /// which had 0x1010 in it.
    #[test]
    fn a_read_at_an_alias_gives_0() {
        let mut chip = chip(false);
        chip.write(BASE + 4, Size::Word, 0x1010).unwrap();
        for alias in [0x1000, 0x2000, 0x3000] {
            assert_eq!(chip.read(BASE + alias + 4, Size::Word), Ok(0));
        }
    }

    /// A register the block refuses faults with its name, at an alias too.
    #[test]
    fn a_register_without_a_model_is_named() {
        let fault = |offset: u32, register: Option<&str>| PeripheralFault::NoModel {
            register: register.map(str::to_owned),
            offset,
        };
        let named = |offset, register| in_plain(fault(offset, register));
        let mut chip = chip(false);
        assert_eq!(chip.read(BASE + 8, Size::Word), Err(named(8, None)));
        assert_eq!(chip.write(BASE + 0x3008, Size::Word, 0), Err(named(0x3008, None)));
        assert_eq!(names(BASE).no_model(BASE + 0x2004), fault(0x2004, Some("SECOND")));
    }

    /// A peripheral held in reset faults on a read and on a write that changes
    /// a register.
    ///
    /// Table 202: a bit of RESET_DONE "indicates that the peripheral's
    /// registers are ready to be accessed". Before that, the datasheet does not
    /// say what an access does.
    #[test]
    fn a_peripheral_held_in_reset_refuses_a_read_and_a_write_that_changes_it() {
        let mut chip = chip(true);
        assert_eq!(
            chip.read(BASE, Size::Word),
            Err(unmodelled("a read while RESETS holds it in reset"))
        );
        assert_eq!(
            chip.write(BASE, Size::Word, 1),
            Err(unmodelled("a write that changes a register while RESETS holds it in reset"))
        );
        assert_eq!(
            chip.write(BASE + 0x2000, Size::Word, 1),
            Err(unmodelled("a write that changes a register while RESETS holds it in reset"))
        );
    }

    /// A write of what a register holds in reset is taken while its peripheral
    /// is held in reset.
    ///
    /// The boot ROM writes the reset value to registers of a peripheral that is
    /// still held in reset. Whether such a write is taken or ignored, the
    /// register holds the same afterwards.
    #[test]
    fn a_write_of_what_a_register_holds_in_reset_is_harmless() {
        let mut chip = chip(true);
        assert_eq!(chip.write(BASE, Size::Word, 0), Ok(()));
        assert_eq!(chip.write(BASE + 0x3000, Size::Word, 0xFFFF_FFFF), Ok(()));
        chip.write(RESETS + 0x3000, Size::Word, 1).unwrap();
        assert_eq!(chip.read(BASE, Size::Word), Ok(0));
    }

    /// A peripheral put into reset and released again comes back with its reset
    /// values.
    ///
    /// Table 202: RESET is "Reset control. If a bit is set it means the
    /// peripheral is in reset".
    #[test]
    fn a_peripheral_put_into_reset_comes_back_with_its_reset_values() {
        let mut chip = chip(false);
        chip.write(BASE + 4, Size::Word, 0x1234_5678).unwrap();
        chip.write(RESETS + 0x2000, Size::Word, 1).unwrap();
        chip.write(RESETS + 0x3000, Size::Word, 1).unwrap();
        assert_eq!(chip.read(BASE + 4, Size::Word), Ok(0));
    }

    /// A load from the APB takes 4 cycles, a store there 5 and one at an alias
    /// behind a bus interposer 7, where the SRAM's take 2.
    ///
    /// Section 2.1.3: "APB bus accesses take two cycles minimum", "the bridge
    /// adds an additional cycle to read accesses" and "two additional cycles to
    /// write accesses". Section 2.1.2: the interposer "extends the access time
    /// by two system clock cycles". A loop with a store to an alias of RESETS
    /// and a load from it takes 14 cycles on an RP2040 B1, as here. The cycles
    /// of the interposer are not measured.
    #[test]
    fn a_load_or_store_on_the_apb_waits_for_its_bridge() {
        let mut chip = chip_running(&code(thumb_asm!(
            "
                str r0, [r1]
                ldr r0, [r2]
                str r0, [r3]
                ldr r0, [r4]
                str r0, [r4]
                b .
            "
        )));
        // The alias of RESETS' RESET that clears, its RESET_DONE and the alias
        // of UART0's UARTIBRD that sets.
        chip.write(RESETS + 0x3000, Size::Word, 1 << 22).unwrap();
        (chip.cpu.r[1], chip.cpu.r[2]) = (RESETS + 0x3000, RESETS + 8);
        (chip.cpu.r[3], chip.cpu.r[4]) = (0x4003_6024, 0x2000_0000);
        let cycles = [(); 5].map(|()| {
            let before = chip.cycles();
            chip.step().unwrap();
            chip.cycles() - before
        });
        assert_eq!(cycles, [5, 4, 7, 2, 2]);
    }
}
