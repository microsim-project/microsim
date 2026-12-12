//! ATmega328P: memory map, interrupts and the top-level machine.
//!
//! Modelled peripherals: the three I/O ports, Timer/Counter0, USART0, the
//! general purpose I/O registers, and the system registers for sleep, MCU
//! control and the clock prescaler. An access to any other I/O register is
//! a fault that names the register: a register without a model that acted
//! as plain memory could make broken firmware look like it works.
//!
//! The chip is a device in a [`Sim`], run by [`microsim_core::chip`] like
//! every other chip. Peripherals read the nets and change their own
//! registers; what they want changed outside the chip (pin drivers) they
//! ask for as effects, which the simulation applies after they have run.

use std::collections::BTreeMap;

use super::cpu::{Config, Cpu, flag};
use super::gpio::{Port, Takeover};
use super::gpior::Gpior;
use super::registers;
use super::system::System;
use super::timer0::Timer0;
use super::usart;
use super::{Bus, Cycles, Fault};
use microsim_core::chip::{self, Chip, Core, CoreBus, Io, IoAccess, Machine, Step};
use microsim_core::peripheral::{AddressMap, Peripherals, Size};
use microsim_core::sim::Sim;
use microsim_loader::{LoadError, Segment};

pub use microsim_core::sim::Stop;

/// An ATmega328P: a device in a [`Sim`].
pub type Mcu = Machine<Cpu>;

/// A simulation with a single ATmega328P in it.
pub type Standalone = chip::Standalone<Cpu>;

/// Flash size in 16-bit words (32 KiB).
pub const FLASH_WORDS: usize = 0x4000;
/// First address of SRAM. Everything below is registers and I/O.
pub const RAM_START: u16 = 0x0100;
/// Last address of SRAM.
pub const RAM_END: u16 = 0x08FF;

/// Extra cycles between an interrupt and its handler when it wakes the CPU.
const WAKE_UP_CYCLES: u64 = 4;

/// Flash and SRAM.
pub struct Memory {
    flash: Vec<u16>,
    /// Data memory by address. Below SRAM it is unused: the CPU registers
    /// are the core's, and the I/O registers belong to the peripherals.
    data: Vec<u8>,
    /// Unmodelled I/O registers as plain memory, by data-space address
    /// from 0x20, for comparing against simulators that model them that
    /// way. `None`, the default, makes them faults.
    plain_io: Option<Vec<u8>>,
}

impl Memory {
    fn new() -> Self {
        Memory {
            // Erased flash reads as all ones.
            flash: vec![0xFFFF; FLASH_WORDS],
            data: vec![0; usize::from(RAM_END) + 1],
            plain_io: None,
        }
    }

    /// Let I/O registers without a model, reserved ones included, act as
    /// plain memory instead of faulting. Only for comparing against a
    /// simulator that does the same: firmware that relies on this would
    /// work here and not on the chip.
    pub fn unmodelled_io_as_memory(&mut self) {
        self.plain_io = Some(vec![0; usize::from(RAM_START - 0x20)]);
    }

    /// Write bytes into flash at a byte address.
    pub fn load_flash(&mut self, addr: u32, bytes: &[u8]) -> Result<(), LoadError> {
        let end = addr as usize + bytes.len();
        if end > FLASH_WORDS * 2 {
            return Err(LoadError::OutOfRange { addr, len: bytes.len() });
        }
        for (i, &byte) in bytes.iter().enumerate() {
            let byte_addr = addr as usize + i;
            let mut word = self.flash[byte_addr / 2].to_le_bytes();
            word[byte_addr % 2] = byte;
            self.flash[byte_addr / 2] = u16::from_le_bytes(word);
        }
        Ok(())
    }

    /// Read SRAM without side effects, for tests and debuggers.
    pub fn peek(&self, addr: u16) -> Option<u8> {
        (addr >= RAM_START).then(|| self.data.get(usize::from(addr)).copied()).flatten()
    }

    /// Read one word of flash.
    pub fn flash_word(&self, word_addr: u32) -> Option<u16> {
        self.flash.get(word_addr as usize).copied()
    }

    fn check(addr: u16) -> Result<usize, Fault> {
        if addr <= RAM_END {
            Ok(usize::from(addr))
        } else {
            Err(Fault::BadDataAddress { addr: u32::from(addr) })
        }
    }

    /// The SRAM bytes an access of `size` at `addr` covers, if all of them
    /// are SRAM.
    fn sram(&self, addr: u32, size: Size) -> Option<std::ops::Range<usize>> {
        let start = usize::try_from(addr).ok()?;
        let end = start.checked_add(size.bytes() as usize)?;
        (start >= usize::from(RAM_START) && end <= self.data.len()).then_some(start..end)
    }
}

impl chip::Memory for Memory {
    /// Program memory only: data memory starts out cleared.
    fn load(&mut self, segments: &[Segment]) -> Result<(), LoadError> {
        for segment in segments {
            self.load_flash(segment.addr, &segment.data)?;
        }
        Ok(())
    }

    /// SRAM, little-endian for accesses wider than a byte.
    fn debug_read(&self, addr: u32, size: Size) -> Option<u32> {
        let bytes = &self.data[self.sram(addr, size)?];
        Some(bytes.iter().rev().fold(0, |value, &byte| value << 8 | u32::from(byte)))
    }

    fn debug_write(&mut self, addr: u32, size: Size, value: u32) -> Option<Result<(), Fault>> {
        let range = self.sram(addr, size)?;
        for (i, byte) in self.data[range].iter_mut().enumerate() {
            *byte = (value >> (8 * i)) as u8;
        }
        Some(Ok(()))
    }

    /// An I/O register that no peripheral has: plain memory if unmodelled
    /// registers act as such, otherwise a fault that names the register.
    fn unclaimed(&mut self, access: IoAccess) -> Result<u32, Fault> {
        let addr = u16::try_from(access.addr())
            .ok()
            .filter(|&addr| (0x20..RAM_START).contains(&addr))
            .ok_or(Fault::BadDataAddress { addr: access.addr() })?;
        let Some(plain) = &mut self.plain_io else {
            return Err(Fault::Unmodelled {
                what: registers::name(addr).unwrap_or("a reserved I/O register"),
            });
        };
        let byte = &mut plain[usize::from(addr - 0x20)];
        match access {
            IoAccess::Read(..) => return Ok(u32::from(*byte)),
            IoAccess::Write(_, _, value) => *byte = value as u8,
            IoAccess::WriteBit(_, bit, value) => {
                *byte = if value { *byte | 1 << bit } else { *byte & !(1 << bit) };
            }
        }
        Ok(0)
    }
}

/// The pins of port D that USART0 takes over.
pub(crate) const RXD_BIT: u8 = 0;
pub(crate) const TXD_BIT: u8 = 1;

/// What the CPU core sees of the chip while it executes: SRAM directly, and
/// every access to an I/O register in the simulation as it is at that
/// cycle.
impl Bus for CoreBus<'_, Memory> {
    fn fetch(&mut self, word_addr: u32) -> Result<u16, Fault> {
        self.mem.flash_word(word_addr).ok_or(Fault::BadProgramAddress { word_addr })
    }

    fn read(&mut self, addr: u16, cycle: Cycles) -> Result<u8, Fault> {
        if addr >= RAM_START {
            return Memory::check(addr).map(|index| self.mem.data[index]);
        }
        let cycle = self.instruction_start() + u64::from(cycle);
        self.io(cycle, IoAccess::Read(u32::from(addr), Size::Byte)).map(|value| value as u8)
    }

    fn write(&mut self, addr: u16, value: u8, cycle: Cycles) -> Result<(), Fault> {
        if addr >= RAM_START {
            return Memory::check(addr).map(|index| self.mem.data[index] = value);
        }
        // The write takes effect at the edge that ends its cycle. Events at
        // that same edge still see the old value.
        let edge = self.instruction_start() + u64::from(cycle) + 1;
        self.io(edge, IoAccess::Write(u32::from(addr), Size::Byte, u32::from(value))).map(|_| ())
    }

    fn write_bit(&mut self, addr: u16, bit: u8, value: bool, cycle: Cycles) -> Result<(), Fault> {
        let edge = self.instruction_start() + u64::from(cycle) + 1;
        self.io(edge, IoAccess::WriteBit(u32::from(addr), bit, value)).map(|_| ())
    }

    fn sleep(&mut self) -> Result<bool, Fault> {
        let peripherals = &self.chip.io.peripherals;
        let system = peripherals.find("SYSTEM").expect("the chip has its system registers");
        peripherals.typed::<System>(system).sleep()
    }
}

impl Core for Cpu {
    type Memory = Memory;
    /// The frequency of the clock source.
    type Config = u64;

    /// A chip with a clock source of `source_hz`, and one net per port
    /// pin, named like `PB5`. Port C has no PC7 (DS40002061B section 1.1.4).
    ///
    /// The clock prescaler starts at a division by 1, as it does when the
    /// CKDIV8 fuse is not programmed.
    fn build(sim: &mut Sim, source_hz: u64) -> Mcu {
        let nets = sim.nets_mut();
        let mut ports = [
            Port::new(nets, 'B', 0x23, 0xFF),
            Port::new(nets, 'C', 0x26, 0x7F), // PC6 is the reset pin; there is no PC7
            Port::new(nets, 'D', 0x29, 0xFF),
        ];
        let mut names = BTreeMap::new();
        for (letter, port) in ['B', 'C', 'D'].into_iter().zip(&ports) {
            for bit in (0..8).filter(|&bit| port.has_pin(bit)) {
                names.insert(format!("P{letter}{bit}"), port.net(bit));
            }
        }
        // The USART takes PD1 and PD0 over through nets of the chip's own.
        let (txd_net, rxen_net) = (nets.add("USART0_TXD"), nets.add("USART0_RXEN"));
        let (txd, rxen) = (nets.add_driver(txd_net), nets.add_driver(rxen_net));
        ports[2].take_over(TXD_BIT, Takeover::Output(txd_net));
        ports[2].take_over(RXD_BIT, Takeover::Input(rxen_net));
        let rxd = ports[2].net(RXD_BIT);

        let mut peripherals = Peripherals::new();
        let mut map = AddressMap::new();
        let mut claim = |ranges: &[(u16, u16)], id| {
            for &(first, last) in ranges {
                map.claim(u32::from(first), u32::from(last), id);
            }
        };
        for (name, port) in ["PORTB", "PORTC", "PORTD"].into_iter().zip(ports) {
            let range = port.range();
            let id = peripherals.push(name, port);
            claim(&[range], id);
        }
        let timer0 = peripherals.push("TC0", Timer0::new());
        claim(&Timer0::RANGES, timer0);
        let usart = peripherals.push("USART0", usart::usart0(txd, rxen, rxd));
        claim(&usart::RANGES, usart);
        let system = peripherals.push("SYSTEM", System::new(source_hz));
        claim(&System::RANGES, system);
        let gpior = peripherals.push("GPIOR", Gpior::default());
        claim(&Gpior::RANGES, gpior);

        let chip = Chip::new(Io::new(peripherals, map), source_hz);
        let config = Config { pc_mask: FLASH_WORDS as u32 - 1, sp_reset: RAM_END };
        Machine::new(Cpu::new(config), Memory::new(), chip, names)
    }

    fn now(&self) -> u64 {
        self.cycles
    }

    fn reset(&mut self, _: &mut Memory) {
        Cpu::reset(self);
    }

    fn advance(&mut self, lines: u32, bus: &mut CoreBus<'_, Memory>) -> Result<Step, Fault> {
        if lines != 0 && self.can_interrupt() {
            let vector = lines.trailing_zeros();
            if self.sleeping {
                self.cycles += WAKE_UP_CYCLES;
            }
            bus.start_instruction(self.cycles);
            self.cycles += u64::from(self.interrupt(bus, vector * 2)?);
            // The CPU has entered the handler.
            bus.acknowledge(self.cycles, vector);
            return Ok(Step::Running);
        }

        if self.sleeping {
            return Ok(Step::Idle(1));
        }

        let (pc, sp, start) = (self.pc, self.sp, self.cycles);
        bus.start_instruction(start);
        self.cycles += u64::from(self.step(bus)?);

        // An instruction that jumps to itself changes nothing, so its
        // repetitions can be skipped, as long as the skipping stops at a
        // point where the instruction would have ended anyway.
        if self.pc == pc && self.sp == sp && !self.sleeping {
            return Ok(Step::Idle(self.cycles - start));
        }
        Ok(Step::Running)
    }

    fn has_work(&mut self, lines: u32) -> bool {
        lines != 0 && self.flag(flag::I)
    }

    fn skip_until(&mut self, cycle: u64) {
        self.cycles = cycle;
    }
}
