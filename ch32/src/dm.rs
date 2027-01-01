//! The debug module, DM, and the single wire that a debugger reaches it over,
//! SWIO on PD1.
//!
//! QingKeV2 Debug Manual V1.0. Firmware reaches two of its registers, data0 and
//! data1, as two words of memory: QingKeV2_Processor_Manual V1.3 chapter 6.
//! They only store what either side writes, and ch32fun prints through them:
//! the firmware writes up to seven characters and sets a flag, which the
//! debugger clears once it has them. See [`swio`] for the wire.
//!
//! No document says what data0 and data1 do before a debugger sets DMACTIVE.
//! Here they store then too: by its documentation, ch32fun's first print
//! without a debugger waits until a timeout, which it only does if its flag
//! stays.
//!
//! A system reset leaves the module alone. The Debug Manual's NDMRESET resets
//! "the entire system other than the debug module", and its tables 3-17 and
//! 3-18 go on over the wire during that reset.
//!
//! Not modelled, and a fault: what needs the core's debug mode, which is to
//! halt, resume and reset it, abstract commands and the program buffer, and the
//! module's registers other than dmcontrol before DMACTIVE is set.
// TODO: measure on hardware what data0 and data1 do without a debugger, what a
// write narrower than a word does, and that no system reset clears them.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Size};
use microsim_stm32::{Context, Description, ModelledRegister, PeripheralDescription};

mod swio;

/// The registers of tables 6-2 and 6-3 of the Processor Manual.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "DATA0", offset: 0x00, reset: Some(0) },
    ModelledRegister { name: "DATA1", offset: 0x04, reset: Some(0) },
];

/// The addresses of the Debug Manual's tables 2-1 and 3-1 that have a model.
mod address {
    pub const DATA0: u8 = 0x04;
    pub const DATA1: u8 = 0x05;
    pub const DMCONTROL: u8 = 0x10;
    pub const DMSTATUS: u8 = 0x11;
    pub const HARTINFO: u8 = 0x12;
    pub const ABSTRACTCS: u8 = 0x16;
    pub const COMMAND: u8 = 0x17;
    pub const ABSTRACTAUTO: u8 = 0x18;
    pub const PROGBUF0: u8 = 0x20;
    pub const PROGBUF7: u8 = 0x27;
    pub const HALTSUM0: u8 = 0x40;
    pub const CPBR: u8 = 0x7C;
    pub const CFGR: u8 = 0x7D;
    pub const SHDWCFGR: u8 = 0x7E;
}

// dmcontrol, table 3-4.
const DMACTIVE: u32 = 1 << 0;
const NDMRESET: u32 = 1 << 1;
const ACKHAVERESET: u32 = 1 << 28;
const RESUMEREQ: u32 = 1 << 30;
const HALTREQ: u32 = 1 << 31;

// dmstatus, table 3-5: version 0.13, authenticated, and both bits of each pair.
const DMSTATUS: u32 = 0x82;
const RUNNING: u32 = 0b11 << 10;
const HAVERESET: u32 = 0b11 << 18;

/// hartinfo, table 3-6: two dscratch registers, and two data registers in
/// memory at 0xE000_00F4.
const HARTINFO: u32 = 2 << 20 | 1 << 16 | 2 << 12 | 0x0F4;

/// abstractcs, table 3-7: eight words of program buffer and two data registers.
const ABSTRACTCS: u32 = 8 << 24 | 2;
const CMDERR: u32 = 0b111 << 8;

// CPBR, CFGR and SHDWCFGR, section 2.3.
const VERSION: u32 = 1 << 16;
const KEY: u32 = 0x5AA5 << 16;
const OUTPUT: u32 = 1 << 10;
const TDIV: u32 = 0b11;
/// TDIV for the normal speed, 2x.
const TDIV_NORMAL: u32 = 0b01;

/// Add the debug module.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let base = description.base;
    let wire = swio::Wire::new(&description.name, cx);
    let regs = Regs {
        base,
        data: [0; 2],
        is_active: false,
        has_reset: false,
        config: TDIV_NORMAL,
        shadow: 0,
        last: None,
    };
    cx.add(description, Async::new(regs, move |cx| swio::behaviour(cx, wire)));
}

#[derive(Clone)]
struct Regs {
    base: u32,
    /// data0 and data1.
    data: [u32; 2],
    /// dmcontrol's DMACTIVE.
    is_active: bool,
    /// The core has been reset since the debugger last acknowledged it.
    has_reset: bool,
    /// OUTPUT and TDIV, as CPBR shows them.
    config: u32,
    /// OUTPUT and TDIV of SHDWCFGR.
    shadow: u32,
    /// The address of the last new packet, and whether it was a write.
    last: Option<(u8, bool)>,
}

impl Regs {
    /// The register at `addr`, and the bit of it that the address starts at.
    fn place(&self, addr: u32) -> (usize, u32) {
        let offset = addr - self.base;
        ((offset / 4) as usize, offset % 4 * 8)
    }

    /// A reset of the wire, section 2.4. "After reset, the speed is changed to
    /// two-division mode".
    fn wire_reset(&mut self) {
        (self.config, self.shadow, self.last) = (TDIV_NORMAL, 0, None);
    }

    /// Refuse a register of the module that the debugger has not activated.
    fn active_check(&self, register: u8) -> Result<(), PeripheralFault> {
        let is_wires = matches!(register, address::CPBR..=address::SHDWCFGR);
        if !self.is_active && !is_wires && register != address::DMCONTROL {
            return refused("a register of the debug module before dmcontrol's DMACTIVE is set");
        }
        Ok(())
    }

    /// What the debugger reads from `register`.
    fn debugger_read(&self, register: u8) -> Result<u32, PeripheralFault> {
        self.active_check(register)?;
        match register {
            address::DATA0 => Ok(self.data[0]),
            address::DATA1 => Ok(self.data[1]),
            // The requests read as 0, and the other bits are reserved.
            address::DMCONTROL => Ok(u32::from(self.is_active)),
            address::DMSTATUS => {
                Ok(DMSTATUS | RUNNING | if self.has_reset { HAVERESET } else { 0 })
            }
            address::HARTINFO => Ok(HARTINFO),
            address::ABSTRACTCS => Ok(ABSTRACTCS),
            // Nothing sets them: the core never halts.
            address::ABSTRACTAUTO | address::HALTSUM0 => Ok(0),
            address::CPBR => Ok(VERSION | self.config),
            address::CFGR | address::SHDWCFGR => {
                refused("a read of CFGR or SHDWCFGR, whose key reads as no document says")
            }
            _ => unknown(register),
        }
    }

    /// Take what the debugger writes to `register`.
    fn debugger_write(&mut self, register: u8, value: u32) -> Result<(), PeripheralFault> {
        self.active_check(register)?;
        match register {
            address::DATA0 => self.data[0] = value,
            address::DATA1 => self.data[1] = value,
            address::DMCONTROL => return self.dmcontrol_write(value),
            address::ABSTRACTCS if value & !CMDERR == 0 => {}
            address::ABSTRACTCS => return refused("setting bits of abstractcs besides CMDERR"),
            address::ABSTRACTAUTO if value == 0 => {}
            address::ABSTRACTAUTO => return refused("abstract commands (abstractauto)"),
            address::SHDWCFGR => self.shadow = config(value)?,
            // Section 2.4: CFGR takes those bits from SHDWCFGR that are set in
            // what is written, and leaves the others.
            address::CFGR => {
                let mask = config(value)?;
                let new = self.config & !mask | self.shadow & mask;
                if new & TDIV > TDIV_NORMAL {
                    return refused("a reserved clock division (CFGR TDIVCFG)");
                }
                self.config = new;
            }
            address::DMSTATUS | address::HARTINFO | address::HALTSUM0 | address::CPBR => {
                return refused("a write to a register of the debug module that is read-only");
            }
            _ => return unknown(register),
        }
        Ok(())
    }

    /// Take a write to dmcontrol, table 3-4.
    fn dmcontrol_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if value & HALTREQ != 0 {
            return refused("halting the core (dmcontrol HALTREQ)");
        }
        if value & RESUMEREQ != 0 {
            return refused("resuming the core (dmcontrol RESUMEREQ)");
        }
        if value & NDMRESET != 0 {
            return refused("a reset by the debug module (dmcontrol NDMRESET)");
        }
        if value & !(ACKHAVERESET | DMACTIVE) != 0 {
            return refused("setting a reserved bit in dmcontrol");
        }
        if self.is_active && value & DMACTIVE == 0 {
            // "0: Reset debug module"
            (self.data, self.has_reset) = ([0; 2], false);
        }
        self.has_reset &= value & ACKHAVERESET == 0;
        self.is_active = value & DMACTIVE != 0;
        Ok(())
    }
}

/// OUTPUT and TDIV of `value`, which is written to CFGR or SHDWCFGR.
fn config(value: u32) -> Result<u32, PeripheralFault> {
    if value & 0xFFFF_0000 != KEY {
        return refused("a write to CFGR or SHDWCFGR without the key 0x5AA5");
    }
    let bits = value & 0xFFFF;
    if bits & !(OUTPUT | TDIV) != 0 {
        return refused("a function that SWIO does not have (CFGR or SHDWCFGR)");
    }
    Ok(bits)
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

/// Refuse a register that [`address`] has no model of.
fn unknown<T>(register: u8) -> Result<T, PeripheralFault> {
    refused(match register {
        address::COMMAND => "abstract commands (command)",
        address::PROGBUF0..=address::PROGBUF7 => "the program buffer (progbuf)",
        _ => "a register of the debug module that its manual does not list",
    })
}

impl MemoryMapped for Regs {
    /// Reads take bytes too, which ch32fun has its handle_debug_input() do.
    fn read(&mut self, addr: u32, size: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        let (register, shift) = self.place(addr);
        Ok(self.data[register] >> shift & u32::MAX >> (32 - 8 * size.bytes()))
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        _: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if size != Size::Word {
            return refused("a write narrower than a word to the debug module's data registers");
        }
        self.data[self.place(addr).0] = value;
        Ok(())
    }
}

impl Registers for Regs {
    fn reset(&mut self, initial: &Self, cause: Reset, _: &mut BusCx) {
        if cause == Reset::PowerOn {
            self.clone_from(initial);
        } else {
            self.has_reset = true;
        }
    }
}

#[cfg(test)]
mod tests;
