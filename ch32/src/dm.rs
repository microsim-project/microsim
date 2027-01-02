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
//! The module has the core halt and resume, and run abstract commands and the
//! program buffer, with the signals of [`microsim_riscv::qingke::debug`]. What
//! the manual leaves out is as the RISC-V External Debug Support Version 0.13.2
//! has it ("the specification"), which it follows.
//!
//! NDMRESET is a software reset that lasts while the bit is set. The chip's own
//! reset time runs from when it is cleared. A halt request that is set then
//! halts the core before its first instruction.
//!
//! Not modelled, and a fault: an abstract command that accesses 8 or 16 bits,
//! clearing DMACTIVE while the core is halted, and the module's registers other
//! than dmcontrol before DMACTIVE is set.
// TODO: measure on hardware what data0 and data1 do without a debugger, what a
// write narrower than a word does, and that no system reset clears them. Also
// which flag of RCC_RSTSCKR NDMRESET sets, what dmstatus has during a reset,
// and what the core does when its debug module is turned off while it is
// halted.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Signal, Size};
use microsim_riscv::qingke::debug::{PROGRAM_WORDS, command, from_core, to_core};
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
const HALTED: u32 = 0b11 << 8;
const RUNNING: u32 = 0b11 << 10;
const UNAVAILABLE: u32 = 0b11 << 12;
const RESUMEACK: u32 = 0b11 << 16;
const HAVERESET: u32 = 0b11 << 18;

/// hartinfo, table 3-6: two dscratch registers, and two data registers in
/// memory at 0xE000_00F4.
const HARTINFO: u32 = 2 << 20 | 1 << 16 | 2 << 12 | 0x0F4;

/// abstractcs, table 3-7: eight words of program buffer and two data registers.
const ABSTRACTCS: u32 = 8 << 24 | 2;
const CMDERR: u32 = 0b111 << 8;
const BUSY: u32 = 1 << 12;

// The values of CMDERR.
const ERROR_BUSY: u32 = 1;
const ERROR_NOT_SUPPORTED: u32 = 2;
const ERROR_NOT_HALTED: u32 = 4;

// command, table 3-8.
const AARPOSTINCREMENT: u32 = 1 << 19;
const COMMAND_RESERVED: u32 = 1 << 23;

/// abstractauto, table 3-9: a bit for each data and program buffer register.
const AUTOEXEC: u32 = 0xFF << 16 | 0b11;

// CPBR, CFGR and SHDWCFGR, section 2.3.
const VERSION: u32 = 1 << 16;
const KEY: u32 = 0x5AA5 << 16;
const OUTPUT: u32 = 1 << 10;
const TDIV: u32 = 0b11;
/// TDIV for the normal speed, 2x.
const TDIV_NORMAL: u32 = 0b01;

/// Add the debug module.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let base = description.base;
    let wire = swio::Wire::new(&description.name, chip, cx);
    let regs = Regs {
        base,
        data: [0; 2],
        program: [0; PROGRAM_WORDS],
        command: 0,
        auto: 0,
        is_active: false,
        halt_requested: false,
        holds_reset: false,
        ends_reset: false,
        is_halted: false,
        has_resumed: false,
        is_busy: false,
        error: 0,
        has_reset: false,
        config: TDIV_NORMAL,
        shadow: 0,
        is_idle: false,
        last: None,
    };
    let id = cx.add(description, Async::new(regs, move |cx| swio::behaviour(cx, wire)));
    cx.builder.hears_core(id);
}

#[derive(Clone)]
struct Regs {
    base: u32,
    /// data0 and data1.
    data: [u32; 2],
    /// progbuf0 to progbuf7.
    program: [u32; PROGRAM_WORDS],
    /// The last abstract command, which abstractauto repeats.
    command: u32,
    auto: u32,
    /// dmcontrol's DMACTIVE, HALTREQ and NDMRESET.
    is_active: bool,
    halt_requested: bool,
    holds_reset: bool,
    /// The next reset is the end of the one that NDMRESET began.
    ends_reset: bool,
    /// The core is in its debug mode.
    is_halted: bool,
    /// It has resumed since it was last asked to.
    has_resumed: bool,
    /// It runs an abstract command.
    is_busy: bool,
    /// abstractcs's CMDERR.
    error: u32,
    /// The core has been reset since the debugger last acknowledged it.
    has_reset: bool,
    /// OUTPUT and TDIV, as CPBR shows them.
    config: u32,
    /// OUTPUT and TDIV of SHDWCFGR.
    shadow: u32,
    /// The wire is between two packets.
    is_idle: bool,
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
    fn debugger_read(&mut self, register: u8, bus: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.active_check(register)?;
        match register {
            // The requests are for writing only, and the other bits reserved.
            address::DMCONTROL => {
                Ok(if self.holds_reset { NDMRESET } else { 0 } | u32::from(self.is_active))
            }
            address::DMSTATUS => Ok(self.dmstatus(bus)),
            address::HARTINFO => Ok(HARTINFO),
            address::ABSTRACTCS => {
                Ok(ABSTRACTCS | self.error << 8 | if self.is_busy { BUSY } else { 0 })
            }
            address::ABSTRACTAUTO => Ok(self.auto),
            address::HALTSUM0 => Ok(u32::from(self.is_halted)),
            address::CPBR => Ok(VERSION | self.config),
            address::CFGR | address::SHDWCFGR => {
                refused("a read of CFGR or SHDWCFGR, whose key reads as no document says")
            }
            address::COMMAND => refused("a read of command, which can only be written"),
            _ => {
                let Some((value, auto)) = self.repeating(register) else { return unknown() };
                let value = *value;
                // The value is from before the command that the read repeats.
                if self.is_ready() && self.auto & auto != 0 {
                    self.command_start(bus)?;
                }
                Ok(value)
            }
        }
    }

    /// Take what the debugger writes to `register`.
    fn debugger_write(
        &mut self,
        register: u8,
        value: u32,
        bus: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.active_check(register)?;
        match register {
            address::DMCONTROL => return self.dmcontrol_write(value, bus),
            // minichlink writes the sizes too, which are read-only.
            address::ABSTRACTCS if value & !(CMDERR | ABSTRACTCS) != 0 => {
                return refused("setting bits of abstractcs besides CMDERR");
            }
            address::ABSTRACTCS => {
                if self.is_ready() {
                    self.error &= !(value >> 8);
                }
            }
            address::ABSTRACTAUTO => {
                if self.is_ready() {
                    self.auto = value & AUTOEXEC;
                }
            }
            address::COMMAND => {
                // The specification, section 3.12.7: "If cmderr is non-zero,
                // writes to this register are ignored."
                if self.is_ready() && self.error == 0 {
                    self.command = value;
                    return self.command_start(bus);
                }
            }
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
            _ => {
                if self.repeating(register).is_none() {
                    return unknown();
                }
                if !self.is_ready() {
                    return Ok(());
                }
                let Some((place, auto)) = self.repeating(register) else { return unknown() };
                *place = value;
                if let Some(word) = register.checked_sub(address::PROGBUF0) {
                    core_tell(bus, to_core::PROGRAM, [word.into(), value]);
                }
                if self.auto & auto != 0 {
                    return self.command_start(bus);
                }
            }
        }
        Ok(())
    }

    /// The data or program buffer register `register`, and the bit of
    /// abstractauto with which an access of it repeats the command.
    fn repeating(&mut self, register: u8) -> Option<(&mut u32, u32)> {
        match register {
            address::DATA0 | address::DATA1 => {
                let n = usize::from(register - address::DATA0);
                Some((&mut self.data[n], 1 << n))
            }
            address::PROGBUF0..=address::PROGBUF7 => {
                let n = usize::from(register - address::PROGBUF0);
                Some((&mut self.program[n], 1 << (16 + n)))
            }
            _ => None,
        }
    }

    /// Whether no command runs, as an access needs it that table 3-7 has as
    /// error 1. It is that error if one does.
    fn is_ready(&mut self) -> bool {
        if self.is_busy && self.error == 0 {
            self.error = ERROR_BUSY;
        }
        !self.is_busy
    }

    /// dmstatus, table 3-5.
    fn dmstatus(&self, bus: &BusCx) -> u32 {
        // The specification, section 3.4, has a hart in reset unavailable.
        let state = if self.holds_reset || bus.running_since().is_none() {
            UNAVAILABLE
        } else if self.is_halted {
            HALTED
        } else {
            RUNNING
        };
        let resumed = if self.has_resumed { RESUMEACK } else { 0 };
        let reset = if self.has_reset { HAVERESET } else { 0 };
        DMSTATUS | state | resumed | reset
    }

    /// Take a write to dmcontrol, table 3-4.
    fn dmcontrol_write(&mut self, value: u32, bus: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !(HALTREQ | RESUMEREQ | ACKHAVERESET | NDMRESET | DMACTIVE) != 0 {
            return refused("setting a reserved bit in dmcontrol");
        }
        // By section 3.12.2 of the specification only DMACTIVE can be written
        // while it is 0. Tables 3-15 to 3-27 write a request twice for that.
        if value & DMACTIVE == 0 {
            return if self.is_active { self.turn_off(bus) } else { Ok(()) };
        }
        if !self.is_active {
            self.is_active = true;
            return Ok(());
        }
        // Section 3.6 of the specification has no request at that time.
        if self.is_busy && value & (HALTREQ | RESUMEREQ | ACKHAVERESET) != 0 {
            return refused("a request in dmcontrol while an abstract command runs");
        }
        self.has_reset &= value & ACKHAVERESET == 0;
        self.halt_request(value & HALTREQ != 0, bus);
        // The specification, section 3.12.2: "resumereq is ignored if haltreq
        // is set." Otherwise it clears the acknowledgement. Section 3.5:
        // "Resume requests are ignored by running harts."
        if value & (RESUMEREQ | HALTREQ) == RESUMEREQ {
            self.has_resumed = false;
            if self.is_halted {
                core_tell(bus, to_core::RESUME, [0; 2]);
            }
        }
        self.reset_hold(value & NDMRESET != 0, bus);
        Ok(())
    }

    /// Have the core halt, or no longer.
    fn halt_request(&mut self, halts: bool, bus: &mut BusCx) {
        if self.halt_requested != halts {
            self.halt_requested = halts;
            core_tell(bus, to_core::HALT, [halts.into(), 0]);
        }
    }

    /// Hold the chip in reset for NDMRESET, or let it go.
    fn reset_hold(&mut self, holds: bool, bus: &mut BusCx) {
        if self.holds_reset != holds {
            self.holds_reset = holds;
            self.ends_reset = !holds;
            bus.hold_in_reset_again(Reset::Software);
        }
    }

    /// Reset the module, as DMACTIVE at 0 does.
    fn turn_off(&mut self, bus: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.is_halted || self.is_busy {
            return refused("clearing dmcontrol's DMACTIVE while the core is halted");
        }
        self.halt_request(false, bus);
        self.reset_hold(false, bus);
        (self.data, self.program) = ([0; 2], [0; PROGRAM_WORDS]);
        self.program_tell(bus);
        (self.command, self.auto, self.error) = (0, 0, 0);
        (self.is_active, self.has_resumed, self.has_reset) = (false, false, false);
        Ok(())
    }

    /// Run the command that the register has.
    fn command_start(&mut self, bus: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.error != 0 {
            return Ok(());
        }
        let transfers = self.command & command::TRANSFER != 0;
        let size = self.command >> 20 & 0b111;
        // "Access register" is the only type.
        if self.command >> 24 != 0 || transfers && size > 2 {
            self.error = ERROR_NOT_SUPPORTED;
            return Ok(());
        }
        if self.command & COMMAND_RESERVED != 0 {
            return refused("setting a reserved bit in command");
        }
        if transfers && size < 2 {
            return refused("an abstract command that accesses 8 or 16 bits");
        }
        if !self.is_halted {
            self.error = ERROR_NOT_HALTED;
            return Ok(());
        }
        self.is_busy = true;
        core_tell(bus, to_core::COMMAND, [self.command, self.data[0]]);
        Ok(())
    }

    /// The command is over, with `error`.
    fn command_end(&mut self, error: u32) {
        self.is_busy = false;
        let increments = command::TRANSFER | AARPOSTINCREMENT;
        if error == 0 && self.command & increments == increments {
            let number = (self.command + 1) & command::REGNO;
            self.command = self.command & !command::REGNO | number;
        }
        if self.error == 0 {
            self.error = error;
        }
    }

    /// Tell the core the whole program buffer.
    fn program_tell(&self, bus: &mut BusCx) {
        for (number, &word) in (0..).zip(&self.program) {
            core_tell(bus, to_core::PROGRAM, [number, word]);
        }
    }
}

/// Tell the chip's only core something.
fn core_tell(bus: &mut BusCx, number: u32, data: [u32; 2]) {
    bus.core_signal(0, Signal { number, data });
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

/// Refuse a register that [`address`] does not have.
fn unknown<T>() -> Result<T, PeripheralFault> {
    refused("a register of the debug module that its manual does not list")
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
    /// The core has forgotten what the module told it, and hears it again.
    fn reset(&mut self, initial: &Self, cause: Reset, bus: &mut BusCx) {
        if cause == Reset::PowerOn {
            self.clone_from(initial);
            return;
        }
        self.has_reset |= !std::mem::take(&mut self.ends_reset);
        self.is_halted = false;
        if self.is_busy {
            self.command_end(ERROR_NOT_HALTED);
        }
        core_tell(bus, to_core::HOLD, [self.holds_reset.into(), 0]);
        core_tell(bus, to_core::HALT, [self.halt_requested.into(), 0]);
        self.program_tell(bus);
    }

    fn signal(&mut self, signal: Signal, _: &mut BusCx) -> Result<(), PeripheralFault> {
        let value = signal.data[0];
        match signal.number {
            from_core::HALTED => self.is_halted = true,
            from_core::RESUMED => (self.is_halted, self.has_resumed) = (false, true),
            from_core::READ => self.data[0] = value,
            from_core::DONE => self.command_end(value),
            _ => return refused("a signal from the core"),
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests;
