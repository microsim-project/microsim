//! The classic instruction set, AVRe or AVRe+.
//!
//! It has MOVW, JMP and CALL where the chip has them, and a 16-bit or 22-bit
//! program counter. AVRe+ is AVRe with the multiply instructions, as
//! DS40002198B table 5-1 names them.
//!
//! Cycle counts follow the instruction set summary in the ATmega328P
//! datasheet, and the 22-bit PC columns of DS40002198B where the program
//! counter is pushed as three bytes.

use super::{AvrCpu, Cpu, EIND, InstructionSet, RAMPZ, RETI, SPH, SPL, SREG, sealed};
use crate::alu::{
    Cycles, X, Y, Z, flag, is_two_word, operand_bit, operand_d, operand_q, operand_r, sign_extend,
    undefined_load, undefined_store,
};
use crate::{Bus, ComponentFault};

/// Offset between an I/O address (as used by IN/OUT/SBI/CBI) and data space.
const IO_BASE: u16 = 0x20;

/// The classic instruction set. See [`Cpu`].
#[derive(Clone, Copy, Debug)]
pub struct Classic;

impl sealed::Sealed for Classic {}

impl InstructionSet for Classic {
    const NAMES: &'static [&'static str] = &["AVRe", "AVRe+"];

    fn execute<B: Bus>(cpu: &mut Cpu, bus: &mut B, op: u16, at: u32) -> Result<Cycles, B::Error> {
        cpu.exec(bus, op, at)
    }

    fn io_read<B: Bus>(cpu: &mut Cpu, bus: &mut B, addr: u16) -> Result<u8, B::Error> {
        match addr {
            0..=31 => Ok(cpu.r[usize::from(addr)]),
            SPL => Ok(cpu.sp as u8),
            SPH if cpu.config.sph => Ok((cpu.sp >> 8) as u8),
            SREG => Ok(cpu.sreg),
            EIND if cpu.config.eind_mask != 0 => Ok(cpu.eind),
            RAMPZ if cpu.config.rampz_mask != 0 => Ok(cpu.rampz),
            _ => bus.read(addr, cpu.access_cycle),
        }
    }

    fn io_write<B: Bus>(cpu: &mut Cpu, bus: &mut B, addr: u16, value: u8) -> Result<(), B::Error> {
        match addr {
            0..=31 => cpu.r[usize::from(addr)] = value,
            SPL => cpu.sp = (cpu.sp & 0xFF00) | u16::from(value),
            SPH if cpu.config.sph => cpu.sp = (cpu.sp & 0x00FF) | (u16::from(value) << 8),
            SREG => cpu.sreg = value,
            // DS40002211A section 7.6.2: the bits that do not exist read as
            // zero.
            EIND if cpu.config.eind_mask != 0 => cpu.eind = value & cpu.config.eind_mask,
            // DS40002211A section 7.6.1: the same for RAMPZ.
            RAMPZ if cpu.config.rampz_mask != 0 => cpu.rampz = value & cpu.config.rampz_mask,
            _ => return bus.write(addr, value, cpu.access_cycle),
        }
        Ok(())
    }
}

impl AvrCpu<Classic> {
    /// Execute one instruction.
    fn exec<B: Bus>(&mut self, bus: &mut B, op: u16, at: u32) -> Result<Cycles, B::Error> {
        let invalid = || ComponentFault::InvalidOpcode { pc: at, opcode: u32::from(op) };
        let d = operand_d(op);

        match op >> 12 {
            0x0 => match (op >> 8) & 0xF {
                0x0 if op == 0 => Ok(1), // NOP
                0x0 => Err(invalid().into()),
                0x2 | 0x3 if !self.config.multiply => Err(invalid().into()),
                0x2 | 0x3 => Ok(self.alu().multiply_signed(op)),
                _ => self.alu().nibble_0(op).ok_or_else(|| invalid().into()),
            },
            0x1 if op & 0x0C00 == 0 => {
                // CPSE
                if self.r[d] == self.r[operand_r(op)] { self.skip(bus) } else { Ok(1) }
            }
            0x1 => Ok(self.alu().nibble_1(op)),
            0x2 => Ok(self.alu().nibble_2(op)),
            0x3..=0x7 | 0xE => Ok(self.alu().immediate(op)),
            0x8 | 0xA => {
                // LDD / STD with displacement (q = 0 is plain LD / ST via Y or
                // Z)
                let base = if op & 0x08 != 0 { Y } else { Z };
                let addr = self.reg16(base).wrapping_add(operand_q(op));
                if op & 0x0200 != 0 {
                    self.write(bus, addr, self.r[d])?;
                } else {
                    self.r[d] = self.read(bus, addr)?;
                }
                Ok(2)
            }
            0x9 => self.exec_9(bus, op, at),
            0xB => {
                let addr = IO_BASE + (((op >> 5) & 0x30) | (op & 0x0F));
                self.access_cycle = 0;
                if op & 0x0800 != 0 {
                    Classic::io_write(self, bus, addr, self.r[d])?; // OUT
                } else {
                    self.r[d] = Classic::io_read(self, bus, addr)?; // IN
                }
                Ok(1)
            }
            0xC => {
                // RJMP
                self.pc = self.relative(sign_extend(op & 0x0FFF, 12));
                Ok(2)
            }
            0xD => {
                // RCALL
                self.pc_push(bus)?;
                self.pc = self.relative(sign_extend(op & 0x0FFF, 12));
                Ok(self.with_pc_bytes(3))
            }
            _ => {
                let bit = operand_bit(op);
                match (op >> 9) & 7 {
                    0..=3 => {
                        // BRBS (bit 10 clear) / BRBC (bit 10 set)
                        let want_set = op & 0x0400 == 0;
                        if self.flag(bit) == want_set {
                            self.pc = self.relative(sign_extend((op >> 3) & 0x7F, 7));
                            Ok(2)
                        } else {
                            Ok(1)
                        }
                    }
                    _ if op & 0x08 != 0 => Err(invalid().into()),
                    4 => Ok(self.alu().bit_load(op)),
                    5 => Ok(self.alu().bit_store(op)),
                    6 => {
                        // SBRC
                        if self.r[d] & bit == 0 { self.skip(bus) } else { Ok(1) }
                    }
                    _ => {
                        // SBRS
                        if self.r[d] & bit != 0 { self.skip(bus) } else { Ok(1) }
                    }
                }
            }
        }
    }

    /// Instructions whose top nibble is 9.
    #[expect(clippy::too_many_lines, reason = "one match over the AVR opcodes that start with 0x9")]
    fn exec_9<B: Bus>(&mut self, bus: &mut B, op: u16, at: u32) -> Result<Cycles, B::Error> {
        let invalid = || ComponentFault::InvalidOpcode { pc: at, opcode: u32::from(op) };
        let unsupported = |what| ComponentFault::Unsupported { pc: at, what };
        let d = operand_d(op);

        match (op >> 8) & 0xF {
            0x0 | 0x1 => {
                // Loads
                if let Some(what) = undefined_load(op & 0xF, d) {
                    return Err(ComponentFault::Unpredictable { pc: at, what }.into());
                }
                match op & 0xF {
                    0x0 => {
                        // LDS
                        let addr = self.operand_fetch(bus)?;
                        self.r[d] = self.read(bus, addr)?;
                    }
                    0x1 => self.r[d] = self.load_post_inc(bus, Z)?,
                    0x2 => self.r[d] = self.load_pre_dec(bus, Z)?,
                    0x4 => {
                        // LPM Rd, Z
                        self.r[d] = self.program_byte_read(bus, at, self.reg16(Z))?;
                        return Ok(3);
                    }
                    0x5 => {
                        // LPM Rd, Z+
                        let z = self.reg16(Z);
                        self.r[d] = self.program_byte_read(bus, at, z)?;
                        self.reg16_set(Z, z.wrapping_add(1));
                        return Ok(3);
                    }
                    // ELPM Rd, Z and ELPM Rd, Z+ read RAMPZ:Z, and take 3
                    // cycles. DS40002198B section 6.53 and table 6-53. A
                    // chip without RAMPZ has neither.
                    0x6 if self.config.rampz_mask != 0 => {
                        self.r[d] = self.far_program_byte_read(bus, at, self.extended_z_byte())?;
                        return Ok(3);
                    }
                    0x7 if self.config.rampz_mask != 0 => {
                        // Section 6.53.1: "The result of these combinations
                        // is undefined: ELPM r30, Z+ / ELPM r31, Z+".
                        if d == Z || d == Z + 1 {
                            let what = "ELPM r30, Z+ or ELPM r31, Z+";
                            return Err(ComponentFault::Unpredictable { pc: at, what }.into());
                        }
                        let address = self.extended_z_byte();
                        self.r[d] = self.far_program_byte_read(bus, at, address)?;
                        self.extended_z_byte_set(address.wrapping_add(1));
                        return Ok(3);
                    }
                    0x9 => self.r[d] = self.load_post_inc(bus, Y)?,
                    0xA => self.r[d] = self.load_pre_dec(bus, Y)?,
                    0xC => self.r[d] = self.read(bus, self.reg16(X))?,
                    0xD => self.r[d] = self.load_post_inc(bus, X)?,
                    0xE => self.r[d] = self.load_pre_dec(bus, X)?,
                    0xF => self.r[d] = self.pop(bus)?,
                    _ => return Err(invalid().into()),
                }
                Ok(2)
            }
            0x2 | 0x3 => {
                // Stores
                if let Some(what) = undefined_store(op & 0xF, d) {
                    return Err(ComponentFault::Unpredictable { pc: at, what }.into());
                }
                let value = self.r[d];
                match op & 0xF {
                    0x0 => {
                        // STS
                        let addr = self.operand_fetch(bus)?;
                        self.write(bus, addr, value)?;
                    }
                    0x1 => self.store_post_inc(bus, Z, value)?,
                    0x2 => self.store_pre_dec(bus, Z, value)?,
                    0x9 => self.store_post_inc(bus, Y, value)?,
                    0xA => self.store_pre_dec(bus, Y, value)?,
                    0xC => self.write(bus, self.reg16(X), value)?,
                    0xD => self.store_post_inc(bus, X, value)?,
                    0xE => self.store_pre_dec(bus, X, value)?,
                    0xF => self.push(bus, value)?,
                    _ => return Err(invalid().into()),
                }
                Ok(2)
            }
            0x4 | 0x5 => match op & 0xF {
                0x8 if op & 0x0100 != 0 => match op {
                    0x9508 => {
                        // RET
                        self.pc = self.pc_pop(bus)?;
                        Ok(self.with_pc_bytes(4))
                    }
                    RETI => {
                        // RETI
                        self.pc = self.pc_pop(bus)?;
                        self.sreg |= flag::I;
                        Ok(self.with_pc_bytes(4))
                    }
                    0x95C8 => {
                        // LPM (implied r0)
                        self.r[0] = self.program_byte_read(bus, at, self.reg16(Z))?;
                        Ok(3)
                    }
                    0x95D8 if self.config.rampz_mask != 0 => {
                        // ELPM (implied r0)
                        self.r[0] = self.far_program_byte_read(bus, at, self.extended_z_byte())?;
                        Ok(3)
                    }
                    0x95A8 => {
                        // WDR
                        bus.watchdog_restart()?;
                        Ok(1)
                    }
                    0x9588 => {
                        // SLEEP. Without the sleep-enable bit it is a no-op.
                        self.sleeping = bus.sleep()?;
                        Ok(1)
                    }
                    0x9598 => Err(unsupported("BREAK").into()),
                    0x95E8 => {
                        // SPM. DS40002198B section 6.112 gives no cycles: see
                        // `crate::spm`.
                        bus.spm(at, self.extended_z_byte(), self.reg16(0))?;
                        Ok(4)
                    }
                    _ => Err(invalid().into()),
                },
                // IJMP and ICALL jump to Z, and clear the bits above it:
                // "PC ← Z" in DS40002211A chapter 34. EIJMP and EICALL jump
                // to EIND:Z, DS40002211A section 7.6.2, and take 2 and 4
                // cycles, chapter 34. A chip without EIND has neither.
                0x9 => match op {
                    0x9409 => {
                        // IJMP
                        self.pc = u32::from(self.reg16(Z)) & self.config.pc_mask;
                        Ok(2)
                    }
                    0x9509 => {
                        // ICALL
                        self.pc_push(bus)?;
                        self.pc = u32::from(self.reg16(Z)) & self.config.pc_mask;
                        Ok(self.with_pc_bytes(3))
                    }
                    0x9419 if self.config.eind_mask != 0 => {
                        // EIJMP
                        self.pc = self.extended_z();
                        Ok(2)
                    }
                    0x9519 if self.config.eind_mask != 0 => {
                        // EICALL
                        self.pc_push(bus)?;
                        self.pc = self.extended_z();
                        Ok(4)
                    }
                    _ => Err(invalid().into()),
                },
                0xC..=0xF if !self.config.long_jumps => Err(invalid().into()),
                0xC..=0xF => {
                    // JMP / CALL
                    let high = u32::from(((op >> 3) & 0x3E) | (op & 1));
                    let target = (high << 16) | u32::from(self.operand_fetch(bus)?);
                    let call = op & 0x02 != 0;
                    if call {
                        self.pc_push(bus)?;
                    }
                    self.pc = target & self.config.pc_mask;
                    Ok(if call { self.with_pc_bytes(4) } else { 3 })
                }
                _ => self.alu().one_operand(op).ok_or_else(|| invalid().into()),
            },
            0x6 | 0x7 => Ok(self.alu().word_immediate(op)),
            0x8..=0xB => {
                let addr = IO_BASE + ((op >> 3) & 0x1F);
                let bit = (op & 7) as u8;
                match (op >> 8) & 3 {
                    0 => {
                        // CBI
                        bus.bit_write(addr, bit, false, 1)?;
                        Ok(2)
                    }
                    2 => {
                        // SBI
                        bus.bit_write(addr, bit, true, 1)?;
                        Ok(2)
                    }
                    1 => {
                        // SBIC
                        if bus.read(addr, 0)? & (1 << bit) == 0 { self.skip(bus) } else { Ok(1) }
                    }
                    _ => {
                        // SBIS
                        if bus.read(addr, 0)? & (1 << bit) != 0 { self.skip(bus) } else { Ok(1) }
                    }
                }
            }
            _ if !self.config.multiply => Err(invalid().into()),
            _ => Ok(self.alu().multiply(op)),
        }
    }

    /// Fetch the second word of a two-word instruction.
    fn operand_fetch<B: Bus>(&mut self, bus: &mut B) -> Result<u16, B::Error> {
        let word = bus.fetch(self.pc)?;
        self.pc = (self.pc + 1) & self.config.pc_mask;
        Ok(word)
    }

    fn program_byte_read<B: Bus>(
        &mut self,
        bus: &mut B,
        at: u32,
        byte_addr: u16,
    ) -> Result<u8, B::Error> {
        self.far_program_byte_read(bus, at, u32::from(byte_addr))
    }

    /// Read the byte of program memory at a byte address of up to 24 bits.
    fn far_program_byte_read<B: Bus>(
        &mut self,
        bus: &mut B,
        at: u32,
        byte_addr: u32,
    ) -> Result<u8, B::Error> {
        bus.lpm(at, byte_addr)
    }

    /// The byte address ELPM reads: RAMPZ above Z. DS40002211A section 7.6.1.
    fn extended_z_byte(&self) -> u32 {
        u32::from(self.rampz) << 16 | u32::from(self.reg16(Z))
    }

    /// Set RAMPZ:Z to `byte_addr`, as ELPM Rd, Z+ increments them as one.
    /// RAMPZ keeps only the bits that exist.
    fn extended_z_byte_set(&mut self, byte_addr: u32) {
        self.reg16_set(Z, byte_addr as u16);
        self.rampz = (byte_addr >> 16) as u8 & self.config.rampz_mask;
    }

    /// The target of EICALL and EIJMP: EIND above Z.
    fn extended_z(&self) -> u32 {
        (u32::from(self.eind) << 16 | u32::from(self.reg16(Z))) & self.config.pc_mask
    }

    /// Skip the next instruction, which may be one or two words long.
    fn skip<B: Bus>(&mut self, bus: &mut B) -> Result<Cycles, B::Error> {
        let next = bus.fetch(self.pc)?;
        let words = if is_two_word(next) { 2 } else { 1 };
        self.pc = (self.pc + words) & self.config.pc_mask;
        Ok(1 + words as Cycles)
    }
}
