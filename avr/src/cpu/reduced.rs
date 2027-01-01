//! The reduced instruction set, AVRrc, of the ATtiny4, 5, 9 and 10.
//!
//! It has r16 to r31 alone, and I/O registers from 0 in the data space, where
//! the registers are not. Among the instructions that it lacks are MOVW, ADIW,
//! SBIW, LDD, STD, LPM, SPM, JMP, CALL and the multiplications. LDS and STS
//! take one word. DS40002198B sections 3.1 and 4, and DS40002060A chapter 20.
//! An instruction that it does not have, or an operand of r0 to r15, is an
//! invalid opcode. Microchip's simulator core for the ATtiny10 takes r0 to r15
//! as r16 to r31, and the missing instructions as NOP.
//!
//! # Cycles
//!
//! The two documents disagree on the cycles, and the simulator core, compiled
//! from the hardware's description, agrees with one or the other. The model
//! has the simulator's:
//!
//! | | DS40002060A | DS40002198B | simulator |
//! | --- | --- | --- | --- |
//! | LDS | 1 | 2 | 1 |
//! | LD through X+ from flash | 2 | 3 | 2 |
//! | PUSH | 2 | 1 | 1 |
//! | POP | 2 | 3 | 2 |
//! | RCALL | 3 or 4 | 3 | 4 |
//! | ICALL | 3 or 4 | 3 | 3 |
//! | RET, RETI | 4 or 5 | 6 | 4 |
//!
//! A load takes a cycle more from flash, or another non-volatile memory, than
//! from SRAM, which the [`Bus`] adds. The memory's one port cannot read the
//! data and the next instruction in the same cycle. A load that increments the
//! pointer takes no more, as it has a second cycle to fetch in.
//!
//! An access is in the first cycle, but after a cycle that decrements the
//! pointer, or increments the stack pointer, in the second. The simulator has
//! Timer/Counter0 read and written so.
// TODO: measure the cycles on hardware.

use super::{AvrCpu, InstructionSet, RETI, ReducedCpu, sealed};
use crate::alu::{
    Cycles, X, Y, Z, flag, operand_bit, operand_d, operand_r, sign_extend, undefined_load,
    undefined_store,
};
use crate::{Bus, ComponentFault};

/// Data-space addresses of the registers that live inside a [`Reduced`] core,
/// which are their I/O addresses too. DS40002060A sections 5.8.2 and 5.8.3.
pub const SPL: u16 = 0x3D;
pub const SPH: u16 = 0x3E;
pub const SREG: u16 = 0x3F;

/// The lowest register that there is.
const FIRST_REGISTER: usize = 16;

/// The reduced instruction set. See [`ReducedCpu`].
#[derive(Clone, Copy, Debug)]
pub struct Reduced;

impl sealed::Sealed for Reduced {}

impl InstructionSet for Reduced {
    const NAMES: &'static [&'static str] = &["AVRrc"];

    fn execute<B: Bus>(
        cpu: &mut ReducedCpu,
        bus: &mut B,
        op: u16,
        at: u32,
    ) -> Result<Cycles, B::Error> {
        cpu.exec(bus, op, at)
    }

    fn io_read<B: Bus>(cpu: &mut ReducedCpu, bus: &mut B, addr: u16) -> Result<u8, B::Error> {
        match addr {
            SPL => Ok(cpu.sp as u8),
            SPH if cpu.config.sph => Ok((cpu.sp >> 8) as u8),
            SREG => Ok(cpu.sreg),
            _ => bus.read(addr, cpu.access_cycle),
        }
    }

    fn io_write<B: Bus>(
        cpu: &mut ReducedCpu,
        bus: &mut B,
        addr: u16,
        value: u8,
    ) -> Result<(), B::Error> {
        match addr {
            SPL => cpu.sp = (cpu.sp & 0xFF00) | u16::from(value),
            SPH if cpu.config.sph => cpu.sp = (cpu.sp & 0x00FF) | (u16::from(value) << 8),
            SREG => cpu.sreg = value,
            _ => return bus.write(addr, value, cpu.access_cycle),
        }
        Ok(())
    }
}

/// The address in the data space that LDS and STS of one word have in `op`,
/// 0x40 to 0xBF.
///
/// DS40002198B sections 6.71 and 6.118: "ADDR\[7:0\] = (/INST\[8\], INST\[8\],
/// INST\[10\], INST\[9\], INST\[3\], INST\[2\], INST\[1\], INST\[0\])".
fn direct_address(op: u16) -> u16 {
    let high = if op & 0x0100 == 0 { 0x80 } else { 0x40 };
    high | ((op >> 5) & 0x30) | (op & 0x0F)
}

impl AvrCpu<Reduced> {
    /// Execute one instruction.
    fn exec<B: Bus>(&mut self, bus: &mut B, op: u16, at: u32) -> Result<Cycles, B::Error> {
        let invalid = || ComponentFault::InvalidOpcode { pc: at, opcode: u32::from(op) };
        // Rd is in the same bits of every instruction that has it, but for
        // those with an immediate operand, whose four bits name r16 to r31.
        let d = operand_d(op);
        let has_d = d >= FIRST_REGISTER;
        let has_both = has_d && operand_r(op) >= FIRST_REGISTER;

        match op >> 12 {
            0x0 if op == 0 => Ok(1), // NOP
            // CPC, SBC and ADD
            0x0 if op & 0x0C00 != 0 && has_both => {
                self.alu().nibble_0(op).ok_or_else(|| invalid().into())
            }
            0x1 if op & 0x0C00 == 0 && has_both => {
                // CPSE
                Ok(self.skip_if(self.r[d] == self.r[operand_r(op)]))
            }
            0x1 if has_both => Ok(self.alu().nibble_1(op)),
            0x2 if has_both => Ok(self.alu().nibble_2(op)),
            0x3..=0x7 | 0xE => Ok(self.alu().immediate(op)),
            // LD and ST through Y or Z, which other cores have as LDD and STD
            // without a displacement.
            0x8 if op & 0x0C07 == 0 && has_d => {
                let addr = self.reg16(if op & 0x08 != 0 { Y } else { Z });
                self.access_cycle = 0;
                if op & 0x0200 != 0 {
                    self.write(bus, addr, self.r[d])?;
                } else {
                    self.r[d] = self.read(bus, addr)?;
                }
                Ok(1)
            }
            0x9 => self.exec_9(bus, op, at),
            0xA => {
                // LDS and STS
                let register = FIRST_REGISTER + (d & 0x0F);
                self.access_cycle = 0;
                if op & 0x0800 != 0 {
                    self.write(bus, direct_address(op), self.r[register])?;
                } else {
                    self.r[register] = self.read(bus, direct_address(op))?;
                }
                Ok(1)
            }
            0xB if has_d => {
                let addr = ((op >> 5) & 0x30) | (op & 0x0F);
                self.access_cycle = 0;
                if op & 0x0800 != 0 {
                    Reduced::io_write(self, bus, addr, self.r[d])?; // OUT
                } else {
                    self.r[d] = Reduced::io_read(self, bus, addr)?; // IN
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
                Ok(4)
            }
            0xF if op & 0x0800 == 0 => {
                // BRBS (bit 10 clear) / BRBC (bit 10 set)
                if self.flag(operand_bit(op)) != (op & 0x0400 == 0) {
                    return Ok(1);
                }
                self.pc = self.relative(sign_extend((op >> 3) & 0x7F, 7));
                Ok(2)
            }
            0xF if op & 0x08 == 0 && has_d => Ok(match (op >> 9) & 3 {
                0 => self.alu().bit_load(op),
                1 => self.alu().bit_store(op),
                2 => self.skip_if(self.r[d] & operand_bit(op) == 0), // SBRC
                _ => self.skip_if(self.r[d] & operand_bit(op) != 0), // SBRS
            }),
            _ => Err(invalid().into()),
        }
    }

    /// Instructions whose top nibble is 9.
    fn exec_9<B: Bus>(&mut self, bus: &mut B, op: u16, at: u32) -> Result<Cycles, B::Error> {
        let invalid = || ComponentFault::InvalidOpcode { pc: at, opcode: u32::from(op) };
        let d = operand_d(op);
        let has_d = d >= FIRST_REGISTER;

        match (op >> 8) & 0xF {
            0x0 | 0x1 if has_d => {
                // Loads
                if let Some(what) = undefined_load(op & 0xF, d) {
                    return Err(ComponentFault::Unpredictable { pc: at, what }.into());
                }
                let (value, cycles) = match op & 0xF {
                    0xF => (self.pop(bus)?, 2),
                    0xC => {
                        self.access_cycle = 0;
                        (self.read(bus, self.reg16(X))?, 1)
                    }
                    kind => match pointer(kind) {
                        Some((pointer, false)) => {
                            self.access_cycle = 0;
                            let value = self.load_post_inc(bus, pointer)?;
                            bus.load_precedes_fetch();
                            (value, 2)
                        }
                        Some((pointer, true)) => (self.load_pre_dec(bus, pointer)?, 2),
                        None => return Err(invalid().into()),
                    },
                };
                self.r[d] = value;
                Ok(cycles)
            }
            0x2 | 0x3 if has_d => {
                // Stores
                if let Some(what) = undefined_store(op & 0xF, d) {
                    return Err(ComponentFault::Unpredictable { pc: at, what }.into());
                }
                let value = self.r[d];
                self.access_cycle = 0;
                match op & 0xF {
                    0xF => self.push(bus, value)?,
                    0xC => self.write(bus, self.reg16(X), value)?,
                    kind => match pointer(kind) {
                        Some((pointer, false)) => self.store_post_inc(bus, pointer, value)?,
                        Some((pointer, true)) => {
                            self.access_cycle = 1;
                            self.store_pre_dec(bus, pointer, value)?;
                            return Ok(2);
                        }
                        None => return Err(invalid().into()),
                    },
                }
                Ok(1)
            }
            0x4 | 0x5 => self.exec_94(bus, op, at),
            0x8..=0xB => {
                let addr = (op >> 3) & 0x1F;
                let bit = (op & 7) as u8;
                if op & 0x0100 == 0 {
                    // CBI and SBI
                    bus.bit_write(addr, bit, op & 0x0200 != 0, 0)?;
                    return Ok(1);
                }
                // SBIC and SBIS
                let is_set = bus.read(addr, 0)? & (1 << bit) != 0;
                Ok(self.skip_if(is_set == (op & 0x0200 != 0)))
            }
            _ => Err(invalid().into()),
        }
    }

    /// Instructions whose top seven bits are 0x94.
    fn exec_94<B: Bus>(&mut self, bus: &mut B, op: u16, at: u32) -> Result<Cycles, B::Error> {
        let invalid = || ComponentFault::InvalidOpcode { pc: at, opcode: u32::from(op) };
        match op {
            0x9508 => {
                // RET
                self.pc = self.pc_pop(bus)?;
                Ok(4)
            }
            RETI => {
                // RETI
                self.pc = self.pc_pop(bus)?;
                self.sreg |= flag::I;
                Ok(4)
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
            0x9598 => Err(ComponentFault::Unsupported { pc: at, what: "BREAK" }.into()),
            0x9409 => {
                // IJMP
                self.pc = u32::from(self.reg16(Z)) & self.config.pc_mask;
                Ok(2)
            }
            0x9509 => {
                // ICALL
                self.pc_push(bus)?;
                self.pc = u32::from(self.reg16(Z)) & self.config.pc_mask;
                Ok(3)
            }
            // BSET and BCLR have no register.
            _ if op & 0xFF0F == 0x9408 || operand_d(op) >= FIRST_REGISTER => {
                self.alu().one_operand(op).ok_or_else(|| invalid().into())
            }
            _ => Err(invalid().into()),
        }
    }

    /// Skip the next instruction, which is one word long, if `skips`.
    ///
    /// DS40002060A chapter 20 has three cycles too, those of a skip over two
    /// words, which no instruction here takes.
    fn skip_if(&mut self, skips: bool) -> Cycles {
        if !skips {
            return 1;
        }
        self.pc = self.relative(1);
        2
    }
}

/// The pointer that a load or store whose low opcode nibble is `kind`
/// increments, or decrements first if the flag is set.
fn pointer(kind: u16) -> Option<(usize, bool)> {
    Some(match kind {
        0x1 => (Z, false),
        0x2 => (Z, true),
        0x9 => (Y, false),
        0xA => (Y, true),
        0xD => (X, false),
        0xE => (X, true),
        _ => return None,
    })
}

#[cfg(test)]
mod tests;
