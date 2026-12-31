//! The AVR CPU core: the classic megaAVR instruction set, AVRe or AVRe+.
//!
//! It has MOVW, JMP and CALL where the chip has them, and a 16-bit or 22-bit
//! program counter. AVRe+ is AVRe with the multiply instructions, as
//! DS40002198B table 5-1 names them.
//!
//! Cycle counts follow the instruction set summary in the ATmega328P
//! datasheet, and the 22-bit PC columns of DS40002198B where the program
//! counter is pushed as three bytes.

use microsim_core::FindingKind;

use super::chip::Replay;
use super::{Bus, ComponentFault};
use crate::sleep::Asleep;

/// CPU clock cycles taken by one instruction.
pub type Cycles = u8;

/// Bit masks of the status register.
pub mod flag {
    pub const C: u8 = 1 << 0;
    pub const Z: u8 = 1 << 1;
    pub const N: u8 = 1 << 2;
    pub const V: u8 = 1 << 3;
    pub const S: u8 = 1 << 4;
    pub const H: u8 = 1 << 5;
    pub const T: u8 = 1 << 6;
    pub const I: u8 = 1 << 7;
}

/// Data-space addresses of the registers that live inside the core.
pub const SPL: u16 = 0x5D;
pub const SPH: u16 = 0x5E;
pub const SREG: u16 = 0x5F;
/// EIND, on the chips that have it. DS40002211A section 7.6.2.
pub const EIND: u16 = 0x5C;
/// RAMPZ, on the chips that have it. DS40002211A section 7.6.1.
pub const RAMPZ: u16 = 0x5B;

const RETI: u16 = 0x9518;

/// Offset between an I/O address (as used by IN/OUT/SBI/CBI) and data space.
const IO_BASE: u16 = 0x20;

// Which flags each class of instruction updates.
const FLAGS_ARITH: u8 = flag::H | flag::S | flag::V | flag::N | flag::Z | flag::C;
const FLAGS_SHIFT: u8 = flag::S | flag::V | flag::N | flag::Z | flag::C;
const FLAGS_LOGIC: u8 = flag::S | flag::V | flag::N | flag::Z;
const FLAGS_MUL: u8 = flag::Z | flag::C;

#[cfg(test)]
mod tests;

const X: usize = 26;
const Y: usize = 28;
const Z: usize = 30;

/// Per-chip parameters of the core.
#[derive(Clone, Copy, Debug)]
pub struct Config {
    /// Mask applied to the program counter (flash size in words, minus one).
    pub pc_mask: u32,
    /// Value of the stack pointer after reset.
    pub sp_reset: u16,
    /// Whether the chip has SPH. Without it the stack pointer is SPL alone, and
    /// an access to SPH is one to a register that the chip does not have.
    pub sph: bool,
    /// The first address of SRAM. A stack below it is a finding.
    pub ram_start: u16,
    /// The word address the program starts from after reset.
    pub reset_vector: u32,
    /// Calls, returns and interrupts move the program counter as three
    /// bytes, not two.
    pub three_byte_pc: bool,
    /// The bits of EIND that exist, or 0 where the chip has no EIND, nor
    /// EICALL and EIJMP.
    pub eind_mask: u8,
    /// The bits of RAMPZ that exist, or 0 where the chip has no RAMPZ, nor
    /// ELPM.
    pub rampz_mask: u8,
    /// Whether the core has the multiply instructions, as AVRe+ does and AVRe
    /// does not. Without them their encodings are not instructions.
    pub multiply: bool,
    /// Whether the core has JMP and CALL. Without them their encodings are not
    /// instructions.
    pub long_jumps: bool,
}

#[derive(Clone, Debug)]
pub struct Cpu {
    /// General-purpose registers r0..r31.
    pub r: [u8; 32],
    pub sreg: u8,
    pub sp: u16,
    /// Program counter, as a word address.
    pub pc: u32,
    /// The bits of the program counter above Z that EICALL and EIJMP jump
    /// to. Always 0 on a chip without EIND.
    pub eind: u8,
    /// The bits of a program memory address above Z that ELPM reads. Always
    /// 0 on a chip without RAMPZ.
    pub rampz: u8,
    /// Set by SLEEP. The chip decides what wakes the CPU.
    pub sleeping: bool,
    /// The cycles of the wake-up that have passed before the CPU takes the
    /// interrupt that woke it, while `sleeping`.
    pub(crate) woken_for: u64,
    /// Clock cycles since power-on, counted by the chip that runs the core.
    /// Reset keeps it: time does not go back. It counts on through the sleep
    /// modes that stop the clock.
    pub cycles: u64,
    /// The instruction just executed enabled interrupts or was RETI. The
    /// datasheet guarantees one more instruction runs before any interrupt.
    irq_delay: bool,
    /// Which cycle of the current instruction its data accesses fall in.
    access_cycle: Cycles,
    config: Config,
    /// The instruction, or interrupt entry, that waits for the chip.
    pub(crate) waiting: Option<Replay>,
    /// Where the CPU stands in a sleep mode other than idle, while
    /// `sleeping`.
    pub(crate) asleep: Option<Asleep>,
}

/// What an instruction may change in the core. The rest is fixed, or set
/// again by each instruction before it is used.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Snapshot {
    r: [u8; 32],
    sreg: u8,
    sp: u16,
    pc: u32,
    eind: u8,
    rampz: u8,
    sleeping: bool,
    woken_for: u64,
    cycles: u64,
    irq_delay: bool,
}

impl Cpu {
    pub fn new(config: Config) -> Self {
        Cpu {
            r: [0; 32],
            sreg: 0,
            sp: config.sp_reset,
            pc: config.reset_vector,
            eind: 0,
            rampz: 0,
            sleeping: false,
            woken_for: 0,
            cycles: 0,
            irq_delay: false,
            access_cycle: 1,
            config,
            waiting: None,
            asleep: None,
        }
    }

    /// Reset the core: it starts again from the reset vector, and r0 to r31
    /// keep what they hold.
    ///
    /// DS40002061B section 11.1 sets the I/O registers to their initial values
    /// during reset, and says nothing of r0 to r31. Microchip's simulator core
    /// keeps them.
    pub fn reset(&mut self) {
        *self = Cpu { cycles: self.cycles, r: self.r, ..Cpu::new(self.config) };
    }

    /// Start as at power-on, with r0 to r31 as a new core has them. The cycles
    /// go on counting.
    pub fn power_on(&mut self) {
        *self = Cpu { cycles: self.cycles, ..Cpu::new(self.config) };
    }

    /// Start from the word address `address`, not the reset vector, as the
    /// chip comes out of reset.
    pub fn start_from(&mut self, address: u32) {
        self.pc = address & self.config.pc_mask;
    }

    /// What an instruction may change, as it is now.
    pub(crate) fn snapshot(&self) -> Snapshot {
        // Every field is named, so that a new one has to be placed.
        let Cpu {
            r,
            sreg,
            sp,
            pc,
            eind,
            rampz,
            sleeping,
            woken_for,
            cycles,
            irq_delay,
            access_cycle: _,
            config: _,
            waiting: _,
            asleep: _,
        } = self;
        Snapshot {
            r: *r,
            sreg: *sreg,
            sp: *sp,
            pc: *pc,
            eind: *eind,
            rampz: *rampz,
            sleeping: *sleeping,
            woken_for: *woken_for,
            cycles: *cycles,
            irq_delay: *irq_delay,
        }
    }

    /// Go back to a snapshot.
    pub(crate) fn restore(&mut self, snapshot: Snapshot) {
        let Snapshot { r, sreg, sp, pc, eind, rampz, sleeping, woken_for, cycles, irq_delay } =
            snapshot;
        (self.r, self.sreg, self.sp, self.pc) = (r, sreg, sp, pc);
        (self.eind, self.rampz) = (eind, rampz);
        (self.sleeping, self.woken_for) = (sleeping, woken_for);
        (self.cycles, self.irq_delay) = (cycles, irq_delay);
    }

    pub fn flag(&self, mask: u8) -> bool {
        self.sreg & mask != 0
    }

    /// Execute one instruction and return how many cycles it took.
    ///
    /// On a fault the program counter is left pointing at the faulting
    /// instruction. Other state may be partly updated.
    pub fn step<B: Bus>(&mut self, bus: &mut B) -> Result<Cycles, B::Error> {
        let at = self.pc;
        let op = bus.fetch(at)?;
        self.pc = (at + 1) & self.config.pc_mask;
        // Loads and stores take two cycles and touch memory in the second.
        // The one-cycle I/O instructions override this.
        self.access_cycle = 1;
        let interrupts_were_enabled = self.flag(flag::I);
        let result = self.exec(bus, op, at);
        if result.is_err() {
            self.pc = at;
        }
        self.irq_delay = (self.flag(flag::I) && !interrupts_were_enabled) || op == RETI;
        result
    }

    /// Whether an interrupt may be taken before the next instruction.
    pub fn can_interrupt(&self) -> bool {
        self.flag(flag::I) && !self.irq_delay
    }

    /// Enter an interrupt handler: push the return address, disable
    /// interrupts and jump to the vector. Returns the cycles taken.
    ///
    /// DS40002061B section 7.7.1: four cycles with a two-byte program
    /// counter. DS40002211A section 7.8.1: five with a three-byte one.
    pub fn interrupt<B: Bus>(&mut self, bus: &mut B, vector_addr: u32) -> Result<Cycles, B::Error> {
        self.access_cycle = 1;
        self.pc_push(bus)?;
        self.sreg &= !flag::I;
        self.pc = vector_addr & self.config.pc_mask;
        (self.sleeping, self.asleep) = (false, None);
        Ok(self.interrupt_cycles())
    }

    /// The cycles an interrupt's response takes. The same again pass when
    /// it wakes the CPU from sleep: four in DS40002061B section 7.7.1, five
    /// in DS40002211A section 7.8.1.
    pub fn interrupt_cycles(&self) -> Cycles {
        self.with_pc_bytes(4)
    }

    /// The cycles of an instruction that moves the program counter to or
    /// from the stack, which take one more with a three-byte program
    /// counter. DS40002198B gives both, in its 16-bit and 22-bit PC columns.
    fn with_pc_bytes(&self, cycles: Cycles) -> Cycles {
        if self.config.three_byte_pc { cycles + 1 } else { cycles }
    }

    #[expect(clippy::too_many_lines, reason = "one match over the AVR opcodes")]
    fn exec<B: Bus>(&mut self, bus: &mut B, op: u16, at: u32) -> Result<Cycles, B::Error> {
        let invalid = || ComponentFault::InvalidOpcode { pc: at, opcode: u32::from(op) };
        // Common operand fields.
        let d = usize::from((op >> 4) & 0x1F);
        let r = usize::from((op & 0x0F) | ((op >> 5) & 0x10));
        let dh = usize::from(16 + ((op >> 4) & 0x0F));
        let k = (((op >> 4) & 0xF0) | (op & 0x0F)) as u8;

        match op >> 12 {
            0x0 => match (op >> 8) & 0xF {
                0x0 => {
                    if op == 0 {
                        Ok(1) // NOP
                    } else {
                        Err(invalid().into())
                    }
                }
                0x1 => {
                    // MOVW
                    let d = usize::from((op >> 4) & 0xF) * 2;
                    let r = usize::from(op & 0xF) * 2;
                    self.r[d] = self.r[r];
                    self.r[d + 1] = self.r[r + 1];
                    Ok(1)
                }
                0x2 | 0x3 if !self.config.multiply => Err(invalid().into()),
                0x2 => {
                    // MULS
                    let a = i32::from(self.r[dh] as i8);
                    let b = i32::from(self.r[usize::from(16 + (op & 0xF))] as i8);
                    self.mul_result((a * b) as u16, false);
                    Ok(2)
                }
                0x3 => {
                    // MULSU, FMUL, FMULS, FMULSU
                    let a = self.r[usize::from(16 + ((op >> 4) & 7))];
                    let b = self.r[usize::from(16 + (op & 7))];
                    let fractional = op & 0x88 != 0;
                    let (a_signed, b_signed) = match (op & 0x80 != 0, op & 0x08 != 0) {
                        #[expect(
                            clippy::match_same_arms,
                            reason = "one arm per instruction, as named"
                        )]
                        (false, false) => (true, false), // MULSU
                        (false, true) => (false, false), // FMUL
                        (true, false) => (true, true),   // FMULS
                        (true, true) => (true, false),   // FMULSU
                    };
                    let a = if a_signed { i32::from(a as i8) } else { i32::from(a) };
                    let b = if b_signed { i32::from(b as i8) } else { i32::from(b) };
                    self.mul_result((a * b) as u16, fractional);
                    Ok(2)
                }
                0x4..=0x7 => {
                    // CPC
                    self.sub8(self.r[d], self.r[r], true);
                    Ok(1)
                }
                0x8..=0xB => {
                    // SBC
                    self.r[d] = self.sub8(self.r[d], self.r[r], true);
                    Ok(1)
                }
                _ => {
                    // ADD
                    self.r[d] = self.add8(self.r[d], self.r[r], false);
                    Ok(1)
                }
            },
            0x1 => match (op >> 10) & 3 {
                0 => {
                    // CPSE
                    if self.r[d] == self.r[r] { self.skip(bus) } else { Ok(1) }
                }
                1 => {
                    // CP
                    self.sub8(self.r[d], self.r[r], false);
                    Ok(1)
                }
                2 => {
                    // SUB
                    self.r[d] = self.sub8(self.r[d], self.r[r], false);
                    Ok(1)
                }
                _ => {
                    // ADC
                    self.r[d] = self.add8(self.r[d], self.r[r], true);
                    Ok(1)
                }
            },
            0x2 => {
                match (op >> 10) & 3 {
                    0 => self.r[d] = self.logic(self.r[d] & self.r[r]), // AND
                    1 => self.r[d] = self.logic(self.r[d] ^ self.r[r]), // EOR
                    2 => self.r[d] = self.logic(self.r[d] | self.r[r]), // OR
                    _ => self.r[d] = self.r[r],                         // MOV
                }
                Ok(1)
            }
            0x3 => {
                // CPI
                self.sub8(self.r[dh], k, false);
                Ok(1)
            }
            0x4 => {
                // SBCI
                self.r[dh] = self.sub8(self.r[dh], k, true);
                Ok(1)
            }
            0x5 => {
                // SUBI
                self.r[dh] = self.sub8(self.r[dh], k, false);
                Ok(1)
            }
            0x6 => {
                // ORI
                self.r[dh] = self.logic(self.r[dh] | k);
                Ok(1)
            }
            0x7 => {
                // ANDI
                self.r[dh] = self.logic(self.r[dh] & k);
                Ok(1)
            }
            0x8 | 0xA => {
                // LDD / STD with displacement (q = 0 is plain LD / ST via Y or
                // Z)
                let q = (op & 0x07) | ((op >> 7) & 0x18) | ((op >> 8) & 0x20);
                let base = if op & 0x08 != 0 { Y } else { Z };
                let addr = self.reg16(base).wrapping_add(q);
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
                    self.io_write(bus, addr, self.r[d])?; // OUT
                } else {
                    self.r[d] = self.io_read(bus, addr)?; // IN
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
            0xE => {
                // LDI
                self.r[dh] = k;
                Ok(1)
            }
            _ => {
                let bit = 1u8 << (op & 7);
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
                    4 => {
                        // BLD
                        if self.flag(flag::T) {
                            self.r[d] |= bit;
                        } else {
                            self.r[d] &= !bit;
                        }
                        Ok(1)
                    }
                    5 => {
                        // BST
                        self.flag_set(flag::T, self.r[d] & bit != 0);
                        Ok(1)
                    }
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
        let d = usize::from((op >> 4) & 0x1F);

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
                0x0 => {
                    // COM
                    let res = !self.r[d];
                    self.r[d] = res;
                    self.update(FLAGS_SHIFT, true, res, false, false);
                    Ok(1)
                }
                0x1 => {
                    // NEG
                    let a = self.r[d];
                    let res = 0u8.wrapping_sub(a);
                    self.r[d] = res;
                    self.update(FLAGS_ARITH, res != 0, res, res == 0x80, (res | a) & 0x08 != 0);
                    Ok(1)
                }
                0x2 => {
                    // SWAP
                    self.r[d] = self.r[d].rotate_left(4);
                    Ok(1)
                }
                0x3 => {
                    // INC
                    let res = self.r[d].wrapping_add(1);
                    self.r[d] = res;
                    self.update(FLAGS_LOGIC, false, res, res == 0x80, false);
                    Ok(1)
                }
                0x5 => {
                    // ASR
                    let a = self.r[d];
                    self.r[d] = self.shift_result(a, (a >> 1) | (a & 0x80));
                    Ok(1)
                }
                0x6 => {
                    // LSR
                    let a = self.r[d];
                    self.r[d] = self.shift_result(a, a >> 1);
                    Ok(1)
                }
                0x7 => {
                    // ROR
                    let a = self.r[d];
                    let carry_in = if self.flag(flag::C) { 0x80 } else { 0 };
                    self.r[d] = self.shift_result(a, (a >> 1) | carry_in);
                    Ok(1)
                }
                0xA => {
                    // DEC
                    let res = self.r[d].wrapping_sub(1);
                    self.r[d] = res;
                    self.update(FLAGS_LOGIC, false, res, res == 0x7F, false);
                    Ok(1)
                }
                0x8 if op & 0x0100 == 0 => {
                    // BSET / BCLR
                    let bit = 1u8 << ((op >> 4) & 7);
                    self.flag_set(bit, op & 0x80 == 0);
                    Ok(1)
                }
                0x8 => match op {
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
                _ => Err(invalid().into()),
            },
            0x6 | 0x7 => {
                // ADIW / SBIW
                let d = usize::from(24 + ((op >> 4) & 3) * 2);
                let k = ((op >> 2) & 0x30) | (op & 0x0F);
                let a = self.reg16(d);
                let (res, carry, overflow);
                if op & 0x0100 == 0 {
                    res = a.wrapping_add(k);
                    overflow = !a & res & 0x8000 != 0;
                    carry = !res & a & 0x8000 != 0;
                } else {
                    res = a.wrapping_sub(k);
                    overflow = a & !res & 0x8000 != 0;
                    carry = res & !a & 0x8000 != 0;
                }
                self.reg16_set(d, res);
                self.bits_update(FLAGS_SHIFT, carry, res == 0, res & 0x8000 != 0, overflow, false);
                Ok(2)
            }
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
            _ => {
                // MUL
                let r = usize::from((op & 0x0F) | ((op >> 5) & 0x10));
                let product = u16::from(self.r[d]) * u16::from(self.r[r]);
                self.mul_result(product, false);
                Ok(2)
            }
        }
    }

    // ---- flags ----

    fn flag_set(&mut self, mask: u8, value: bool) {
        if value {
            self.sreg |= mask;
        } else {
            self.sreg &= !mask;
        }
    }

    /// Update the flags in `mask`. N and Z come from the 8-bit result.
    fn update(&mut self, mask: u8, c: bool, res: u8, v: bool, h: bool) {
        self.bits_update(mask, c, res == 0, res & 0x80 != 0, v, h);
    }

    fn bits_update(&mut self, mask: u8, c: bool, z: bool, n: bool, v: bool, h: bool) {
        let bits = u8::from(c)
            | u8::from(z) << 1
            | u8::from(n) << 2
            | u8::from(v) << 3
            | u8::from(n ^ v) << 4
            | u8::from(h) << 5;
        self.sreg = (self.sreg & !mask) | (bits & mask);
    }

    /// ADD and ADC.
    fn add8(&mut self, a: u8, b: u8, with_carry: bool) -> u8 {
        let carry_in = u8::from(with_carry && self.flag(flag::C));
        let res = a.wrapping_add(b).wrapping_add(carry_in);
        let carries = (a & b) | (b & !res) | (!res & a);
        let overflow = (a & b & !res) | (!a & !b & res);
        self.update(
            FLAGS_ARITH,
            carries & 0x80 != 0,
            res,
            overflow & 0x80 != 0,
            carries & 0x08 != 0,
        );
        res
    }

    /// SUB, SUBI, CP and CPI, and with `with_carry` SBC, SBCI and CPC.
    ///
    /// The carry variants also chain the zero flag: Z stays set only if it was
    /// set before, so that a multi-byte compare tests the whole value.
    fn sub8(&mut self, a: u8, b: u8, with_carry: bool) -> u8 {
        let carry_in = u8::from(with_carry && self.flag(flag::C));
        let res = a.wrapping_sub(b).wrapping_sub(carry_in);
        let borrows = (!a & b) | (b & res) | (res & !a);
        let overflow = (a & !b & !res) | (!a & b & res);
        let zero = res == 0 && (!with_carry || self.flag(flag::Z));
        self.bits_update(
            FLAGS_ARITH,
            borrows & 0x80 != 0,
            zero,
            res & 0x80 != 0,
            overflow & 0x80 != 0,
            borrows & 0x08 != 0,
        );
        res
    }

    /// AND, OR, EOR and their immediate forms.
    fn logic(&mut self, res: u8) -> u8 {
        self.update(FLAGS_LOGIC, false, res, false, false);
        res
    }

    /// ASR, LSR and ROR: carry is the bit shifted out, and V = N xor C.
    fn shift_result(&mut self, a: u8, res: u8) -> u8 {
        let carry = a & 1 != 0;
        let negative = res & 0x80 != 0;
        self.update(FLAGS_SHIFT, carry, res, negative ^ carry, false);
        res
    }

    fn mul_result(&mut self, product: u16, fractional: bool) {
        let res = if fractional { product << 1 } else { product };
        self.r[0] = res as u8;
        self.r[1] = (res >> 8) as u8;
        self.bits_update(FLAGS_MUL, product & 0x8000 != 0, res == 0, false, false, false);
    }

    // ---- registers and memory ----

    pub fn reg16(&self, low: usize) -> u16 {
        u16::from_le_bytes([self.r[low], self.r[low + 1]])
    }

    pub fn reg16_set(&mut self, low: usize, value: u16) {
        [self.r[low], self.r[low + 1]] = value.to_le_bytes();
    }

    /// Read data memory through the data space, including the registers
    /// that live inside the core.
    pub fn read<B: Bus>(&mut self, bus: &mut B, addr: u16) -> Result<u8, B::Error> {
        bus.data_space(addr, None, self.access_cycle)?;
        self.io_read(bus, addr)
    }

    /// Write data memory through the data space, including the registers
    /// that live inside the core.
    pub fn write<B: Bus>(&mut self, bus: &mut B, addr: u16, value: u8) -> Result<(), B::Error> {
        bus.data_space(addr, Some(value), self.access_cycle)?;
        self.io_write(bus, addr, value)
    }

    /// Read data memory as IN does, which is not an access through the
    /// data space: [`Bus::data_space`].
    fn io_read<B: Bus>(&mut self, bus: &mut B, addr: u16) -> Result<u8, B::Error> {
        match addr {
            0..=31 => Ok(self.r[usize::from(addr)]),
            SPL => Ok(self.sp as u8),
            SPH if self.config.sph => Ok((self.sp >> 8) as u8),
            SREG => Ok(self.sreg),
            EIND if self.config.eind_mask != 0 => Ok(self.eind),
            RAMPZ if self.config.rampz_mask != 0 => Ok(self.rampz),
            _ => bus.read(addr, self.access_cycle),
        }
    }

    /// Write data memory as OUT does: [`Cpu::io_read`].
    fn io_write<B: Bus>(&mut self, bus: &mut B, addr: u16, value: u8) -> Result<(), B::Error> {
        match addr {
            0..=31 => self.r[usize::from(addr)] = value,
            SPL => self.sp = (self.sp & 0xFF00) | u16::from(value),
            SPH if self.config.sph => self.sp = (self.sp & 0x00FF) | (u16::from(value) << 8),
            SREG => self.sreg = value,
            // DS40002211A section 7.6.2: the bits that do not exist read as
            // zero.
            EIND if self.config.eind_mask != 0 => self.eind = value & self.config.eind_mask,
            // DS40002211A section 7.6.1: the same for RAMPZ.
            RAMPZ if self.config.rampz_mask != 0 => self.rampz = value & self.config.rampz_mask,
            _ => return bus.write(addr, value, self.access_cycle),
        }
        Ok(())
    }

    fn load_post_inc<B: Bus>(&mut self, bus: &mut B, ptr: usize) -> Result<u8, B::Error> {
        let addr = self.reg16(ptr);
        let value = self.read(bus, addr)?;
        self.reg16_set(ptr, addr.wrapping_add(1));
        Ok(value)
    }

    fn load_pre_dec<B: Bus>(&mut self, bus: &mut B, ptr: usize) -> Result<u8, B::Error> {
        let addr = self.reg16(ptr).wrapping_sub(1);
        self.reg16_set(ptr, addr);
        self.read(bus, addr)
    }

    fn store_post_inc<B: Bus>(
        &mut self,
        bus: &mut B,
        ptr: usize,
        value: u8,
    ) -> Result<(), B::Error> {
        let addr = self.reg16(ptr);
        self.write(bus, addr, value)?;
        self.reg16_set(ptr, addr.wrapping_add(1));
        Ok(())
    }

    fn store_pre_dec<B: Bus>(
        &mut self,
        bus: &mut B,
        ptr: usize,
        value: u8,
    ) -> Result<(), B::Error> {
        let addr = self.reg16(ptr).wrapping_sub(1);
        self.reg16_set(ptr, addr);
        self.write(bus, addr, value)
    }

    /// Report a stack outside SRAM if any of `addrs`, the stack bytes an
    /// instruction reaches, is below it. The stack pointer "must be set to
    /// point above start of the SRAM" (DS40002061B section 7.5). The
    /// instruction then goes on: what it reaches is what hardware reaches.
    fn stack_check<B: Bus>(&self, bus: &mut B, addrs: &[u16]) -> Result<(), B::Error> {
        if addrs.iter().any(|&addr| addr < self.config.ram_start) {
            bus.report(FindingKind::StackOutsideRam, self.access_cycle)?;
        }
        Ok(())
    }

    fn push<B: Bus>(&mut self, bus: &mut B, value: u8) -> Result<(), B::Error> {
        self.stack_check(bus, &[self.sp])?;
        self.push_unchecked(bus, value)
    }

    fn push_unchecked<B: Bus>(&mut self, bus: &mut B, value: u8) -> Result<(), B::Error> {
        self.write(bus, self.sp, value)?;
        self.sp = self.sp.wrapping_sub(1);
        Ok(())
    }

    fn pop<B: Bus>(&mut self, bus: &mut B) -> Result<u8, B::Error> {
        self.stack_check(bus, &[self.sp.wrapping_add(1)])?;
        self.pop_unchecked(bus)
    }

    fn pop_unchecked<B: Bus>(&mut self, bus: &mut B) -> Result<u8, B::Error> {
        self.sp = self.sp.wrapping_add(1);
        self.read(bus, self.sp)
    }

    /// How many bytes of the stack the program counter takes.
    fn pc_bytes(&self) -> usize {
        if self.config.three_byte_pc { 3 } else { 2 }
    }

    /// Push the current program counter (the return address), low byte first.
    fn pc_push<B: Bus>(&mut self, bus: &mut B) -> Result<(), B::Error> {
        let bytes = self.pc_bytes();
        let reached = [0, 1, 2].map(|i| self.sp.wrapping_sub(i));
        self.stack_check(bus, &reached[..bytes])?;
        for byte in &self.pc.to_le_bytes()[..bytes] {
            self.push_unchecked(bus, *byte)?;
        }
        Ok(())
    }

    /// Pop the return address that [`Cpu::pc_push`] pushed.
    fn pc_pop<B: Bus>(&mut self, bus: &mut B) -> Result<u32, B::Error> {
        let bytes = self.pc_bytes();
        let reached = [1, 2, 3].map(|i| self.sp.wrapping_add(i));
        self.stack_check(bus, &reached[..bytes])?;
        let mut pc = 0;
        for _ in 0..bytes {
            pc = (pc << 8) | u32::from(self.pop_unchecked(bus)?);
        }
        Ok(pc & self.config.pc_mask)
    }

    // ---- program memory and control flow ----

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

    /// Target of a relative jump, measured from the following instruction.
    fn relative(&self, offset: i32) -> u32 {
        self.pc.wrapping_add_signed(offset) & self.config.pc_mask
    }

    /// Skip the next instruction, which may be one or two words long.
    fn skip<B: Bus>(&mut self, bus: &mut B) -> Result<Cycles, B::Error> {
        let next = bus.fetch(self.pc)?;
        let words = if is_two_word(next) { 2 } else { 1 };
        self.pc = (self.pc + words) & self.config.pc_mask;
        Ok(1 + words as Cycles)
    }
}

/// LDS, STS, JMP and CALL take a second word.
fn is_two_word(op: u16) -> bool {
    op & 0xFC0F == 0x9000 || op & 0xFE0C == 0x940C
}

/// What a load whose low opcode nibble is `kind` does into r`d`, if the
/// result is undefined: one through a pointer that it also increments or
/// decrements, into a byte of that pointer.
///
/// DS40002198B sections 6.66, 6.67 and 6.68 (LD through X, Y and Z) and
/// 6.72.1 (LPM): "The result of these combinations is undefined". Section
/// 6.53.1 says the same of ELPM, which the core checks where it has ELPM.
fn undefined_load(kind: u16, d: usize) -> Option<&'static str> {
    let (pointer, what) = match kind {
        0x1 | 0x2 => (Z, "LD r30 or r31 through Z+ or -Z"),
        0x5 => (Z, "LPM r30, Z+ or LPM r31, Z+"),
        0x9 | 0xA => (Y, "LD r28 or r29 through Y+ or -Y"),
        0xD | 0xE => (X, "LD r26 or r27 through X+ or -X"),
        _ => return None,
    };
    (d == pointer || d == pointer + 1).then_some(what)
}

/// What a store whose low opcode nibble is `kind` does from r`d`, if the
/// result is undefined: [`undefined_load`] for stores.
///
/// DS40002198B sections 6.114, 6.115 and 6.116 (ST through X, Y and Z):
/// "The result of these combinations is undefined".
fn undefined_store(kind: u16, d: usize) -> Option<&'static str> {
    let (pointer, what) = match kind {
        0x1 | 0x2 => (Z, "ST r30 or r31 through Z+ or -Z"),
        0x9 | 0xA => (Y, "ST r28 or r29 through Y+ or -Y"),
        0xD | 0xE => (X, "ST r26 or r27 through X+ or -X"),
        _ => return None,
    };
    (d == pointer || d == pointer + 1).then_some(what)
}

fn sign_extend(value: u16, bits: u32) -> i32 {
    let sign = 1i32 << (bits - 1);
    (i32::from(value) ^ sign) - sign
}
