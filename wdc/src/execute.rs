//! The instructions of the W65C02S, cycle by cycle.
//!
//! The datasheet (W65C02S datasheet of 2022-04-08) gives each instruction's
//! opcode and flags (table 6-4), each addressing mode's cycles (table 4-1)
//! and some of what happens in them (table 7-1, sections 3.5 and 3.11).
//! It does not give the address of each cycle. Those follow
//! SingleStepTests' wdc65c02 set, the witness for every bus cycle, which
//! `tests/single_step.rs` runs. Where the two disagree, the code says so.

use crate::Bus;
use crate::cpu::{Cpu, Done, IRQ_VECTOR, Mode, Stop, flag};

/// The addressing modes that reach memory. W65C02S datasheet of
/// 2022-04-08, section 4.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Am {
    /// `#`: the operand is the instruction's second byte.
    Imm,
    Zp,
    ZpX,
    ZpY,
    Abs,
    AbsX,
    AbsY,
    /// `(zp,x)`
    IndX,
    /// `(zp),y`
    IndY,
    /// `(zp)`
    Ind,
}

/// What an instruction does at its address, which decides its dummy
/// cycles.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Use {
    Read,
    Write,
    /// Read, modify and write back, as ASL and TSB do.
    Modify,
    /// INC and DEC, which take the extra cycle of an indexed address
    /// whether or not it crosses a page.
    IncDec,
}

/// The addressing mode of an instruction of the ORA, AND, EOR, ADC, STA,
/// LDA, CMP and SBC group, by the low five bits of its opcode: the columns
/// of the W65C02S datasheet of 2022-04-08, table 5-2.
fn group_mode(opcode: u8) -> Am {
    match opcode & 0x1F {
        0x01 => Am::IndX,
        0x05 => Am::Zp,
        0x09 => Am::Imm,
        0x0D => Am::Abs,
        0x11 => Am::IndY,
        0x12 => Am::Ind,
        0x15 => Am::ZpX,
        0x19 => Am::AbsY,
        _ => Am::AbsX,
    }
}

impl Cpu {
    /// Fetch and execute one instruction.
    #[expect(clippy::too_many_lines, reason = "one match over the W65C02S opcodes")]
    pub(crate) fn execute<B: Bus>(&mut self, bus: &mut B) -> Result<Done, Stop> {
        let opcode = self.fetch(bus)?;
        match opcode {
            // The ORA, AND, EOR, ADC, STA, LDA, CMP and SBC group.
            0x01 | 0x05 | 0x09 | 0x0D | 0x11 | 0x12 | 0x15 | 0x19 | 0x1D => {
                let (m, _) = self.load(bus, group_mode(opcode))?;
                let a = self.a()? | m;
                self.set_a(a);
                self.set_nz(a);
            }
            0x21 | 0x25 | 0x29 | 0x2D | 0x31 | 0x32 | 0x35 | 0x39 | 0x3D => {
                let (m, _) = self.load(bus, group_mode(opcode))?;
                let a = self.a()? & m;
                self.set_a(a);
                self.set_nz(a);
            }
            0x41 | 0x45 | 0x49 | 0x4D | 0x51 | 0x52 | 0x55 | 0x59 | 0x5D => {
                let (m, _) = self.load(bus, group_mode(opcode))?;
                let a = self.a()? ^ m;
                self.set_a(a);
                self.set_nz(a);
            }
            0x61 | 0x65 | 0x69 | 0x6D | 0x71 | 0x72 | 0x75 | 0x79 | 0x7D => {
                let (m, addr) = self.load(bus, group_mode(opcode))?;
                self.adc(bus, m, addr.unwrap_or(0x7F))?;
            }
            0x81 | 0x85 | 0x8D | 0x91 | 0x92 | 0x95 | 0x99 | 0x9D => {
                let a = self.a()?;
                self.store(bus, group_mode(opcode), a)?;
            }
            0xA1 | 0xA5 | 0xA9 | 0xAD | 0xB1 | 0xB2 | 0xB5 | 0xB9 | 0xBD => {
                let (m, _) = self.load(bus, group_mode(opcode))?;
                self.set_a(m);
                self.set_nz(m);
            }
            0xC1 | 0xC5 | 0xC9 | 0xCD | 0xD1 | 0xD2 | 0xD5 | 0xD9 | 0xDD => {
                let a = self.a()?;
                self.compare(bus, a, group_mode(opcode))?;
            }
            0xE1 | 0xE5 | 0xE9 | 0xED | 0xF1 | 0xF2 | 0xF5 | 0xF9 | 0xFD => {
                let (m, addr) = self.load(bus, group_mode(opcode))?;
                self.sbc(bus, m, addr.unwrap_or(0x0000))?;
            }

            // Shifts, rotates, increments and decrements.
            0x0A => self.modify_a(bus, Cpu::asl)?,
            0x06 => self.modify(bus, Am::Zp, Use::Modify, Cpu::asl)?,
            0x0E => self.modify(bus, Am::Abs, Use::Modify, Cpu::asl)?,
            0x16 => self.modify(bus, Am::ZpX, Use::Modify, Cpu::asl)?,
            0x1E => self.modify(bus, Am::AbsX, Use::Modify, Cpu::asl)?,
            0x2A => self.modify_a(bus, Cpu::rol)?,
            0x26 => self.modify(bus, Am::Zp, Use::Modify, Cpu::rol)?,
            0x2E => self.modify(bus, Am::Abs, Use::Modify, Cpu::rol)?,
            0x36 => self.modify(bus, Am::ZpX, Use::Modify, Cpu::rol)?,
            0x3E => self.modify(bus, Am::AbsX, Use::Modify, Cpu::rol)?,
            0x4A => self.modify_a(bus, Cpu::lsr)?,
            0x46 => self.modify(bus, Am::Zp, Use::Modify, Cpu::lsr)?,
            0x4E => self.modify(bus, Am::Abs, Use::Modify, Cpu::lsr)?,
            0x56 => self.modify(bus, Am::ZpX, Use::Modify, Cpu::lsr)?,
            0x5E => self.modify(bus, Am::AbsX, Use::Modify, Cpu::lsr)?,
            0x6A => self.modify_a(bus, Cpu::ror)?,
            0x66 => self.modify(bus, Am::Zp, Use::Modify, Cpu::ror)?,
            0x6E => self.modify(bus, Am::Abs, Use::Modify, Cpu::ror)?,
            0x76 => self.modify(bus, Am::ZpX, Use::Modify, Cpu::ror)?,
            0x7E => self.modify(bus, Am::AbsX, Use::Modify, Cpu::ror)?,
            0x1A => self.modify_a(bus, Cpu::inc)?,
            0xE6 => self.modify(bus, Am::Zp, Use::IncDec, Cpu::inc)?,
            0xEE => self.modify(bus, Am::Abs, Use::IncDec, Cpu::inc)?,
            0xF6 => self.modify(bus, Am::ZpX, Use::IncDec, Cpu::inc)?,
            0xFE => self.modify(bus, Am::AbsX, Use::IncDec, Cpu::inc)?,
            0x3A => self.modify_a(bus, Cpu::dec)?,
            0xC6 => self.modify(bus, Am::Zp, Use::IncDec, Cpu::dec)?,
            0xCE => self.modify(bus, Am::Abs, Use::IncDec, Cpu::dec)?,
            0xD6 => self.modify(bus, Am::ZpX, Use::IncDec, Cpu::dec)?,
            0xDE => self.modify(bus, Am::AbsX, Use::IncDec, Cpu::dec)?,

            // Test and set or reset bits.
            0x04 => self.modify(bus, Am::Zp, Use::Modify, Cpu::tsb)?,
            0x0C => self.modify(bus, Am::Abs, Use::Modify, Cpu::tsb)?,
            0x14 => self.modify(bus, Am::Zp, Use::Modify, Cpu::trb)?,
            0x1C => self.modify(bus, Am::Abs, Use::Modify, Cpu::trb)?,

            // RMB0 to RMB7 and SMB0 to SMB7: bit 7 of the opcode says
            // which, bits 6 to 4 the bit.
            0x07 | 0x17 | 0x27 | 0x37 | 0x47 | 0x57 | 0x67 | 0x77 => {
                let bit = 1 << (opcode >> 4);
                self.modify(bus, Am::Zp, Use::Modify, move |_, m| Ok(m & !bit))?;
            }
            0x87 | 0x97 | 0xA7 | 0xB7 | 0xC7 | 0xD7 | 0xE7 | 0xF7 => {
                let bit = 1 << ((opcode >> 4) & 7);
                self.modify(bus, Am::Zp, Use::Modify, move |_, m| Ok(m | bit))?;
            }

            // Loads and stores of X, Y and zero.
            0xA2 => self.load_x(bus, Am::Imm)?,
            0xA6 => self.load_x(bus, Am::Zp)?,
            0xAE => self.load_x(bus, Am::Abs)?,
            0xB6 => self.load_x(bus, Am::ZpY)?,
            0xBE => self.load_x(bus, Am::AbsY)?,
            0xA0 => self.load_y(bus, Am::Imm)?,
            0xA4 => self.load_y(bus, Am::Zp)?,
            0xAC => self.load_y(bus, Am::Abs)?,
            0xB4 => self.load_y(bus, Am::ZpX)?,
            0xBC => self.load_y(bus, Am::AbsX)?,
            0x86 => self.store_x(bus, Am::Zp)?,
            0x8E => self.store_x(bus, Am::Abs)?,
            0x96 => self.store_x(bus, Am::ZpY)?,
            0x84 => self.store_y(bus, Am::Zp)?,
            0x8C => self.store_y(bus, Am::Abs)?,
            0x94 => self.store_y(bus, Am::ZpX)?,
            0x64 => self.store(bus, Am::Zp, 0)?,
            0x74 => self.store(bus, Am::ZpX, 0)?,
            0x9C => self.store(bus, Am::Abs, 0)?,
            0x9E => self.store(bus, Am::AbsX, 0)?,

            // Comparisons of X and Y.
            0xE0 => self.compare_x(bus, Am::Imm)?,
            0xE4 => self.compare_x(bus, Am::Zp)?,
            0xEC => self.compare_x(bus, Am::Abs)?,
            0xC0 => self.compare_y(bus, Am::Imm)?,
            0xC4 => self.compare_y(bus, Am::Zp)?,
            0xCC => self.compare_y(bus, Am::Abs)?,

            // BIT.
            0x89 => self.bit(bus, Am::Imm)?,
            0x24 => self.bit(bus, Am::Zp)?,
            0x2C => self.bit(bus, Am::Abs)?,
            0x34 => self.bit(bus, Am::ZpX)?,
            0x3C => self.bit(bus, Am::AbsX)?,

            // Branches.
            0x10 => self.branch_if(bus, flag::N, false)?,
            0x30 => self.branch_if(bus, flag::N, true)?,
            0x50 => self.branch_if(bus, flag::V, false)?,
            0x70 => self.branch_if(bus, flag::V, true)?,
            0x90 => self.branch_if(bus, flag::C, false)?,
            0xB0 => self.branch_if(bus, flag::C, true)?,
            0xD0 => self.branch_if(bus, flag::Z, false)?,
            0xF0 => self.branch_if(bus, flag::Z, true)?,
            0x80 => self.branch(bus, true)?,
            // BBR0 to BBR7 and BBS0 to BBS7: bit 7 of the opcode says
            // which, bits 6 to 4 the bit.
            0x0F | 0x1F | 0x2F | 0x3F | 0x4F | 0x5F | 0x6F | 0x7F | 0x8F | 0x9F | 0xAF | 0xBF
            | 0xCF | 0xDF | 0xEF | 0xFF => self.branch_on_bit(bus, opcode)?,

            // Jumps, calls and returns.
            0x4C => self.st.pc = self.address(bus, Am::Abs, Use::Read)?,
            0x6C => {
                // JMP (a): the high byte of the target comes from the
                // address after the pointer, in the next page if need be,
                // which takes a cycle more than on the NMOS 6502. Table
                // 7-1. In that cycle the core reads where the NMOS 6502
                // takes the high byte from, the next address within the
                // pointer's page, as SingleStepTests has it.
                let pointer = self.address(bus, Am::Abs, Use::Read)?;
                let low = self.read(bus, pointer)?;
                let next = pointer.wrapping_add(1);
                self.discard(bus, (pointer & 0xFF00) | (next & 0x00FF))?;
                let high = self.read(bus, next)?;
                self.st.pc = u16::from_le_bytes([low, high]);
            }
            0x7C => {
                // JMP (a,x): the dummy cycle reads the address's low
                // byte again, as SingleStepTests has it.
                let low = self.fetch(bus)?;
                let high = self.fetch(bus)?;
                self.discard(bus, self.st.pc.wrapping_sub(2))?;
                let pointer = u16::from_le_bytes([low, high]).wrapping_add(u16::from(self.x()?));
                self.st.pc = self.read_word(bus, pointer)?;
            }
            0x20 => {
                // JSR pushes the address of its last byte, which it
                // reads last.
                let low = self.fetch(bus)?;
                let stack = self.stack()?;
                self.discard(bus, stack)?;
                let [pc_low, pc_high] = self.st.pc.to_le_bytes();
                self.push(bus, pc_high)?;
                self.push(bus, pc_low)?;
                let high = self.read(bus, self.st.pc)?;
                self.st.pc = u16::from_le_bytes([low, high]);
            }
            0x60 => {
                self.dummy(bus)?;
                let stack = self.stack()?;
                self.discard(bus, stack)?;
                let low = self.pull(bus)?;
                let high = self.pull(bus)?;
                let addr = u16::from_le_bytes([low, high]);
                self.discard(bus, addr)?;
                self.st.pc = addr.wrapping_add(1);
            }
            0x40 => {
                self.dummy(bus)?;
                let stack = self.stack()?;
                self.discard(bus, stack)?;
                let p = self.pull(bus)?;
                self.set_p(p);
                let low = self.pull(bus)?;
                let high = self.pull(bus)?;
                self.st.pc = u16::from_le_bytes([low, high]);
            }
            0x00 => {
                // BRK skips its second byte. Table 4-1, note 5.
                self.skip(bus)?;
                self.interrupt(bus, IRQ_VECTOR, true)?;
            }

            // The stack.
            0x48 => {
                let a = self.a()?;
                self.push_register(bus, a)?;
            }
            0xDA => {
                let x = self.x()?;
                self.push_register(bus, x)?;
            }
            0x5A => {
                let y = self.y()?;
                self.push_register(bus, y)?;
            }
            0x08 => {
                let p = self.pushed_p(true);
                self.push_register(bus, p)?;
            }
            0x68 => {
                let a = self.pull_register(bus)?;
                self.set_a(a);
                self.set_nz(a);
            }
            0xFA => {
                let x = self.pull_register(bus)?;
                self.set_x(x);
                self.set_nz(x);
            }
            0x7A => {
                let y = self.pull_register(bus)?;
                self.set_y(y);
                self.set_nz(y);
            }
            0x28 => {
                self.poll_i = Some(self.has(flag::I));
                let p = self.pull_register(bus)?;
                self.set_p(p);
            }

            // Flags.
            0x18 => self.implied(bus, |cpu| cpu.set_flag(flag::C, false))?,
            0x38 => self.implied(bus, |cpu| cpu.set_flag(flag::C, true))?,
            0xB8 => self.implied(bus, |cpu| cpu.set_flag(flag::V, false))?,
            0xD8 => self.implied(bus, |cpu| cpu.set_flag(flag::D, false))?,
            0xF8 => self.implied(bus, |cpu| cpu.set_flag(flag::D, true))?,
            0x58 | 0x78 => {
                self.poll_i = Some(self.has(flag::I));
                self.implied(bus, |cpu| cpu.set_flag(flag::I, opcode == 0x78))?;
            }

            // Transfers, increments and decrements of X and Y.
            0xAA => self.transfer(bus, |cpu| {
                let a = cpu.a()?;
                cpu.set_x(a);
                Ok(a)
            })?,
            0xA8 => self.transfer(bus, |cpu| {
                let a = cpu.a()?;
                cpu.set_y(a);
                Ok(a)
            })?,
            0x8A => self.transfer(bus, |cpu| {
                let x = cpu.x()?;
                cpu.set_a(x);
                Ok(x)
            })?,
            0x98 => self.transfer(bus, |cpu| {
                let y = cpu.y()?;
                cpu.set_a(y);
                Ok(y)
            })?,
            0xBA => self.transfer(bus, |cpu| {
                let s = cpu.s()?;
                cpu.set_x(s);
                Ok(s)
            })?,
            0x9A => {
                // TXS sets no flags.
                self.dummy(bus)?;
                let x = self.x()?;
                self.set_s(x);
            }
            0xE8 => self.transfer(bus, |cpu| {
                let x = cpu.x()?.wrapping_add(1);
                cpu.set_x(x);
                Ok(x)
            })?,
            0xCA => self.transfer(bus, |cpu| {
                let x = cpu.x()?.wrapping_sub(1);
                cpu.set_x(x);
                Ok(x)
            })?,
            0xC8 => self.transfer(bus, |cpu| {
                let y = cpu.y()?.wrapping_add(1);
                cpu.set_y(y);
                Ok(y)
            })?,
            0x88 => self.transfer(bus, |cpu| {
                let y = cpu.y()?.wrapping_sub(1);
                cpu.set_y(y);
                Ok(y)
            })?,

            0xEA => self.dummy(bus)?,

            // WAI and STP take the two cycles of an implied instruction,
            // table 4-1.
            // TODO: check their cycles on a W65C02S. Table 4-1 gives two
            // for the implied mode, and the datasheet nothing for them.
            0xCB => {
                self.dummy(bus)?;
                self.st.mode = Mode::Wait;
            }
            0xDB => {
                self.dummy(bus)?;
                self.st.mode = Mode::Stop;
            }

            reserved => {
                self.reserved(bus, reserved)?;
                return Ok(Done::Reserved(reserved));
            }
        }
        Ok(Done::Ran)
    }

    /// A reserved opcode, as the NOP of its length and cycles in the
    /// W65C02S datasheet of 2022-04-08, table 7-1. The addresses of its
    /// cycles follow SingleStepTests.
    fn reserved<B: Bus>(&mut self, bus: &mut B, opcode: u8) -> Result<(), Stop> {
        match opcode & 0x0F {
            // 02, 22, 42, 62, 82, C2 and E2: two bytes, two cycles.
            0x02 => {
                self.skip(bus)?;
            }
            // x3 and xB: one byte, one cycle.
            0x03 | 0x0B => {}
            // 44: two bytes, three cycles, reading the zero page.
            _ if opcode == 0x44 => {
                let zp = self.fetch(bus)?;
                self.discard(bus, u16::from(zp))?;
            }
            // 54, D4 and F4: two bytes, four cycles, reading the zero page
            // as zp,x. X need not be defined: what it reads is thrown away.
            0x04 => {
                let zp = self.fetch(bus)?;
                self.discard(bus, u16::from(zp))?;
                self.discard(bus, u16::from(zp.wrapping_add(self.st.x)))?;
            }
            // DC and FC: three bytes, four cycles. 5C: three bytes, eight
            // cycles. SingleStepTests reads the last byte of the instruction
            // again in every cycle after the third.
            //
            // For 5C, SingleStepTests has four cycles and the datasheet
            // eight. This follows the datasheet, reading the last byte in
            // the cycles SingleStepTests does not have.
            // TODO: check 5C's cycles on a W65C02S.
            _ => {
                self.skip(bus)?;
                self.skip(bus)?;
                let extra = if opcode == 0x5C { 5 } else { 1 };
                for _ in 0..extra {
                    self.discard(bus, self.st.pc.wrapping_sub(1))?;
                }
            }
        }
        Ok(())
    }

    // ---- addressing ----

    /// The address an instruction uses, with the dummy cycles of its mode.
    fn address<B: Bus>(&mut self, bus: &mut B, mode: Am, how: Use) -> Result<u16, Stop> {
        Ok(match mode {
            Am::Imm => unreachable!("an immediate operand has no address"),
            Am::Zp => u16::from(self.fetch(bus)?),
            Am::ZpX | Am::ZpY => {
                let zp = self.fetch(bus)?;
                let index = if mode == Am::ZpX { self.x()? } else { self.y()? };
                // While it adds the index, the core reads the base address.
                self.discard(bus, u16::from(zp))?;
                u16::from(zp.wrapping_add(index))
            }
            Am::Abs => {
                let low = self.fetch(bus)?;
                let high = self.fetch(bus)?;
                u16::from_le_bytes([low, high])
            }
            Am::AbsX | Am::AbsY => {
                let low = self.fetch(bus)?;
                let high = self.fetch(bus)?;
                let index = if mode == Am::AbsX { self.x()? } else { self.y()? };
                let base = u16::from_le_bytes([low, high]);
                self.indexed(bus, base, index, how)?
            }
            Am::IndX => {
                let zp = self.fetch(bus)?;
                let x = self.x()?;
                self.discard(bus, u16::from(zp))?;
                let pointer = zp.wrapping_add(x);
                self.read_pointer(bus, pointer)?
            }
            Am::IndY => {
                let zp = self.fetch(bus)?;
                let base = self.read_pointer(bus, zp)?;
                let y = self.y()?;
                self.indexed(bus, base, y, how)?
            }
            Am::Ind => {
                let zp = self.fetch(bus)?;
                self.read_pointer(bus, zp)?
            }
        })
    }

    /// `base + index`, after the extra cycle if it takes one. A read takes
    /// it when the sum crosses a page, table 4-1 note 1. A write and INC
    /// and DEC always take it, as do ASL, LSR, ROL, ROR, TRB and TSB when
    /// the sum crosses a page. The extra cycle reads the instruction's
    /// last byte, table 7-1.
    ///
    /// For INC and DEC a,x, table 7-1 says that a read-modify-write
    /// instruction with an absolute indexed address takes six cycles
    /// within a page, but SingleStepTests has seven for INC and DEC.
    /// This follows SingleStepTests.
    // TODO: check INC and DEC a,x within a page on a W65C02S.
    fn indexed<B: Bus>(
        &mut self,
        bus: &mut B,
        base: u16,
        index: u8,
        how: Use,
    ) -> Result<u16, Stop> {
        let addr = base.wrapping_add(u16::from(index));
        let crossed = (base ^ addr) & 0xFF00 != 0;
        let extra = match how {
            Use::Read | Use::Modify => crossed,
            Use::Write | Use::IncDec => true,
        };
        if extra {
            self.discard(bus, self.st.pc.wrapping_sub(1))?;
        }
        Ok(addr)
    }

    /// The word at `pointer` in the zero page, wrapping within it.
    fn read_pointer<B: Bus>(&mut self, bus: &mut B, pointer: u8) -> Result<u16, Stop> {
        let low = self.read(bus, u16::from(pointer))?;
        let high = self.read(bus, u16::from(pointer.wrapping_add(1)))?;
        Ok(u16::from_le_bytes([low, high]))
    }

    /// An instruction's operand, and its address if it has one.
    fn load<B: Bus>(&mut self, bus: &mut B, mode: Am) -> Result<(u8, Option<u16>), Stop> {
        if mode == Am::Imm {
            return Ok((self.fetch(bus)?, None));
        }
        let addr = self.address(bus, mode, Use::Read)?;
        Ok((self.read(bus, addr)?, Some(addr)))
    }

    fn store<B: Bus>(&mut self, bus: &mut B, mode: Am, value: u8) -> Result<(), Stop> {
        let addr = self.address(bus, mode, Use::Write)?;
        self.write(bus, addr, value)
    }

    /// A read-modify-write instruction on memory: it reads, reads again
    /// while it modifies, and writes. Table 7-1, "Two read and one write
    /// cycle", and section 3.5.
    fn modify<B: Bus>(
        &mut self,
        bus: &mut B,
        mode: Am,
        how: Use,
        change: impl FnOnce(&mut Cpu, u8) -> Result<u8, Stop>,
    ) -> Result<(), Stop> {
        let addr = self.address(bus, mode, how)?;
        let value = self.read(bus, addr)?;
        self.discard(bus, addr)?;
        let value = change(self, value)?;
        self.write(bus, addr, value)
    }

    /// A read-modify-write instruction on the accumulator.
    fn modify_a<B: Bus>(
        &mut self,
        bus: &mut B,
        change: impl FnOnce(&mut Cpu, u8) -> Result<u8, Stop>,
    ) -> Result<(), Stop> {
        self.dummy(bus)?;
        let a = self.a()?;
        let a = change(self, a)?;
        self.set_a(a);
        Ok(())
    }

    /// The second cycle of a one-byte instruction, which reads the next
    /// byte without taking it.
    fn dummy<B: Bus>(&mut self, bus: &mut B) -> Result<(), Stop> {
        self.discard(bus, self.st.pc)?;
        Ok(())
    }

    /// Fetch an instruction byte that does not matter, such as BRK's
    /// second, and throw it away.
    fn skip<B: Bus>(&mut self, bus: &mut B) -> Result<(), Stop> {
        self.discard(bus, self.st.pc)?;
        self.st.pc = self.st.pc.wrapping_add(1);
        Ok(())
    }

    fn implied<B: Bus>(&mut self, bus: &mut B, act: impl FnOnce(&mut Cpu)) -> Result<(), Stop> {
        self.dummy(bus)?;
        act(self);
        Ok(())
    }

    /// An implied instruction that sets N and Z from the value it gives.
    fn transfer<B: Bus>(
        &mut self,
        bus: &mut B,
        act: impl FnOnce(&mut Cpu) -> Result<u8, Stop>,
    ) -> Result<(), Stop> {
        self.dummy(bus)?;
        let value = act(self)?;
        self.set_nz(value);
        Ok(())
    }

    fn push_register<B: Bus>(&mut self, bus: &mut B, value: u8) -> Result<(), Stop> {
        self.dummy(bus)?;
        self.push(bus, value)
    }

    /// PLA, PLX, PLY and PLP: the cycle before the pull reads where S
    /// points.
    fn pull_register<B: Bus>(&mut self, bus: &mut B) -> Result<u8, Stop> {
        self.dummy(bus)?;
        let stack = self.stack()?;
        self.discard(bus, stack)?;
        self.pull(bus)
    }

    // ---- operations ----

    fn load_x<B: Bus>(&mut self, bus: &mut B, mode: Am) -> Result<(), Stop> {
        let (m, _) = self.load(bus, mode)?;
        self.set_x(m);
        self.set_nz(m);
        Ok(())
    }

    fn load_y<B: Bus>(&mut self, bus: &mut B, mode: Am) -> Result<(), Stop> {
        let (m, _) = self.load(bus, mode)?;
        self.set_y(m);
        self.set_nz(m);
        Ok(())
    }

    fn store_x<B: Bus>(&mut self, bus: &mut B, mode: Am) -> Result<(), Stop> {
        let x = self.x()?;
        self.store(bus, mode, x)
    }

    fn compare_x<B: Bus>(&mut self, bus: &mut B, mode: Am) -> Result<(), Stop> {
        let x = self.x()?;
        self.compare(bus, x, mode)
    }

    fn compare_y<B: Bus>(&mut self, bus: &mut B, mode: Am) -> Result<(), Stop> {
        let y = self.y()?;
        self.compare(bus, y, mode)
    }

    fn store_y<B: Bus>(&mut self, bus: &mut B, mode: Am) -> Result<(), Stop> {
        let y = self.y()?;
        self.store(bus, mode, y)
    }

    fn compare<B: Bus>(&mut self, bus: &mut B, register: u8, mode: Am) -> Result<(), Stop> {
        let (m, _) = self.load(bus, mode)?;
        self.set_flag(flag::C, register >= m);
        self.set_nz(register.wrapping_sub(m));
        Ok(())
    }

    /// BIT: Z from A and the operand, and N and V from the operand's bits 7
    /// and 6, except with an immediate operand.
    ///
    /// For BIT #, table 6-4 gives N and V from the operand as for the other
    /// modes, but SingleStepTests leaves them alone. This follows
    /// SingleStepTests.
    // TODO: check BIT # on a W65C02S.
    fn bit<B: Bus>(&mut self, bus: &mut B, mode: Am) -> Result<(), Stop> {
        let (m, _) = self.load(bus, mode)?;
        self.set_flag(flag::Z, self.a()? & m == 0);
        if mode != Am::Imm {
            self.set_flag(flag::N, m & 0x80 != 0);
            self.set_flag(flag::V, m & 0x40 != 0);
        }
        Ok(())
    }

    fn asl(&mut self, value: u8) -> Result<u8, Stop> {
        self.set_flag(flag::C, value & 0x80 != 0);
        let value = value << 1;
        self.set_nz(value);
        Ok(value)
    }

    fn lsr(&mut self, value: u8) -> Result<u8, Stop> {
        self.set_flag(flag::C, value & 1 != 0);
        let value = value >> 1;
        self.set_nz(value);
        Ok(value)
    }

    fn rol(&mut self, value: u8) -> Result<u8, Stop> {
        let carry = u8::from(self.flag(flag::C)?);
        self.set_flag(flag::C, value & 0x80 != 0);
        let value = value << 1 | carry;
        self.set_nz(value);
        Ok(value)
    }

    fn ror(&mut self, value: u8) -> Result<u8, Stop> {
        let carry = u8::from(self.flag(flag::C)?);
        self.set_flag(flag::C, value & 1 != 0);
        let value = value >> 1 | carry << 7;
        self.set_nz(value);
        Ok(value)
    }

    fn inc(&mut self, value: u8) -> Result<u8, Stop> {
        let value = value.wrapping_add(1);
        self.set_nz(value);
        Ok(value)
    }

    fn dec(&mut self, value: u8) -> Result<u8, Stop> {
        let value = value.wrapping_sub(1);
        self.set_nz(value);
        Ok(value)
    }

    /// TSB: Z from A and the operand, and the operand with A's bits set.
    fn tsb(&mut self, value: u8) -> Result<u8, Stop> {
        let a = self.a()?;
        self.set_flag(flag::Z, a & value == 0);
        Ok(value | a)
    }

    /// TRB: Z from A and the operand, and the operand with A's bits clear.
    fn trb(&mut self, value: u8) -> Result<u8, Stop> {
        let a = self.a()?;
        self.set_flag(flag::Z, a & value == 0);
        Ok(value & !a)
    }

    /// ADC. In decimal mode the flags are valid and it takes one cycle
    /// more, table 7-1. That cycle reads the operand's address again, or
    /// `extra` for an immediate operand: 0x007F, as SingleStepTests has it.
    ///
    /// The decimal result and flags follow sequences 1 and 2 of Bruce
    /// Clark's "Decimal Mode" tutorial (6502.org) for the 65C02, which
    /// SingleStepTests agrees with, invalid BCD included: C and the result
    /// from sequence 1, N and Z from the result, V from sequence 2.
    fn adc<B: Bus>(&mut self, bus: &mut B, m: u8, extra: u16) -> Result<(), Stop> {
        let a = self.a()?;
        let carry = u16::from(self.flag(flag::C)?);
        if !self.has(flag::D) {
            return self.add_binary(a, m, carry);
        }
        self.discard(bus, extra)?;
        let mut low = u16::from(a & 0x0F) + u16::from(m & 0x0F) + carry;
        if low >= 0x0A {
            low = ((low + 0x06) & 0x0F) + 0x10;
        }
        let signed = i16::from((a & 0xF0) as i8) + i16::from((m & 0xF0) as i8) + low as i16;
        let mut sum = u16::from(a & 0xF0) + u16::from(m & 0xF0) + low;
        if sum >= 0xA0 {
            sum += 0x60;
        }
        self.set_flag(flag::V, !(-128..=127).contains(&signed));
        self.set_flag(flag::C, sum >= 0x100);
        self.set_a(sum as u8);
        self.set_nz(sum as u8);
        Ok(())
    }

    /// SBC. In decimal mode it takes one cycle more, as ADC, which for an
    /// immediate operand reads 0x0000, as SingleStepTests has it.
    ///
    /// The decimal result follows sequence 4 of Bruce Clark's "Decimal
    /// Mode" tutorial for the 65C02. C and V are as in binary mode, and N
    /// and Z from the result.
    fn sbc<B: Bus>(&mut self, bus: &mut B, m: u8, extra: u16) -> Result<(), Stop> {
        let a = self.a()?;
        let carry = u16::from(self.flag(flag::C)?);
        if !self.has(flag::D) {
            return self.add_binary(a, !m, carry);
        }
        self.discard(bus, extra)?;
        self.add_binary(a, !m, carry)?;
        let borrow = 1 - carry as i16;
        let low = i16::from(a & 0x0F) - i16::from(m & 0x0F) - borrow;
        let mut result = i16::from(a) - i16::from(m) - borrow;
        if result < 0 {
            result -= 0x60;
        }
        if low < 0 {
            result -= 0x06;
        }
        self.set_a(result as u8);
        self.set_nz(result as u8);
        Ok(())
    }

    /// `a + m + carry` in binary, into A, with every flag.
    fn add_binary(&mut self, a: u8, m: u8, carry: u16) -> Result<(), Stop> {
        let sum = u16::from(a) + u16::from(m) + carry;
        let result = sum as u8;
        self.set_flag(flag::C, sum > 0xFF);
        self.set_flag(flag::V, (a ^ result) & (m ^ result) & 0x80 != 0);
        self.set_a(result);
        self.set_nz(result);
        Ok(())
    }

    // ---- branches ----

    fn branch_if<B: Bus>(&mut self, bus: &mut B, bit: u8, set: bool) -> Result<(), Stop> {
        let taken = self.flag(bit)? == set;
        self.branch(bus, taken)
    }

    /// A relative branch: two cycles, one more if taken, and one more if
    /// it goes to another page. Table 4-1 notes 1 and 2. The cycle for a
    /// taken branch reads the next instruction's address, and the one for
    /// another page reads the target's low byte in the old page, as
    /// SingleStepTests has it.
    fn branch<B: Bus>(&mut self, bus: &mut B, taken: bool) -> Result<(), Stop> {
        let offset = self.fetch(bus)? as i8;
        if !taken {
            return Ok(());
        }
        let pc = self.st.pc;
        let target = pc.wrapping_add(offset as u16);
        self.discard(bus, pc)?;
        if (pc ^ target) & 0xFF00 != 0 {
            self.discard(bus, (pc & 0xFF00) | (target & 0x00FF))?;
        }
        self.st.pc = target;
        Ok(())
    }

    /// BBR and BBS: they read the zero page byte twice and then the
    /// offset, and take a cycle more if they branch and another if to
    /// another page. Both extra cycles read the byte after the
    /// instruction, as SingleStepTests has it.
    fn branch_on_bit<B: Bus>(&mut self, bus: &mut B, opcode: u8) -> Result<(), Stop> {
        let zp = u16::from(self.fetch(bus)?);
        let value = self.read(bus, zp)?;
        self.discard(bus, zp)?;
        let offset = self.fetch(bus)? as i8;
        let bit = value & (1 << ((opcode >> 4) & 7)) != 0;
        if bit != (opcode & 0x80 != 0) {
            return Ok(());
        }
        let pc = self.st.pc;
        let target = pc.wrapping_add(offset as u16);
        self.discard(bus, pc)?;
        if (pc ^ target) & 0xFF00 != 0 {
            self.discard(bus, pc)?;
        }
        self.st.pc = target;
        Ok(())
    }
}
