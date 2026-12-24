//! The core against the `w65c02s` crate, a cycle-accurate W65C02S that
//! solid65 compares other emulators with: for each opcode, the same
//! instructions from the same random registers and memory, compared by the
//! registers, the memory written and every bus cycle.
//!
//! `w65c02s` is a witness, not hardware. Where it disagrees with the
//! W65C02S datasheet, [`DISAGREEMENTS`] says why.

use microsim_wdc::Registers;
use w65c02s::{State, System, W65C02S};

use crate::witness;
use crate::witness::{Ram, run_core, state};

// Where the two disagree on the address of a cycle whose data is thrown away,
// the core follows SingleStepTests, which says its generator "conforms to
// all available documentation". w65c02s says that its bus traffic is "exactly
// the same as the real hardware" on its 65test suite, whose traces are not
// published. Neither is settled on hardware.
// TODO: settle the addresses of these cycles on a W65C02S.

/// zp,x, zp,y and (zp,x), with the reserved NOPs 54, D4 and F4.
const ZERO_PAGE_INDEXED: &str = "in the cycle that adds the index, the core reads the zero page \
    base, as SingleStepTests has it, and w65c02s the operand again";

/// Branches taken to another page.
const BRANCH: &str = "in the cycle that fixes a branch's page, the core reads the old page at \
    the target's low byte, as SingleStepTests has it, and w65c02s the PC again";

/// (zp),y across a page, and STA (zp),y always.
const INDIRECT_INDEXED: &str = "in the cycle that fixes (zp),y's page, the core reads the last \
    instruction byte, as table 7-1 of the W65C02S datasheet of 2022-04-08 and SingleStepTests \
    have it, and w65c02s the pointer's high byte again";

/// Writes to a,x and a,y, and INC and DEC a,x.
const INDEXED_WRITE: &str = "in the cycle that adds the index, the core reads the last \
    instruction byte, as table 7-1 of the W65C02S datasheet of 2022-04-08 and SingleStepTests \
    have it, and w65c02s the target address";

/// PLA, PLX and PLY.
const PULL: &str = "w65c02s leaves N and Z as they were. Table 6-4 of the W65C02S datasheet of \
    2022-04-08 has PLA, PLX and PLY set them";

/// ADC and SBC immediate in decimal mode.
const DECIMAL_IMMEDIATE: &str = "w65c02s takes no extra cycle. Table 7-1 of the W65C02S \
    datasheet of 2022-04-08 gives decimal mode one more cycle";

/// JMP (a).
const JUMP_INDIRECT: &str = "JMP (a)'s extra cycle comes after the pointer in the core, which \
    reads the pointer's high byte again, as SingleStepTests has it, and before it in w65c02s, \
    which reads the last instruction byte again";

/// JMP (a,x).
const JUMP_INDEXED_INDIRECT: &str = "in the cycle that adds X, the core reads the operand's low \
    byte again, as SingleStepTests has it, and w65c02s its high byte";

/// The reserved NOPs 5C, DC and FC.
const RESERVED: &str = "after the operand, the core reads the last instruction byte again in \
    each cycle, as SingleStepTests has it, and w65c02s reads other addresses. Table 7-1 of the \
    W65C02S datasheet of 2022-04-08 gives the cycles and not the addresses";

/// Opcodes `w65c02s` and the core disagree on, and why.
const DISAGREEMENTS: &[(u8, &str)] = &[
    (0x01, ZERO_PAGE_INDEXED),
    (0x10, BRANCH),
    (0x11, INDIRECT_INDEXED),
    (0x15, ZERO_PAGE_INDEXED),
    (0x16, ZERO_PAGE_INDEXED),
    (0x21, ZERO_PAGE_INDEXED),
    (0x30, BRANCH),
    (0x31, INDIRECT_INDEXED),
    (0x34, ZERO_PAGE_INDEXED),
    (0x35, ZERO_PAGE_INDEXED),
    (0x36, ZERO_PAGE_INDEXED),
    (0x41, ZERO_PAGE_INDEXED),
    (0x50, BRANCH),
    (0x51, INDIRECT_INDEXED),
    (0x54, ZERO_PAGE_INDEXED),
    (0x55, ZERO_PAGE_INDEXED),
    (0x56, ZERO_PAGE_INDEXED),
    (0x5C, RESERVED),
    (0x61, ZERO_PAGE_INDEXED),
    (0x68, PULL),
    (0x69, DECIMAL_IMMEDIATE),
    (0x6C, JUMP_INDIRECT),
    (0x70, BRANCH),
    (0x71, INDIRECT_INDEXED),
    (0x74, ZERO_PAGE_INDEXED),
    (0x75, ZERO_PAGE_INDEXED),
    (0x76, ZERO_PAGE_INDEXED),
    (0x7A, PULL),
    (0x7C, JUMP_INDEXED_INDIRECT),
    (0x80, BRANCH),
    (0x81, ZERO_PAGE_INDEXED),
    (0x90, BRANCH),
    (0x91, INDIRECT_INDEXED),
    (0x94, ZERO_PAGE_INDEXED),
    (0x95, ZERO_PAGE_INDEXED),
    (0x96, ZERO_PAGE_INDEXED),
    (0x99, INDEXED_WRITE),
    (0x9D, INDEXED_WRITE),
    (0x9E, INDEXED_WRITE),
    (0xA1, ZERO_PAGE_INDEXED),
    (0xB0, BRANCH),
    (0xB1, INDIRECT_INDEXED),
    (0xB4, ZERO_PAGE_INDEXED),
    (0xB5, ZERO_PAGE_INDEXED),
    (0xB6, ZERO_PAGE_INDEXED),
    (0xC1, ZERO_PAGE_INDEXED),
    (0xD0, BRANCH),
    (0xD1, INDIRECT_INDEXED),
    (0xD4, ZERO_PAGE_INDEXED),
    (0xD5, ZERO_PAGE_INDEXED),
    (0xD6, ZERO_PAGE_INDEXED),
    (0xDC, RESERVED),
    (0xDE, INDEXED_WRITE),
    (0xE1, ZERO_PAGE_INDEXED),
    (0xE9, DECIMAL_IMMEDIATE),
    (0xF0, BRANCH),
    (0xF1, INDIRECT_INDEXED),
    (0xF4, ZERO_PAGE_INDEXED),
    (0xF5, ZERO_PAGE_INDEXED),
    (0xF6, ZERO_PAGE_INDEXED),
    (0xFA, PULL),
    (0xFC, RESERVED),
    (0xFE, INDEXED_WRITE),
];

impl System for Ram {
    fn read(&mut self, _: &mut W65C02S, addr: u16) -> u8 {
        Ram::read(self, addr)
    }

    fn write(&mut self, _: &mut W65C02S, addr: u16, data: u8) {
        Ram::write(self, addr, data);
    }
}

/// A system for the reset sequence that comes before any instruction.
struct Nothing;

impl System for Nothing {
    fn read(&mut self, _: &mut W65C02S, _: u16) -> u8 {
        0
    }

    fn write(&mut self, _: &mut W65C02S, _: u16, _: u8) {}
}

/// What is wrong with the core's run of `opcode` from a state that `seed`
/// makes, as `w65c02s` sees it, if anything.
fn check(opcode: u8, seed: u64) -> Option<String> {
    let (registers, ram) = state(opcode, seed);
    let (ours, core_ram, cycles) = match run_core(registers, ram.clone()) {
        Ok(run) => run,
        Err(why) => return Some(why),
    };

    let mut witness = W65C02S::new();
    witness.step(&mut Nothing);
    witness.set_a(registers.a);
    witness.set_x(registers.x);
    witness.set_y(registers.y);
    witness.set_s(registers.s);
    witness.set_p(registers.p);
    witness.set_pc(registers.pc);
    let mut witness_ram = ram;
    if witness.step(&mut witness_ram) != State::Running {
        return Some(format!("w65c02s went to {:?}", witness.get_state()));
    }
    let want = Registers {
        a: witness.get_a(),
        x: witness.get_x(),
        y: witness.get_y(),
        s: witness.get_s(),
        p: witness.get_p() | 0x30,
        pc: witness.get_pc(),
    };

    let before = format!("from {registers:x?}");
    if core_ram.cycles != witness_ram.cycles {
        return Some(format!(
            "{before}: bus cycles {:x?}, w65c02s {:x?}",
            core_ram.cycles, witness_ram.cycles
        ));
    }
    if cycles as usize != core_ram.cycles.len() {
        return Some(format!("{before}: {cycles} cycles counted for {}", core_ram.cycles.len()));
    }
    if ours != want {
        return Some(format!("{before}: registers {ours:x?}, w65c02s {want:x?}"));
    }
    if let Some((addr, ours, theirs)) = core_ram.differs(&witness_ram) {
        return Some(format!("{before}: {addr:#06x} holds {ours:#04x}, w65c02s {theirs:#04x}"));
    }
    None
}

#[test]
fn every_opcode_agrees_with_w65c02s() {
    witness::compare("w65c02s", DISAGREEMENTS, check);
}
