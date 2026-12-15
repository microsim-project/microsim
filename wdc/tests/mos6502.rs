//! The core against the `mos6502` crate's W65C02S: for each opcode, the
//! same instructions from the same random registers and memory, compared
//! by the registers, the memory written and the cycles taken.
//!
//! `mos6502` is a witness, not hardware. It runs a whole instruction at a
//! time, so the bus cycles are not compared. Where it disagrees with the
//! W65C02S datasheet, [`DISAGREEMENTS`] says why.

use std::collections::{BTreeMap, BTreeSet};

use microsim_core::Fault;
use microsim_wdc::{Answer, Bus, Cpu, Inputs, Registers, Step};
use mos6502::cpu::CPU;
use mos6502::instruction::W65C02S;
use mos6502::registers::{StackPointer, Status};

/// Instructions run from random states, for each opcode.
const CASES: u64 = 2_000;

/// BBR and BBS, which mos6502 gives five cycles whether they branch or not.
const BIT_BRANCH: &str = "BBR and BBS take five cycles, one more if they branch and another if to \
    another page, as SingleStepTests has them. The W65C02S datasheet of 2022-04-08 gives no \
    cycles for them. mos6502 gives five whether they branch or not";

/// ASL, LSR, ROL, ROR, INC and DEC a,x, which mos6502 gives a cycle more.
const MODIFY_INDEXED: &str = "the W65C02S datasheet of 2022-04-08, table 4-1, gives a \
    read-modify-write a,x six cycles, one more if the sum crosses a page. The core takes seven \
    for INC and DEC, as SingleStepTests has them. mos6502 takes one more: always for ASL, \
    LSR, ROL and ROR, and for INC and DEC when the sum crosses a page";

/// ADC and SBC in decimal mode, on operands that are not BCD.
const DECIMAL: &str = "in decimal mode with operands that are not BCD, ADC's V and N and SBC's \
    result differ. The W65C02S datasheet of 2022-04-08 says nothing of such operands. The core \
    follows Bruce Clark's \"Decimal Mode\" tutorial for the 65C02, as SingleStepTests does";

/// The reserved NOPs 5C, DC and FC, which mos6502 gives a cycle more when
/// the sum crosses a page.
const RESERVED: &str = "the W65C02S datasheet of 2022-04-08, table 7-1, gives 5C eight cycles \
    and DC and FC four. mos6502 adds one if the sum crosses a page";

/// Opcodes `mos6502` and the core disagree on, and why. The core agrees
/// with the datasheet, or with SingleStepTests where the datasheet says
/// nothing, on each of them.
const DISAGREEMENTS: &[(u8, &str)] = &[
    (0x0F, BIT_BRANCH),
    (0x1E, MODIFY_INDEXED),
    (0x1F, BIT_BRANCH),
    (0x2F, BIT_BRANCH),
    (0x3E, MODIFY_INDEXED),
    (0x3F, BIT_BRANCH),
    (0x4F, BIT_BRANCH),
    (0x5C, RESERVED),
    (0x5E, MODIFY_INDEXED),
    (0x5F, BIT_BRANCH),
    (0x61, DECIMAL),
    (0x65, DECIMAL),
    (0x69, DECIMAL),
    (0x6D, DECIMAL),
    (0x6F, BIT_BRANCH),
    (0x71, DECIMAL),
    (0x72, DECIMAL),
    (0x75, DECIMAL),
    (0x79, DECIMAL),
    (0x7D, DECIMAL),
    (0x7E, MODIFY_INDEXED),
    (0x7F, BIT_BRANCH),
    (
        0x80,
        "the W65C02S datasheet of 2022-04-08, table 4-1, gives a branch two cycles, one more if \
         taken and another if to another page: three for BRA within a page. mos6502 gives it four",
    ),
    (0x8F, BIT_BRANCH),
    (0x9F, BIT_BRANCH),
    (0xAF, BIT_BRANCH),
    (0xBF, BIT_BRANCH),
    (0xCF, BIT_BRANCH),
    (0xDC, RESERVED),
    (0xDE, MODIFY_INDEXED),
    (0xDF, BIT_BRANCH),
    (0xE1, DECIMAL),
    (0xE5, DECIMAL),
    (0xE9, DECIMAL),
    (0xED, DECIMAL),
    (0xEF, BIT_BRANCH),
    (0xF1, DECIMAL),
    (0xF2, DECIMAL),
    (0xF5, DECIMAL),
    (0xF9, DECIMAL),
    (0xFC, RESERVED),
    (0xFD, DECIMAL),
    (0xFE, MODIFY_INDEXED),
    (0xFF, BIT_BRANCH),
];

/// Opcodes not compared, and why.
const SKIPPED: &[(u8, &str)] =
    &[(0xCB, "WAI waits for an interrupt"), (0xDB, "STP stops the core")];

/// A deterministic source of random numbers: xorshift64*.
struct Random(u64);

impl Random {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        self.0.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }

    fn byte(&mut self) -> u8 {
        self.next() as u8
    }
}

/// 64 KiB of RAM, holding a random byte at each address until written,
/// and the addresses written.
#[derive(Clone)]
struct Ram {
    seed: u64,
    written: BTreeMap<u16, u8>,
}

impl Ram {
    fn get(&self, addr: u16) -> u8 {
        let mut random =
            Random(self.seed ^ (u64::from(addr) + 1).wrapping_mul(0x9E37_79B9_7F4A_7C15));
        random.byte()
    }

    fn byte(&self, addr: u16) -> u8 {
        self.written.get(&addr).copied().unwrap_or_else(|| self.get(addr))
    }
}

impl Bus for Ram {
    fn read(&mut self, addr: u16) -> Result<Answer<u8>, Fault> {
        Ok(Answer::Now(self.byte(addr)))
    }

    fn write(&mut self, addr: u16, value: u8) -> Result<Answer<()>, Fault> {
        self.written.insert(addr, value);
        Ok(Answer::Now(()))
    }

    fn inputs(&mut self, _: u64) -> Inputs {
        Inputs::default()
    }
}

impl mos6502::memory::Bus for Ram {
    fn get_byte(&mut self, address: u16) -> u8 {
        self.byte(address)
    }

    fn set_byte(&mut self, address: u16, value: u8) {
        self.written.insert(address, value);
    }
}

/// What is wrong with the core's run of `opcode` from a state that `seed`
/// makes, as `mos6502` sees it, if anything.
fn check(opcode: u8, seed: u64) -> Option<String> {
    let mut random = Random(seed);
    let pc = random.next() as u16;
    let mut ram = Ram { seed: random.next(), written: BTreeMap::new() };
    ram.written.insert(pc, opcode);
    let registers = Registers {
        a: random.byte(),
        x: random.byte(),
        y: random.byte(),
        s: random.byte(),
        p: random.byte() | 0x30,
        pc,
    };

    let mut core = Cpu::with_registers(registers);
    let mut core_ram = ram.clone();
    let cycles = match core.step(&mut core_ram) {
        Ok(Step::Ran(cycles) | Step::Reserved { cycles, .. }) => cycles,
        Ok(step) => return Some(format!("the core stepped to {step:?}")),
        Err(fault) => return Some(format!("the core faulted: {fault}")),
    };

    let mut witness = CPU::new(ram, W65C02S);
    witness.registers.accumulator = registers.a;
    witness.registers.index_x = registers.x;
    witness.registers.index_y = registers.y;
    witness.registers.stack_pointer = StackPointer(registers.s);
    witness.registers.status = Status::from_bits_truncate(registers.p);
    witness.registers.program_counter = registers.pc;
    if !witness.single_step() {
        return Some("mos6502 ran no instruction".to_owned());
    }
    let theirs = &witness.registers;
    let want = Registers {
        a: theirs.accumulator,
        x: theirs.index_x,
        y: theirs.index_y,
        s: theirs.stack_pointer.0,
        p: theirs.status.bits() | 0x30,
        pc: theirs.program_counter,
    };

    let before = format!("from {registers:x?}");
    if core.registers() != want {
        return Some(format!("{before}: registers {:x?}, mos6502 {want:x?}", core.registers()));
    }
    let addrs: BTreeSet<u16> =
        core_ram.written.keys().chain(witness.memory.written.keys()).copied().collect();
    for addr in addrs {
        let (ours, theirs) = (core_ram.byte(addr), witness.memory.byte(addr));
        if ours != theirs {
            return Some(format!("{before}: {addr:#06x} holds {ours:#04x}, mos6502 {theirs:#04x}"));
        }
    }
    if u64::from(cycles) != witness.cycles {
        return Some(format!("{before}: {cycles} cycles, mos6502 {}", witness.cycles));
    }
    None
}

#[test]
fn every_opcode_agrees_with_mos6502() {
    let mut found = BTreeMap::new();
    for opcode in 0..=255u8 {
        if SKIPPED.iter().any(|&(skipped, _)| skipped == opcode) {
            continue;
        }
        let mut failed = 0;
        let mut first = None;
        for case in 0..CASES {
            let seed = (u64::from(opcode) << 32 | case).wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1;
            if let Some(why) = check(opcode, seed) {
                failed += 1;
                first.get_or_insert(why);
            }
        }
        if let Some(first) = first {
            found.insert(opcode, (failed, first));
        }
    }
    let mut report = String::new();
    for (opcode, (failed, first)) in &found {
        if let Some((_, why)) = DISAGREEMENTS.iter().find(|(known, _)| known == opcode) {
            eprintln!("{opcode:02x}: a known disagreement: {why}");
            continue;
        }
        report += &format!("{opcode:02x}: {failed} of {CASES} disagree, the first {first}\n");
    }
    assert!(report.is_empty(), "disagreements with mos6502:\n{report}");
    for (opcode, _) in DISAGREEMENTS {
        assert!(found.contains_key(opcode), "{opcode:02x} is listed as a disagreement, but agrees");
    }
}
