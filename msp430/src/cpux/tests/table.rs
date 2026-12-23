//! The core against the cycles and lengths of SLAU445I section 4.5, from
//! the table in `slau445i.txt`, and against the instruction map of table
//! 4-20.

use crate::bare::{Machine, Stepped};
use crate::cpux::decode::{Instr, Word, decode, extended};
use crate::cpux::{Cpux, Registers};

/// Where each row's instruction runs from: RAM, so that symbolic mode's
/// operands are in RAM too.
const AT: u32 = 0x2000;

/// One instruction of the table.
#[derive(Debug)]
struct Row {
    cycles: u32,
    length: u32,
    words: Vec<u16>,
    asm: String,
}

impl Row {
    /// Whether the instruction loads the PC, so that its length does not
    /// show in where the PC ends up.
    fn branches(&self) -> bool {
        ["BR ", "CALL", "RET"].iter().any(|name| self.asm.starts_with(name))
            || self.asm.ends_with(",PC")
    }
}

fn rows() -> Vec<Row> {
    let rows: Vec<Row> = include_str!("slau445i.txt")
        .lines()
        .filter(|line| !line.is_empty() && !line.starts_with('#'))
        .map(|line| {
            let mut fields = line.split_whitespace().peekable();
            let cycles = fields.next().unwrap().parse().unwrap();
            let length = fields.next().unwrap().parse().unwrap();
            // As many words as the length: mnemonics such as ADDA are hex too.
            let words = fields.by_ref().take(length as usize);
            let words = words.map(|word| u16::from_str_radix(word, 16).unwrap()).collect();
            Row { cycles, length, words, asm: fields.collect::<Vec<_>>().join(" ") }
        })
        .collect();
    assert_eq!(rows.len(), 181, "the table has every row");
    rows
}

/// A machine with the row's instruction at [`AT`], and the registers it
/// uses pointing to RAM: R4 to R15 at 0300h, SP at 0400h.
fn machine(row: &Row) -> Machine<Cpux> {
    let mut machine = Machine::extended();
    for (n, word) in row.words.iter().enumerate() {
        let addr = AT + 2 * n as u32;
        for (k, byte) in word.to_le_bytes().into_iter().enumerate() {
            machine.mem.poke(addr + k as u32, byte);
        }
    }
    let mut r = [0x0300; 16];
    (r[0], r[1], r[2], r[3]) = (AT, 0x0400, 0, 0);
    machine.cpu.set_registers(Registers { r });
    machine
}

/// Every instruction in the tables takes the cycles they give, and is as
/// long as they say. SLAU445I section 4.5.2.7: "The number of CPU clock
/// cycles required for an MSP430X instruction depends on the instruction
/// format and the addressing modes used, not the instruction itself."
#[test]
fn every_instruction_takes_the_cycles_and_length_of_the_tables() {
    let mut wrong = Vec::new();
    for row in rows() {
        assert_eq!(row.words.len() as u32, row.length, "{}: its words", row.asm);
        let mut machine = machine(&row);
        let cycles = match machine.step() {
            Ok(Stepped::Cycles(n)) => n,
            other => {
                wrong.push(format!("{}: {other:?}", row.asm));
                continue;
            }
        };
        if cycles != row.cycles {
            wrong.push(format!("{}: {cycles} cycles, not {}", row.asm, row.cycles));
        }
        let pc = machine.cpu.registers().pc();
        if !row.branches() && pc != AT + 2 * row.length {
            wrong.push(format!("{}: the PC is {pc:#07x} after it", row.asm));
        }
    }
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}

/// Every word of the instruction map starts an instruction, and nothing
/// else does: the address instructions below 1000h, RRC, SWPB, RRA, SXT,
/// PUSH, CALL and RETI as for the MSP430 CPU, CALLA from 1340h to 13BFh
/// but for 13A0h to 13AFh, PUSHM and POPM from 1400h, the extension words
/// from 1800h, and the jumps and double-operand instructions from 2000h.
/// SLAU445I table 4-20 and section 4.6.1.
#[test]
fn only_the_words_of_the_instruction_map_decode() {
    let in_map = |word: u16| {
        matches!(
            word,
            0x0000..=0x0FFF     // MOVA, CMPA, ADDA, SUBA, RRCM, RRAM, RLAM, RRUM
            | 0x1000..=0x10BF   // RRC, RRC.B and SWPB
            | 0x1100..=0x11BF   // RRA, RRA.B and SXT
            | 0x1200..=0x12BF   // PUSH, PUSH.B and CALL
            | 0x1300            // RETI
            | 0x1340..=0x139F   // CALLA
            | 0x13B0..=0x13BF   // CALLA #imm20
            | 0x1400..=0xFFFF   // PUSHM, POPM, extension words, jumps and format I
        )
    };
    let wrong: Vec<String> = (0..=0xFFFF_u16)
        .filter(|&word| decode(word).is_some() != in_map(word))
        .map(|word| format!("{word:#06x}"))
        .collect();
    assert!(wrong.is_empty(), "{} words: {}", wrong.len(), wrong.join(" "));
}

/// An extension word extends the double-operand instructions and the
/// single-operand ones but CALL and RETI, and nothing else: no jump, no
/// address instruction, CALLA, PUSHM or POPM, and no other extension word.
/// SLAU445I sections 4.5.2.3 and 4.5.2.4.
#[test]
fn an_extension_word_extends_only_format_i_and_ii() {
    let extendable = |word: u16| match decode(word) {
        Some(Word::Instr(Instr::Base(instr))) => match instr {
            crate::decode::Instr::One { .. } => true,
            crate::decode::Instr::Two { op, .. } => {
                !matches!(op, crate::decode::Op2::Call | crate::decode::Op2::Reti)
            }
            crate::decode::Instr::Jump { .. } => false,
        },
        _ => false,
    };
    let wrong: Vec<String> = (0..=0xFFFF_u16)
        .filter(|&word| extended(0x1840, word).is_some() != extendable(word))
        .map(|word| format!("{word:#06x}"))
        .collect();
    assert!(wrong.is_empty(), "{} words: {}", wrong.len(), wrong.join(" "));
}
