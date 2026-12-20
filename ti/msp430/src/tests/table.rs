//! The core against the cycles and lengths of SLAU144K section 3.4.4, from
//! the table in `slau144k.txt`, and against the instruction map of figure
//! 3-12.

use crate::Registers;
use crate::bare::{Machine, Stepped};
use crate::decode::decode;

/// Where each row's instruction runs from: RAM, so that symbolic mode's
/// operands are in RAM too.
const AT: u16 = 0x2000;

/// One instruction of the table.
#[derive(Debug)]
struct Row {
    cycles: u32,
    length: u16,
    words: Vec<u16>,
    asm: String,
}

impl Row {
    /// Whether the instruction loads the PC, so that its length does not
    /// show in where the PC ends up.
    fn branches(&self) -> bool {
        ["BR ", "CALL ", "RETI"].iter().any(|name| self.asm.starts_with(name))
    }
}

fn rows() -> Vec<Row> {
    let rows: Vec<Row> = include_str!("slau144k.txt")
        .lines()
        .filter(|line| !line.is_empty() && !line.starts_with('#'))
        .map(|line| {
            let mut fields = line.split_whitespace().peekable();
            let cycles = fields.next().unwrap().parse().unwrap();
            let length = fields.next().unwrap().parse().unwrap();
            let mut words = Vec::new();
            while let Some(word) =
                fields.next_if(|f| f.len() == 4 && u16::from_str_radix(f, 16).is_ok())
            {
                words.push(u16::from_str_radix(word, 16).unwrap());
            }
            Row { cycles, length, words, asm: fields.collect::<Vec<_>>().join(" ") }
        })
        .collect();
    assert_eq!(rows.len(), 64, "the table has every row");
    rows
}

/// A machine with the row's instruction at [`AT`], and the registers it
/// uses pointing to RAM: R4 to R15 at 0300h, SP at 0400h.
fn machine(row: &Row) -> Machine {
    let mut machine = Machine::new();
    for (n, word) in row.words.iter().enumerate() {
        let addr = u32::from(AT) + 2 * n as u32;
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
/// long as they say. SLAU144K section 3.4.4: "The number of CPU clock cycles
/// required for an instruction depends on the instruction format and the
/// addressing modes used - not the instruction itself."
#[test]
fn every_instruction_takes_the_cycles_and_length_of_the_tables() {
    let mut wrong = Vec::new();
    for row in rows() {
        assert_eq!(row.words.len(), usize::from(row.length), "{}: its words", row.asm);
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
            wrong.push(format!("{}: the PC is {pc:#06x} after it", row.asm));
        }
    }
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}

/// Every word of the instruction map decodes, and nothing else does. The
/// CPU's map has the jumps, the double-operand instructions from 4000h, and
/// RRC, SWPB, RRA, SXT, PUSH, CALL and RETI in 1000h to 13FFh. Of those,
/// SWPB, SXT and CALL have no byte form, and RETI is only 1300h. SLAU144K
/// figure 3-12.
#[test]
fn only_the_words_of_the_instruction_map_decode() {
    let in_map = |word: u16| {
        matches!(
            word,
            0x1000..=0x10BF     // RRC, RRC.B and SWPB
            | 0x1100..=0x11BF   // RRA, RRA.B and SXT
            | 0x1200..=0x12BF   // PUSH, PUSH.B and CALL
            | 0x1300            // RETI
            | 0x2000..=0xFFFF   // the jumps and format I
        )
    };
    let wrong: Vec<String> = (0..=0xFFFF_u16)
        .filter(|&word| decode(word).is_some() != in_map(word))
        .map(|word| format!("{word:#06x}"))
        .collect();
    assert!(wrong.is_empty(), "{} words: {}", wrong.len(), wrong.join(" "));
}
