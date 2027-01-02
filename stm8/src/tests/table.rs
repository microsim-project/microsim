//! The core against every instruction of PM0044 rev 3, section 7.4: its
//! opcode, length and cycles, from the table in `pm0044.txt`.

use std::collections::BTreeSet;

use microsim_core::ComponentFault;

use crate::Registers;
use crate::bare::Machine;
use crate::decode::{Cond, Op, Prefix, decode};

/// The cycles of a row.
#[derive(Clone, Copy, Debug)]
enum Cycles {
    One(u32),
    /// A jump: not taken, taken.
    Jump(u32, u32),
    /// A range the manual gives without saying what decides.
    Range(u32, u32),
}

/// One instruction of the table.
#[derive(Debug)]
struct Row {
    cycles: Cycles,
    length: u32,
    /// The bytes, with the operand bytes as PM0044 names them.
    bytes: Vec<String>,
    asm: String,
}

impl Row {
    /// The prefix and the opcode.
    fn opcode(&self) -> (Prefix, u8) {
        let byte = |n: usize| u8::from_str_radix(&self.bytes[n], 16).unwrap();
        match Prefix::of(byte(0)) {
            Some(prefix) => (prefix, byte(1)),
            None => (Prefix::None, byte(0)),
        }
    }

    /// The bytes, with each operand byte made into a value: XX 0x10, MS LS
    /// the word 0x0100, and ExtB 0. Every address they give is in RAM.
    fn code(&self) -> Vec<u8> {
        self.bytes
            .iter()
            .map(|byte| match byte.as_str() {
                "XX" => 0x10,
                "MS" => 0x01,
                "LS" | "ExtB" => 0x00,
                hex => u8::from_str_radix(hex, 16).unwrap(),
            })
            .collect()
    }

    /// Whether the instruction is one the core faults on as unsupported.
    fn unsupported(&self) -> bool {
        ["WFE", "JRIL", "JRIH"].iter().any(|name| self.asm.starts_with(name))
    }
}

fn rows() -> Vec<Row> {
    let text = include_str!("pm0044.txt");
    let rows: Vec<Row> = text
        .lines()
        .filter(|line| !line.is_empty() && !line.starts_with('#'))
        .map(|line| {
            let mut words = line.split_whitespace();
            let cycles = words.next().unwrap();
            let length = words.next().unwrap().parse().unwrap();
            let mut bytes = Vec::new();
            let mut asm = Vec::new();
            for word in words {
                let is_byte = asm.is_empty()
                    && (["XX", "MS", "LS", "ExtB"].contains(&word)
                        || word.len() == 2 && word.chars().all(|c| c.is_ascii_hexdigit()));
                if is_byte { bytes.push(word.to_string()) } else { asm.push(word) }
            }
            let parse = |s: &str| s.parse::<u32>().unwrap();
            let cycles = if let Some((a, b)) = cycles.split_once('/') {
                Cycles::Jump(parse(a), parse(b))
            } else if let Some((a, b)) = cycles.split_once('-') {
                Cycles::Range(parse(a), parse(b))
            } else {
                Cycles::One(parse(cycles))
            };
            Row { cycles, length, bytes, asm: asm.join(" ") }
        })
        .collect();
    assert!(rows.len() > 600, "the table has every instruction");
    rows
}

/// Every instruction in the manual decodes, with the length and cycles it
/// gives. For a jump, the cycles are those when it does not jump, and for
/// DIV and DIVW, which take "2 to 17", the least.
#[test]
fn every_instruction_decodes_with_its_length_and_cycles() {
    let mut wrong = Vec::new();
    for row in rows() {
        let (prefix, opcode) = row.opcode();
        let Some(op) = decode(prefix, opcode) else {
            wrong.push(format!("{}: does not decode", row.asm));
            continue;
        };
        let length = 1 + u32::from(prefix != Prefix::None) + op.operand_bytes();
        // JRA always jumps, so its one count is that of a jump taken.
        let jra = op == Op::Jr(Cond::True) && matches!(row.cycles, Cycles::One(_));
        let cycles = match row.cycles {
            Cycles::One(n) if jra => n - 1,
            Cycles::One(n) | Cycles::Jump(n, _) => n,
            Cycles::Range(least, _) => least,
        };
        if (length, op.cycles()) != (row.length, cycles) {
            wrong.push(format!(
                "{}: {op:?} has length {length} and {} cycles, not {} and {cycles}",
                row.asm,
                op.cycles(),
                row.length
            ));
        }
    }
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}

/// Nothing decodes that the manual does not have: the rest are illegal
/// opcodes, which reset the MCU. PM0044 rev 3, section 4.1.
#[test]
fn only_the_instructions_in_the_manual_decode() {
    let known: BTreeSet<(u8, u8)> = rows()
        .iter()
        .map(|row| {
            let (prefix, opcode) = row.opcode();
            (prefix.byte().unwrap_or(0), opcode)
        })
        .collect();
    let mut wrong = Vec::new();
    for prefix in [Prefix::None, Prefix::P72, Prefix::P90, Prefix::P91, Prefix::P92] {
        for opcode in 0..=0xFF {
            if prefix == Prefix::None && Prefix::of(opcode).is_some() {
                continue;
            }
            let decodes = decode(prefix, opcode).is_some();
            if decodes != known.contains(&(prefix.byte().unwrap_or(0), opcode)) {
                let prefix = prefix.byte().map_or(String::new(), |byte| format!("{byte:02X} "));
                wrong.push(format!("{prefix}{opcode:02X} decodes: {decodes}"));
            }
        }
    }
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}

/// Every instruction runs in the cycles the manual gives, and one that
/// does not jump moves on by its length. A jump takes its cycles for
/// whether it jumped.
#[test]
fn every_instruction_takes_its_cycles_and_length() {
    let mut wrong = Vec::new();
    for row in rows() {
        let mut machine = Machine::new();
        for (n, byte) in row.code().into_iter().enumerate() {
            machine.mem.poke(0x8000 + n as u32, byte);
        }
        // The registers point into RAM, A is not 0 for DIV, and Y is not 0
        // for DIVW. CC is as after reset.
        let registers = Registers { a: 1, x: 0x0200, y: 0x0200, sp: 0x0400, pc: 0x8000, cc: 0x28 };
        machine.cpu.registers_set(registers);
        let result = machine.step();
        if row.unsupported() {
            if !matches!(result, Err(ComponentFault::Unsupported { .. })) {
                wrong.push(format!("{}: {result:?}, not unsupported", row.asm));
            }
            continue;
        }
        let cycles = match result {
            Ok(cycles) => cycles,
            Err(fault) => {
                wrong.push(format!("{}: {fault}", row.asm));
                continue;
            }
        };
        let moved_on = machine.cpu.registers().pc == 0x8000 + row.length;
        let right = match row.cycles {
            Cycles::One(n) => cycles == n,
            Cycles::Jump(not_taken, taken) => cycles == if moved_on { not_taken } else { taken },
            Cycles::Range(least, most) => (least..=most).contains(&cycles),
        };
        if !right {
            wrong.push(format!("{}: {cycles} cycles, not {:?}", row.asm, row.cycles));
        }
        let jumps = matches!(row.cycles, Cycles::Jump(..))
            || ["JP", "JPF", "CALL", "CALLF", "CALLR", "JRA", "RET", "RETF", "IRET", "TRAP", "INT"]
                .iter()
                .any(|name| row.asm.split([' ', '(', '[']).next() == Some(name));
        if !jumps && !moved_on {
            wrong.push(format!("{}: the PC is {:#x}", row.asm, machine.cpu.registers().pc));
        }
    }
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}
