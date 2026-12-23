//! Unit tests of CPUX on the bare machine: what instructions do, how long
//! they take, and what stops the run.
//!
//! Programs are written with `msp430_asm!` for `msp430x`, which puts them
//! at 0C000h, the section `.upper` at 10000h, and points the reset vector
//! at the program. Each ends with `jmp .`, which jumps to itself. RAM is
//! from 0200h to 3FFFh and from 10000h, and most programs set SP to 0400h
//! first.

mod addressing;
mod extended;
mod flow;
mod instructions;
mod registers;
mod table;

use microsim_core::ComponentFault;
use microsim_loader::{EM_MSP430, parse_elf};

use super::{Cpux, Registers};
use crate::bare::{Machine, Stepped, Stop};

/// The most instructions a test program runs.
const MAX_STEPS: u64 = 10_000;

/// A machine with the program loaded, reset, and started: the PC is at
/// the program.
fn machine(elf: &[u8]) -> Machine<Cpux> {
    let mut machine = Machine::extended();
    machine.load(&parse_elf(elf, EM_MSP430).unwrap()).unwrap();
    machine.reset();
    assert_eq!(machine.step().unwrap(), Stepped::Cycles(4), "the start");
    machine
}

/// The machine after it ran the program to its end.
fn run(elf: &[u8]) -> Machine<Cpux> {
    let mut machine = machine(elf);
    assert_eq!(machine.run(MAX_STEPS).unwrap(), Stop::Halted);
    machine
}

/// The registers after the program.
fn registers(elf: &[u8]) -> Registers {
    run(elf).cpu.registers()
}

/// Register `n` after the program.
fn r(elf: &[u8], n: usize) -> u32 {
    registers(elf).r[n]
}

/// The cycles each instruction took, up to the `jmp .` at the end.
fn cycles(elf: &[u8]) -> Vec<u32> {
    let mut machine = machine(elf);
    let mut cycles = Vec::new();
    loop {
        assert!((cycles.len() as u64) < MAX_STEPS, "the program did not reach its end");
        let at = machine.cpu.registers().pc();
        let Stepped::Cycles(took) = machine.step().unwrap() else {
            panic!("the program stopped");
        };
        if machine.cpu.registers().pc() == at {
            return cycles;
        }
        cycles.push(took);
    }
}

/// The fault the program stops with.
fn fault(elf: &[u8]) -> ComponentFault {
    let mut machine = machine(elf);
    for _ in 0..MAX_STEPS {
        if let Err(fault) = machine.step() {
            return fault;
        }
    }
    panic!("the program ran without a fault");
}

/// What the fault the program stops with is about.
fn what(elf: &[u8]) -> &'static str {
    match fault(elf) {
        ComponentFault::Unpredictable { what, .. }
        | ComponentFault::Unsupported { what, .. }
        | ComponentFault::Undefined { what } => what,
        other => panic!("{other:?}"),
    }
}

/// The word of memory at `addr`.
fn word(machine: &Machine<Cpux>, addr: u32) -> u16 {
    machine.mem.peek_word(addr).unwrap()
}
