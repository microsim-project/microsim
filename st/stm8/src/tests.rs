//! Unit tests of the core on the bare machine: what instructions do, how
//! long they take, and what stops the run.
//!
//! Programs are written with `stm8_asm!` and start at 0x8000, where reset
//! goes. Most leave out the vector table: the core runs what is there, an
//! INT or not. Each ends with `jra .`, which jumps to itself.

mod arithmetic;
mod bits;
mod flow;
mod interrupts;
mod modes;
mod replay;
mod table;
mod words;

use microsim_core::ComponentFault;
use microsim_loader::parse_ihex;

use crate::bare::{Machine, Stop};

/// The most instructions a test program runs.
const MAX_STEPS: u64 = 10_000;

/// A machine with the program in flash, reset and ready.
fn machine(hex: &str) -> Machine {
    let mut machine = Machine::new();
    machine.load(&parse_ihex(hex).unwrap()).unwrap();
    machine.reset();
    machine
}

/// The machine after it ran the program to its end.
fn run(hex: &str) -> Machine {
    let mut machine = machine(hex);
    assert_eq!(machine.run(MAX_STEPS).unwrap(), Stop::Halted);
    machine
}

/// The cycles each instruction took, up to the `jra .` at the end.
fn cycles(hex: &str) -> Vec<u32> {
    let mut machine = machine(hex);
    let mut cycles = Vec::new();
    loop {
        assert!((cycles.len() as u64) < MAX_STEPS, "the program did not reach its end");
        let at = machine.cpu.registers().pc;
        let took = machine.step().unwrap();
        if machine.cpu.registers().pc == at {
            return cycles;
        }
        cycles.push(took);
    }
}

/// The fault the program stops with.
fn fault(hex: &str) -> ComponentFault {
    let mut machine = machine(hex);
    for _ in 0..MAX_STEPS {
        if let Err(fault) = machine.step() {
            return fault;
        }
    }
    panic!("the program ran without a fault");
}

/// The byte of RAM at `addr`.
fn ram(machine: &Machine, addr: u32) -> u8 {
    machine.mem.peek(addr).unwrap()
}
