//! Differential test: C compiled by arm-none-eabi-gcc runs on the bare
//! machine and must produce the same bytes as the same source compiled and
//! run on the host.
//!
//! The firmware and the expected results are checked in. Rebuild the
//! firmware with `tests/firmware/build.sh`, the expected results with
//! `firmware/build.sh` in the repository root.

use microsim_arm::Size;
use microsim_arm::bare::{BareCore, Machine, RAM_BASE, Stop};
use microsim_loader::{EM_ARM, elf_parse};

const GROUPS: [&str; 12] = [
    "int8",
    "int16",
    "int32",
    "int64",
    "crc",
    "sort",
    "memory",
    "progmem",
    "control flow",
    "bits",
    "float basic",
    "float mul/div",
];

fn run_arith<C: BareCore>(mut machine: Machine<C>, name: &str) {
    let dir = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/firmware");
    let elf = std::fs::read(format!("{dir}/{name}")).unwrap();
    let expected =
        std::fs::read(concat!(env!("CARGO_MANIFEST_DIR"), "/../firmware/arith.expected")).unwrap();
    assert_eq!(expected.len(), GROUPS.len() * 4);

    machine.load(&elf_parse(&elf, EM_ARM).unwrap()).unwrap();
    machine.reset().unwrap();
    let stop = machine.run(100_000_000).unwrap_or_else(|fault| panic!("{name}: {fault}"));
    assert_eq!(stop, Stop::Halted, "{name} did not finish");

    // The results are at the start of RAM.
    let actual: Vec<u8> = (0..expected.len() as u32)
        .map(|i| machine.mem.peek(RAM_BASE + i, Size::Byte).unwrap() as u8)
        .collect();
    for (i, group) in GROUPS.iter().enumerate() {
        let range = i * 4..i * 4 + 4;
        assert_eq!(
            actual[range.clone()],
            expected[range],
            "{name}: group '{group}' differs from the host"
        );
    }
}

#[test]
fn the_unoptimised_arithmetic_program_computes_what_the_host_does() {
    run_arith(Machine::new(), "arith-O0.elf");
}

#[test]
fn the_arithmetic_program_optimised_for_size_computes_what_the_host_does() {
    run_arith(Machine::new(), "arith-Os.elf");
}

#[test]
fn the_arithmetic_program_optimised_for_speed_computes_what_the_host_does() {
    run_arith(Machine::new(), "arith-O2.elf");
}

/// Built for the Cortex-M4 with its FPU, at three optimisation levels, so
/// that the floats are the FPU's arithmetic.
#[test]
fn the_arithmetic_program_computes_what_the_host_does_with_the_cortex_m4_s_fpu() {
    for name in ["arith-m4f-O0.elf", "arith-m4f-Os.elf", "arith-m4f-O2.elf"] {
        run_arith(Machine::cortex_m4(), name);
    }
}

/// Built for the Cortex-M33 with its FPU, at three optimisation levels.
#[test]
fn the_arithmetic_program_computes_what_the_host_does_with_the_cortex_m33_s_fpu() {
    for name in ["arith-m33f-O0.elf", "arith-m33f-Os.elf", "arith-m33f-O2.elf"] {
        run_arith(Machine::cortex_m33(), name);
    }
}

/// Built for `thumbv8m.main` without the FPU, at three optimisation levels.
#[test]
fn the_arithmetic_program_computes_what_the_host_does_on_a_cortex_m33() {
    for name in ["arith-m33-O0.elf", "arith-m33-Os.elf", "arith-m33-O2.elf"] {
        run_arith(Machine::cortex_m33(), name);
    }
}

#[test]
fn the_directed_instruction_test_runs_to_the_end() {
    let elf =
        std::fs::read(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/firmware/instr.elf")).unwrap();
    let mut machine = Machine::new();
    machine.load(&elf_parse(&elf, EM_ARM).unwrap()).unwrap();
    machine.reset().unwrap();
    assert_eq!(machine.run(10_000).unwrap(), Stop::Halted);
}

/// SVC runs its handler, SysTick wakes WFI ten times, and PendSV pended in the
/// third SysTick handler runs right after that handler returns, before the
/// fourth tick.
///
/// PendSV is less urgent, so it waits for the SysTick handler. DDI 0419E
/// sections B1.5.4 and B1.5.12.
#[test]
fn exceptions_run_their_handlers() {
    use microsim_arm::Config;
    let elf = std::fs::read(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/firmware/exceptions.elf"))
        .unwrap();
    let mut machine = Machine::with_config(Config::cortex_m0plus());
    machine.load(&elf_parse(&elf, EM_ARM).unwrap()).unwrap();
    machine.reset().unwrap();
    assert_eq!(machine.run(100_000).unwrap(), Stop::Halted);
    assert_eq!(machine.cpu.ipsr, 0, "stopped in a handler");
    let word = |i: u32| machine.mem.peek(RAM_BASE + 4 * i, Size::Word).unwrap();
    assert_eq!(word(0), 10, "SysTick interrupts");
    assert_eq!(word(1), 42, "SVC argument");
    assert_eq!(word(2), 1, "PendSV runs");
    assert_eq!(&word(3).to_le_bytes(), b"TTTP");
    // Ten periods of 1000 cycles, and a little before and after.
    assert!((10_000..11_000).contains(&machine.cycles()), "{} cycles", machine.cycles());
}
