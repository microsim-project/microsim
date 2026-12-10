//! Differential test: C compiled by avr-gcc runs on the emulator and must
//! produce the same bytes as the same source compiled and run on the host.
//!
//! The firmware and the expected results are checked in. Rebuild them with
//! `tests/firmware/build.sh`.

use microsim::avr::atmega328p::{Mcu, Stop};
use microsim::loader::{EM_AVR, parse_elf};

/// Address of the result buffer in `arith.c`.
const RESULTS: u16 = 0x0600;

const GROUPS: [&str; 12] = [
    "int8", "int16", "int32", "int64", "crc", "sort", "memory", "progmem", "control flow", "bits",
    "float basic", "float mul/div",
];

fn run_arith(name: &str) -> u64 {
    let dir = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/firmware");
    let elf = std::fs::read(format!("{dir}/{name}")).unwrap();
    let expected = std::fs::read(format!("{dir}/arith.expected")).unwrap();
    assert_eq!(expected.len(), GROUPS.len() * 4);

    let mut mcu = Mcu::new();
    mcu.load(&parse_elf(&elf, EM_AVR).unwrap()).unwrap();
    let stop = mcu.run(2_000_000_000).unwrap_or_else(|fault| panic!("{name}: {fault}"));
    assert_eq!(stop, Stop::Halted, "{name} did not finish");

    let actual: Vec<u8> = (0..expected.len() as u16).map(|i| mcu.mem.peek(RESULTS + i).unwrap()).collect();
    for (i, group) in GROUPS.iter().enumerate() {
        let range = i * 4..i * 4 + 4;
        assert_eq!(actual[range.clone()], expected[range], "{name}: group '{group}' differs from the host");
    }
    assert!(mcu.mem.accesses.is_empty(), "{name} touched I/O registers: {:?}", mcu.mem.accesses);
    mcu.cycles
}

#[test]
fn arith_unoptimised() {
    run_arith("arith-O0.elf");
}

#[test]
fn arith_optimised_for_size() {
    run_arith("arith-Os.elf");
}

#[test]
fn arith_optimised_for_speed() {
    run_arith("arith-O2.elf");
}
