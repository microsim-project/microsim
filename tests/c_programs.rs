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

    let mut mcu = Mcu::new(16_000_000);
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

// ---- timer interrupts ----

use microsim::avr::atmega328p::AccessKind;
use microsim::sim::Time;

const PORTB: u16 = 0x25;
const OVERFLOW_CYCLES: u64 = 256 * 1024;
const TOGGLE_CYCLES: u64 = 61 * OVERFLOW_CYCLES;

/// Run `blink.c` for five simulated seconds and return the cycle of every
/// write to PORTB. PORTB has no model yet, so the writes show up in the log
/// of unmodelled accesses.
fn run_blink(name: &str) -> Vec<u64> {
    let dir = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/firmware");
    let elf = std::fs::read(format!("{dir}/{name}")).unwrap();
    let mut mcu = Mcu::new(16_000_000);
    mcu.load(&parse_elf(&elf, EM_AVR).unwrap()).unwrap();
    assert_eq!(mcu.run_until(Time::from_secs(5)), Ok(Stop::CycleLimit));
    assert!(mcu.now() >= Time::from_secs(5));

    let writes: Vec<_> =
        mcu.mem.accesses.iter().filter(|a| a.addr == PORTB && a.kind == AccessKind::Write).collect();
    assert_eq!(writes.len(), 5, "{name}: five toggles in five seconds");
    for (i, write) in writes.iter().enumerate() {
        assert_eq!(write.value, if i % 2 == 0 { 0x20 } else { 0x00 }, "{name}: toggle {i}");
    }

    // How long after its overflow each toggle happens: interrupt latency
    // plus the handler's instructions up to the write.
    let delays: Vec<u64> = writes.iter().map(|w| w.cycle % OVERFLOW_CYCLES).collect();
    for (i, write) in writes.iter().enumerate() {
        assert_eq!(write.cycle / OVERFLOW_CYCLES, 61 * (i as u64 + 1), "{name}: toggle {i} overflow count");
    }
    // 15990784 cycles of 62.5 ns.
    assert_eq!(mcu.time_of_cycle(TOGGLE_CYCLES), Time::from_ps(999_424_000_000));
    delays
}

/// Asleep, the CPU takes the interrupt as soon as it is visible, so every
/// toggle is exactly 61 overflows after the previous one.
#[test]
fn blink_in_sleep_mode_toggles_at_exact_intervals() {
    // Visible 1 cycle after the overflow, 4 to wake, 4 to enter, 3 for the
    // vector's jump, then 22 cycles of handler before the cycle of the write.
    assert_eq!(run_blink("blink-sleep.elf"), [1 + 4 + 4 + 3 + 22; 5]);
}

/// With a busy idle loop the interrupt has to wait for the loop's two-cycle
/// jump to finish, which costs zero or one cycle. The handler's toggling
/// path is an odd number of cycles longer than its usual path, so each
/// toggle shifts the loop's phase and the latency alternates.
#[test]
fn blink_with_a_busy_loop_shows_one_cycle_of_interrupt_jitter() {
    // As above without the 4 wake-up cycles, plus the wait for the loop.
    assert_eq!(run_blink("blink.elf"), [30, 31, 30, 31, 30]);
}
