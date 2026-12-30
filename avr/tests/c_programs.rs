//! Differential test: C compiled by avr-gcc runs on the emulator and must
//! produce the same bytes as the same source compiled and run on the host.
//!
//! The firmware and the expected results are checked in. Rebuild the
//! firmware with `tests/firmware/build.sh`, the expected results with
//! `firmware/build.sh` in the repository root.

use microsim_avr::atmega328p::{Config, Standalone, Stop, device};
use microsim_avr::{Device, attiny84a, attiny85};
use microsim_loader::{EM_AVR, elf_parse};

/// Address of the result buffer in `arith.c` on the ATmega328P.
const RESULTS: u16 = 0x0600;
/// Its address on the ATtiny84A and the ATtiny85, which have 512 bytes of SRAM.
const RESULTS_ATTINY: u16 = 0x0100;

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

fn run_arith(name: &str) -> u64 {
    run_arith_on(crystal_16mhz(), name, RESULTS)
}

fn run_arith_on(mut mcu: Standalone, name: &str, results: u16) -> u64 {
    let dir = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/firmware");
    let elf = std::fs::read(format!("{dir}/{name}")).unwrap();
    let expected =
        std::fs::read(concat!(env!("CARGO_MANIFEST_DIR"), "/../firmware/arith.expected")).unwrap();
    assert_eq!(expected.len(), GROUPS.len() * 4);

    mcu.load(&elf_parse(&elf, EM_AVR).unwrap()).unwrap();
    let stop = mcu.run(2_000_000_000).unwrap_or_else(|fault| panic!("{name}: {fault}"));
    assert_eq!(stop, Stop::Halted, "{name} did not finish");

    let actual: Vec<u8> =
        (0..expected.len() as u16).map(|i| mcu.mem.peek(results + i).unwrap()).collect();
    for (i, group) in GROUPS.iter().enumerate() {
        let range = i * 4..i * 4 + 4;
        assert_eq!(
            actual[range.clone()],
            expected[range],
            "{name}: group '{group}' differs from the host"
        );
    }
    mcu.cycles()
}

#[test]
fn the_unoptimised_arithmetic_program_computes_what_the_host_does() {
    run_arith("arith-O0.elf");
}

#[test]
fn the_arithmetic_program_optimised_for_size_computes_what_the_host_does() {
    run_arith("arith-Os.elf");
}

#[test]
fn the_arithmetic_program_optimised_for_speed_computes_what_the_host_does() {
    run_arith("arith-O2.elf");
}

/// The ATtiny have no multiplications (DS40002269A section 23 and doc2586Q
/// section 24), so avr-gcc calls its own routines for them. The unoptimised
/// program does not fit the flash of either.
fn run_arith_on_an_attiny(device: &'static Device, name: &str) {
    let config = Config::new(device).unprogram("CKDIV8").skip_start_up();
    run_arith_on(Standalone::new(config).unwrap(), name, RESULTS_ATTINY);
}

#[test]
fn the_arithmetic_program_computes_on_the_attiny84a_what_the_host_does() {
    run_arith_on_an_attiny(attiny84a::device(), "arith-attiny84a-O1.elf");
}

#[test]
fn the_arithmetic_program_optimised_for_size_computes_on_the_attiny84a_what_the_host_does() {
    run_arith_on_an_attiny(attiny84a::device(), "arith-attiny84a-Os.elf");
}

#[test]
fn the_arithmetic_program_computes_on_the_attiny85_what_the_host_does() {
    run_arith_on_an_attiny(attiny85::device(), "arith-attiny85-O1.elf");
}

#[test]
fn the_arithmetic_program_optimised_for_size_computes_on_the_attiny85_what_the_host_does() {
    run_arith_on_an_attiny(attiny85::device(), "arith-attiny85-Os.elf");
}

// ---- timer interrupts and pins ----

use microsim_core::sim::Time;
use microsim_core::sim::net::Level;

use crate::crystal;

const CYCLE_PS: u64 = 62_500;
const OVERFLOW_CYCLES: u64 = 256 * 1024;
const TOGGLE_CYCLES: u64 = 61 * OVERFLOW_CYCLES;

fn load(name: &str) -> Standalone {
    let dir = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/firmware");
    let elf = std::fs::read(format!("{dir}/{name}")).unwrap();
    let mut mcu = crystal_16mhz();
    mcu.load(&elf_parse(&elf, EM_AVR).unwrap()).unwrap();
    mcu
}

/// Run `blink.c` for five simulated seconds. Returns, for each toggle of the
/// LED pin, how many cycles after its timer overflow the pin changed.
fn run_blink(name: &str) -> Vec<u64> {
    let mut mcu = load(name);
    assert_eq!(mcu.run_until(Time::from_secs(5)), Ok(Stop::Deadline));
    assert!(mcu.now() >= Time::from_secs(5));

    let nets = mcu.nets();
    let history = nets.history(mcu.pad("PB5").unwrap());
    // Floating until main() makes the pin an output, then five toggles.
    assert_eq!(history.len(), 7, "{name}: {history:?}");
    assert_eq!(history[0], (Time::ZERO, Level::Floating));
    assert_eq!(history[1].1, Level::Low);
    assert!(history[1].0 < Time::from_us(100), "{name}: pin configured at {}", history[1].0);

    let mut delays = Vec::new();
    for (i, &(time, level)) in history[2..].iter().enumerate() {
        assert_eq!(level, if i % 2 == 0 { Level::High } else { Level::Low }, "{name}: toggle {i}");
        assert_eq!(time.as_ps() % CYCLE_PS, 0, "{name}: pins change on clock edges");
        let cycle = time.as_ps() / CYCLE_PS;
        assert_eq!(
            cycle / OVERFLOW_CYCLES,
            61 * (i as u64 + 1),
            "{name}: toggle {i} overflow count"
        );
        delays.push(cycle % OVERFLOW_CYCLES);
    }
    // 15990784 cycles of 62.5 ns.
    assert_eq!(mcu.time_of_cycle(TOGGLE_CYCLES), Time::from_ps(999_424_000_000));
    // Every other pin stays untouched. Anything the firmware used without a
    // model would have been a fault.
    assert_eq!(mcu.nets().history(mcu.pad("PB4").unwrap()).len(), 1);
    delays
}

/// Asleep, the CPU takes the interrupt as soon as it is visible, so every
/// toggle is exactly 61 overflows after the previous one.
#[test]
fn blink_in_sleep_mode_toggles_at_exact_intervals() {
    // 4 cycles from the overflow to the vector (DS40002061B section 7.7.1),
    // 5 to wake (`Cpu::perform` in `chip.rs`), 3 for the vector's jump, 22
    // cycles of handler, and the write itself: the pin changes at the end of
    // that cycle.
    assert_eq!(run_blink("blink-sleep.elf"), [4 + 5 + 3 + 22 + 1; 5]);
}

/// With a busy idle loop the interrupt has to wait for the loop's two-cycle
/// jump to finish, which costs zero or one cycle. The handler's usual path
/// takes an even number of cycles from the overflow back to the loop, so the
/// wait alternates from one overflow to the next. There are 61 overflows
/// from toggle to toggle, and the toggling path is an odd number of cycles
/// longer than the usual one, so every toggle waits the same.
#[test]
fn blink_with_a_busy_loop_waits_the_same_at_every_toggle() {
    // As above without the 5 wake-up cycles. At the toggles the loop's jump
    // ends where the interrupt becomes visible, so there is no wait.
    assert_eq!(run_blink("blink.elf"), [4 + 3 + 22 + 1; 5]);
}

#[test]
fn blink_waveform_is_valid_vcd() {
    let mut mcu = load("blink-sleep.elf");
    mcu.run_until(Time::from_secs(3)).unwrap();
    let mut vcd = String::new();
    microsim_core::vcd::write(&mut vcd, mcu.nets(), &[mcu.pad("PB5").unwrap()], mcu.now()).unwrap();
    let first_toggle = (TOGGLE_CYCLES + 35) * CYCLE_PS;
    let expected_start = format!(
        "$timescale 1ps $end\n$scope module board $end\n$var wire 1 ! PB5 $end\n$upscope $end\n\
         $enddefinitions $end\n#0\nz!\n#{}\n0!\n#{first_toggle}\n1!\n",
        mcu.nets().history(mcu.pad("PB5").unwrap())[1].0.as_ps(),
    );
    assert!(vcd.starts_with(&expected_start), "{vcd}");
    assert!(vcd.ends_with(&format!("#{}\n", mcu.now().as_ps())));
    assert_eq!(vcd.lines().filter(|line| line.ends_with('!') && !line.starts_with('$')).count(), 5);
}

/// An ATmega328P on a 16 MHz crystal, undivided: the full swing crystal
/// oscillator, DS40002061B table 9-5, and CKDIV8 unprogrammed. The tests count
/// cycles from power-on, so it runs its first instruction then.
fn crystal_16mhz() -> Standalone {
    let config = Config::new(device()).fuse("CKSEL", 0b0111).unprogram("CKDIV8").skip_start_up();
    crystal::on_16_mhz(config, ["PB6", "PB7"])
}
