//! Differential tests against simavr: both emulators single-step the same
//! firmware, and the full CPU state and cycle count must agree after every
//! instruction.
//!
//! These need the tracer in `tools/simavr-trace` (see its Makefile), so they
//! are ignored by default. Run them with
//! `cargo test --workspace --no-fail-fast -- --include-ignored`.

use std::io::{BufReader, Read};
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};

use microsim_avr::atmega328p::{Config, Standalone, StartUp, device};
use microsim_loader::{EM_AVR, parse_elf};

const ROOT: &str = env!("CARGO_MANIFEST_DIR");

fn tracer() -> PathBuf {
    let path = match std::env::var_os("SIMAVR_TRACE") {
        Some(path) => PathBuf::from(path),
        None => Path::new(ROOT).join("../../tools/simavr-trace/simavr-trace"),
    };
    assert!(
        path.exists(),
        "{} not found; run `make -C tools/simavr-trace` in the repository root",
        path.display()
    );
    path
}

#[derive(Debug, PartialEq, Eq)]
struct State {
    pc: u32,
    sp: u16,
    sreg: u8,
    cycle: u64,
    r: [u8; 32],
}

/// Run `firmware` in simavr and in `mcu` side by side. Returns the number of
/// instructions compared.
fn compare(mut mcu: Standalone, firmware: &Path, max_steps: u64) -> u64 {
    let mut child = Command::new(tracer())
        .arg(firmware)
        .arg(max_steps.to_string())
        .stdout(Stdio::piped())
        .stderr(Stdio::null())
        .spawn()
        .unwrap();
    let mut trace = BufReader::with_capacity(1 << 20, child.stdout.take().unwrap());
    let name = firmware.file_name().unwrap().to_string_lossy().into_owned();

    let mut steps = 0u64;
    loop {
        let mut tag = [0u8; 1];
        trace.read_exact(&mut tag).unwrap_or_else(|e| panic!("{name}: trace ended early: {e}"));
        if tag[0] == 2 {
            break;
        }
        assert_eq!(tag[0], 1, "{name}: corrupt trace");
        let mut record = [0u8; 45];
        trace.read_exact(&mut record).unwrap();
        let want = State {
            pc: u32::from(u16::from_le_bytes([record[0], record[1]])),
            sp: u16::from_le_bytes([record[2], record[3]]),
            sreg: record[4],
            cycle: u64::from_le_bytes(record[5..13].try_into().unwrap()),
            r: record[13..45].try_into().unwrap(),
        };

        let pc = mcu.cpu.pc;
        let opcode = mcu.mem.flash_word(pc).unwrap();
        let before = (mcu.cpu.sreg, mcu.cpu.sp, mcu.cpu.r);
        if let Err(fault) = mcu.step() {
            panic!("{name}: step {steps}: microsim faulted where simavr continued: {fault}");
        }
        let got = State {
            pc: mcu.cpu.pc,
            sp: mcu.cpu.sp,
            sreg: mcu.cpu.sreg,
            cycle: mcu.cycles(),
            r: mcu.cpu.r,
        };
        assert!(
            got == want,
            "{name}: step {steps}: opcode {opcode:#06x} at word address {pc:#06x} disagrees\n\
             before:   sreg={:#04x} sp={:#06x} r={:02x?}\n\
             microsim: {got:02x?}\n\
             simavr:   {want:02x?}",
            before.0,
            before.1,
            before.2,
        );
        steps += 1;
    }

    let mut ram = vec![0u8; 0x800];
    trace.read_exact(&mut ram).unwrap();
    for (i, &want) in ram.iter().enumerate() {
        let addr = 0x100 + i as u16;
        assert_eq!(
            mcu.mem.peek(addr),
            Some(want),
            "{name}: RAM differs at {addr:#06x} after {steps} steps"
        );
    }
    assert!(child.wait().unwrap().success());
    steps
}

fn compare_elf(name: &str) -> u64 {
    let path = Path::new(ROOT).join("tests/firmware").join(name);
    let mut mcu = Standalone::new(crystal_16mhz()).unwrap();
    mcu.load(&parse_elf(&std::fs::read(&path).unwrap(), EM_AVR).unwrap()).unwrap();
    compare(mcu, &path, u64::MAX)
}

#[test]
#[ignore = "needs the simavr tracer"]
fn every_instruction_form_runs_as_on_simavr() {
    assert!(compare_elf("instr.elf") > 150);
}

#[test]
#[ignore = "needs the simavr tracer"]
fn the_unoptimised_arithmetic_program_runs_as_on_simavr() {
    assert!(compare_elf("arith-O0.elf") > 1_000_000);
}

#[test]
#[ignore = "needs the simavr tracer"]
fn the_arithmetic_program_optimised_for_size_runs_as_on_simavr() {
    assert!(compare_elf("arith-Os.elf") > 1_000_000);
}

#[test]
#[ignore = "needs the simavr tracer"]
fn the_arithmetic_program_optimised_for_speed_runs_as_on_simavr() {
    assert!(compare_elf("arith-O2.elf") > 1_000_000);
}

// ---- random instruction streams ----

struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u32 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 16) as u32
    }
    fn below(&mut self, n: u32) -> u32 {
        self.next() % n
    }
}

/// Instructions that are safe with any operands: `(base, operand bit mask)`.
const SAFE_FORMS: &[(u16, u16)] = &[
    (0x0400, 0x03FF), // cpc
    (0x0800, 0x03FF), // sbc
    (0x0C00, 0x03FF), // add
    (0x1400, 0x03FF), // cp
    (0x1800, 0x03FF), // sub
    (0x1C00, 0x03FF), // adc
    (0x2000, 0x03FF), // and
    (0x2400, 0x03FF), // eor
    (0x2800, 0x03FF), // or
    (0x2C00, 0x03FF), // mov
    (0x9C00, 0x03FF), // mul
    (0x1000, 0x03FF), // cpse
    (0x3000, 0x0FFF), // cpi
    (0x4000, 0x0FFF), // sbci
    (0x5000, 0x0FFF), // subi
    (0x6000, 0x0FFF), // ori
    (0x7000, 0x0FFF), // andi
    (0xE000, 0x0FFF), // ldi
    (0xE000, 0x0FFF), // ldi again, to keep fresh values flowing in
    (0x9400, 0x01F0), // com
    (0x9401, 0x01F0), // neg
    (0x9402, 0x01F0), // swap
    (0x9403, 0x01F0), // inc
    (0x9405, 0x01F0), // asr
    (0x9406, 0x01F0), // lsr
    (0x9407, 0x01F0), // ror
    (0x940A, 0x01F0), // dec
    (0x0100, 0x00FF), // movw
    (0x0200, 0x00FF), // muls
    (0x0300, 0x00FF), // mulsu, fmul, fmuls, fmulsu
    (0x9600, 0x00FF), // adiw
    (0x9700, 0x00FF), // sbiw
    (0x9408, 0x00F0), // bset and bclr
    (0xF800, 0x01F7), // bld
    (0xFA00, 0x01F7), // bst
    (0xFC00, 0x01F7), // sbrc
    (0xFE00, 0x01F7), // sbrs
    (0x98F0, 0x0007), // cbi GPIOR0
    (0x99F0, 0x0007), // sbic GPIOR0
    (0x9AF0, 0x0007), // sbi GPIOR0
    (0x9BF0, 0x0007), // sbis GPIOR0
    (0xB01E, 0x01F0), // in  Rd, GPIOR0
    (0xB81E, 0x01F0), // out GPIOR0, Rr
    (0xB02A, 0x01F0), // in  Rd, GPIOR1
    (0xB82A, 0x01F0), // out GPIOR1, Rr
    (0xB03F, 0x01F0), // in  Rd, SREG
    (0xB83F, 0x01F0), // out SREG, Rr
    (0xF000, 0x0007), // brbs with offset 0
    (0xF400, 0x0007), // brbc with offset 0
];

/// A random program: straight-line code with skips, short forward branches,
/// pushes and pops, and direct loads and stores into RAM.
///
/// The stack starts in the middle of RAM. Pushes and pops are not balanced,
/// because either can be skipped at run time, so the stack pointer drifts a
/// little in both directions.
///
/// Short forward jumps can land on the address word of LDS or STS. That word
/// is a RAM address between 0x0100 and 0x08FF, which decodes as a harmless
/// MOVW, multiply, CPC or SBC.
fn random_program(seed: u64, instructions: usize) -> Vec<u16> {
    let mut rng = Rng(seed);
    // ldi r16, 0x05; out SPH, r16; ldi r16, 0x00; out SPL, r16
    let mut words = vec![0xE005, 0xBF0E, 0xE000, 0xBF0D];
    for _ in 0..instructions {
        let reg = (rng.below(32) as u16) << 4;
        match rng.below(40) {
            0 => words.push(0x920F | reg), // push
            1 => words.push(0x900F | reg), // pop
            2 | 3 => {
                let base = if rng.below(2) == 0 { 0x9000 } else { 0x9200 }; // lds or sts
                words.push(base | reg);
                words.push(0x0100 + rng.below(0x0800) as u16);
            }
            4 => {
                // Conditional branch or rjmp, one to three words forward.
                let offset = 1 + rng.below(3) as u16;
                words.push(match rng.below(3) {
                    0 => 0xF000 | (offset << 3) | rng.below(8) as u16,
                    1 => 0xF400 | (offset << 3) | rng.below(8) as u16,
                    _ => 0xC000 | offset,
                });
            }
            _ => {
                let (base, mask) = SAFE_FORMS[rng.below(SAFE_FORMS.len() as u32) as usize];
                words.push(base | (rng.next() as u16 & mask));
            }
        }
    }
    // Landing pad for the last forward jumps, then halt.
    words.extend([0x0000; 4]);
    words.push(0xCFFF);
    words
}

#[test]
#[ignore = "needs the simavr tracer"]
#[expect(clippy::print_stdout, reason = "tells whoever runs the test how much it compared")]
fn random_instruction_streams_run_as_on_simavr() {
    let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR"));
    let mut total = 0;
    for seed in 1..=40u64 {
        let words = random_program(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15), 12_000);
        let bytes: Vec<u8> = words.iter().flat_map(|w| w.to_le_bytes()).collect();
        let path = dir.join(format!("random-{seed}.bin"));
        std::fs::write(&path, &bytes).unwrap();

        let mut mcu = Standalone::new(crystal_16mhz()).unwrap();
        // Random instructions touch random I/O registers, which simavr
        // treats as memory when it has no model for them.
        mcu.mem.unmodelled_io_as_memory();
        mcu.mem.load_flash(0, &bytes).unwrap();
        let steps = compare(mcu, &path, u64::MAX);
        assert!(steps > 6_000, "seed {seed} ended after only {steps} instructions");
        total += steps;
    }
    println!("compared {total} random instructions");
}

/// An ATmega328P on a 16 MHz crystal, undivided: the full swing crystal
/// oscillator, DS40002061B table 9-5, and CKDIV8 unprogrammed. Like simavr, it
/// runs its first instruction at power-on.
fn crystal_16mhz() -> Config {
    Config::new(device())
        .crystal(16_000_000)
        .fuse("CKSEL", 0b0111)
        .unprogram("CKDIV8")
        .start_up(StartUp::Skip)
}
