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

use microsim_asm::avr_asm;
use microsim_avr::atmega328p::{Config, Standalone, device};
use microsim_avr::{
    Device, atmega2560, attiny13a, attiny24a, attiny25, attiny44a, attiny45, attiny84a, attiny85,
    attiny2313a, attiny4313,
};
use microsim_loader::{EM_AVR, elf_parse};

use crate::crystal;

const ROOT: &str = env!("CARGO_MANIFEST_DIR");

fn tracer() -> PathBuf {
    let path = match std::env::var_os("SIMAVR_TRACE") {
        Some(path) => PathBuf::from(path),
        None => Path::new(ROOT).join("../tools/simavr-trace/simavr-trace"),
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

/// The state after the next instruction in a trace, or `None` where the
/// trace goes on with SRAM's contents.
fn next_state(trace: &mut impl Read, name: &str) -> Option<State> {
    let mut tag = [0u8; 1];
    trace.read_exact(&mut tag).unwrap_or_else(|e| panic!("{name}: trace ended early: {e}"));
    if tag[0] == 2 {
        return None;
    }
    assert_eq!(tag[0], 1, "{name}: corrupt trace");
    let mut record = [0u8; 47];
    trace.read_exact(&mut record).unwrap();
    Some(State {
        pc: u32::from_le_bytes(record[0..4].try_into().unwrap()),
        sp: u16::from_le_bytes([record[4], record[5]]),
        sreg: record[6],
        cycle: u64::from_le_bytes(record[7..15].try_into().unwrap()),
        r: record[15..47].try_into().unwrap(),
    })
}

/// Run `firmware` in simavr and in `mcu` side by side. Returns the number of
/// instructions compared.
fn compare(mcu: Standalone, firmware: &Path, max_steps: u64) -> u64 {
    compare_on("atmega328p", mcu, firmware, max_steps)
}

/// Run `firmware` on simavr's chip `chip`, such as `"atmega2560"`, and in
/// `mcu` side by side.
fn compare_on(chip: &str, mut mcu: Standalone, firmware: &Path, max_steps: u64) -> u64 {
    let mut child = Command::new(tracer())
        .args(["--mcu", chip])
        .arg(firmware)
        .arg(max_steps.to_string())
        .stdout(Stdio::piped())
        .stderr(Stdio::null())
        .spawn()
        .unwrap();
    let mut trace = BufReader::with_capacity(1 << 20, child.stdout.take().unwrap());
    let name = firmware.file_name().unwrap().to_string_lossy().into_owned();

    let mut steps = 0u64;
    while let Some(want) = next_state(&mut trace, &name) {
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
            "{name}: step {steps}: opcode {opcode:#06x} at word address {pc:#07x} disagrees\n\
             before:   sreg={:#04x} sp={:#06x} r={:02x?}\n\
             microsim: {got:02x?}\n\
             simavr:   {want:02x?}",
            before.0,
            before.1,
            before.2,
        );
        steps += 1;
    }

    let mut header = [0u8; 4];
    trace.read_exact(&mut header).unwrap();
    let start = u16::from_le_bytes([header[0], header[1]]);
    let mut ram = vec![0u8; usize::from(u16::from_le_bytes([header[2], header[3]]))];
    trace.read_exact(&mut ram).unwrap();
    // simavr's ATtiny13 has its RAM start at 1, with the registers in it.
    for (addr, &want) in (start..).zip(&ram).skip_while(|&(addr, _)| addr < 0x60) {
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
    let mut mcu = crystal_16mhz();
    mcu.load(&elf_parse(&std::fs::read(&path).unwrap(), EM_AVR).unwrap()).unwrap();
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

/// DS40002269A section 23 and doc2586Q section 24 have the ATtiny's
/// instructions: none that multiplies, RCALL of 3 cycles and RET of 4.
fn compare_on_an_attiny(device: &'static Device, core: &str, name: &str) -> u64 {
    let path = Path::new(ROOT).join("tests/firmware").join(name);
    let mut mcu = attiny_board(device);
    mcu.load(&elf_parse(&std::fs::read(&path).unwrap(), EM_AVR).unwrap()).unwrap();
    compare_on(core, mcu, &path, u64::MAX)
}

#[test]
#[ignore = "needs the simavr tracer"]
fn the_arithmetic_program_runs_on_the_attiny84a_as_on_simavr() {
    let device = attiny84a::device();
    assert!(compare_on_an_attiny(device, "attiny84", "arith-attiny84a-O1.elf") > 1_000_000);
}

#[test]
#[ignore = "needs the simavr tracer"]
fn the_arithmetic_program_optimised_for_size_runs_on_the_attiny84a_as_on_simavr() {
    let device = attiny84a::device();
    assert!(compare_on_an_attiny(device, "attiny84", "arith-attiny84a-Os.elf") > 1_000_000);
}

#[test]
#[ignore = "needs the simavr tracer"]
fn the_arithmetic_program_runs_on_the_attiny85_as_on_simavr() {
    let device = attiny85::device();
    assert!(compare_on_an_attiny(device, "attiny85", "arith-attiny85-O1.elf") > 1_000_000);
}

#[test]
#[ignore = "needs the simavr tracer"]
fn the_arithmetic_program_optimised_for_size_runs_on_the_attiny85_as_on_simavr() {
    let device = attiny85::device();
    assert!(compare_on_an_attiny(device, "attiny85", "arith-attiny85-Os.elf") > 1_000_000);
}

/// DS40002211A sections 7.6 to 7.6.2: on the ATmega2560, calls, returns and
/// interrupts move three bytes, EICALL and EIJMP take EIND, and ELPM takes
/// RAMPZ, which ELPM Rd, Z+ carries into. `far.S` runs each, with code at
/// byte 0x30000 and a table across the 64 kB boundary.
///
/// The comparison stops where `far_wait` waits for the EEPROM ready
/// interrupt. DS40002211A section 9.2.1.3: EERIE "generates a constant
/// interrupt when EEPE is cleared", and Microchip's core takes it there, as
/// Microsim does (microsim-mchp's `tests/atmega2560.rs`). simavr 1.7 raises
/// it only when a write ends, so it never comes. The datasheet decides.
///
/// simavr 1.7 loads only the usual sections of an ELF file, not `.far` and
/// `.table`, so it is given the flash as a binary.
#[test]
#[ignore = "needs the simavr tracer"]
fn code_above_128_kb_runs_as_on_simavr() {
    let elf = std::fs::read(Path::new(ROOT).join("tests/firmware/far-diff.elf")).unwrap();
    let segments = elf_parse(&elf, EM_AVR).unwrap();
    let end = segments.iter().map(|s| s.addr as usize + s.data.len()).max().unwrap();
    let mut flash = vec![0xFF; end];
    for segment in &segments {
        let start = segment.addr as usize;
        flash[start..start + segment.data.len()].copy_from_slice(&segment.data);
    }
    let path = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("far-diff.bin");
    std::fs::write(&path, &flash).unwrap();
    let mut mcu = atmega2560_board();
    mcu.load(&segments).unwrap();
    // Step 42 is the first after `sbi EECR, EERIE`.
    assert_eq!(compare_on("atmega2560", mcu, &path, 42), 42);
}

/// DS40002211A section 7.6.1: of RAMPZ, "Unused bits in an implementation
/// will always read as zero", and chapter 33 gives the ATmega2560 RAMPZ1 and
/// RAMPZ0. So ELPM Rd, Z+ at the last byte of flash, RAMPZ:Z = 0x3FFFF,
/// leaves RAMPZ 0. simavr 1.7 carries into RAMPZ2 and reads 4. The datasheet
/// decides.
#[test]
#[ignore = "needs the simavr tracer"]
fn known_disagreement_simavr_carries_into_rampz2() {
    let elf = avr_asm!(
        mcu = "atmega2560",
        "
            ldi r16, 3
            out RAMPZ, r16
            ldi r30, 0xFF
            ldi r31, 0xFF
            elpm r7, Z+
            in r8, RAMPZ
        done:
            rjmp done
        "
    );
    let path = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("rampz-carry.elf");
    std::fs::write(&path, elf).unwrap();
    let mut child = Command::new(tracer())
        .args(["--mcu", "atmega2560"])
        .arg(&path)
        .stdout(Stdio::piped())
        .stderr(Stdio::null())
        .spawn()
        .unwrap();
    let mut trace = BufReader::new(child.stdout.take().unwrap());
    let mut last = None;
    while let Some(state) = next_state(&mut trace, "rampz-carry.elf") {
        last = Some(state);
    }
    std::io::copy(&mut trace, &mut std::io::sink()).unwrap();
    assert!(child.wait().unwrap().success());
    assert_eq!(last.unwrap().r[8], 4, "simavr");

    let mut mcu = atmega2560_board();
    mcu.load(&elf_parse(elf, EM_AVR).unwrap()).unwrap();
    assert_eq!(mcu.run(100), Ok(atmega2560::Stop::Halted));
    assert_eq!(mcu.cpu.r[8], 0, "Microsim");
}

/// An ATmega2560 on a 16 MHz crystal, undivided, with the JTAG interface
/// off. Like simavr, it runs its first instruction at power-on.
fn atmega2560_board() -> Standalone {
    let config = Config::new(atmega2560::device())
        .fuse("CKSEL", 0b1111)
        .fuse("SUT", 0b11)
        .unprogram("CKDIV8")
        .unprogram("JTAGEN")
        .skip_start_up();
    crystal::on_16_mhz(config, ["XTAL1", "XTAL2"])
}

/// An ATtiny on its internal 8 MHz oscillator, undivided. Like simavr, it runs
/// its first instruction at power-on.
fn attiny_board(device: &'static Device) -> Standalone {
    let config = Config::new(device).unprogram("CKDIV8").skip_start_up();
    Standalone::new(config).unwrap()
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

/// Instructions that are safe with any operands on every chip:
/// `(base, operand bit mask)`.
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
    (0x9600, 0x00FF), // adiw
    (0x9700, 0x00FF), // sbiw
    (0x9408, 0x00F0), // bset and bclr
    (0xF800, 0x01F7), // bld
    (0xFA00, 0x01F7), // bst
    (0xFC00, 0x01F7), // sbrc
    (0xFE00, 0x01F7), // sbrs
    (0xF000, 0x0007), // brbs with offset 0
    (0xF400, 0x0007), // brbc with offset 0
];

/// The multiplications, which the ATtiny do not have.
const MULTIPLICATIONS: &[(u16, u16)] = &[
    (0x9C00, 0x03FF), // mul
    (0x0200, 0x00FF), // muls
    (0x0300, 0x00FF), // mulsu, fmul, fmuls, fmulsu
];

/// CBI, SBIC, SBI and SBIS on any bit of the register at I/O address `io`.
fn bit_forms(io: u16) -> [(u16, u16); 4] {
    [0x9800, 0x9900, 0x9A00, 0x9B00].map(|base| (base | (io << 3), 0x0007))
}

/// IN and OUT with any register and the one at I/O address `io`.
fn io_forms(io: u16) -> [(u16, u16); 2] {
    let address = ((io & 0x30) << 5) | (io & 0x0F);
    [(0xB000 | address, 0x01F0), (0xB800 | address, 0x01F0)]
}

/// What a random program may use on a chip.
struct Safe {
    /// Instructions with their operand bits.
    forms: Vec<(u16, u16)>,
    /// Where LDS and STS go. A short forward jump can land on their address
    /// word, so each address must decode as a harmless instruction too.
    data: std::ops::Range<u16>,
    /// Where the stack starts.
    stack: u16,
    /// Whether SP has a high byte.
    sph: bool,
}

impl Safe {
    /// On the ATmega328P, where the data addresses decode as MOVW,
    /// multiplications, CPC and SBC.
    fn atmega328p() -> Safe {
        let forms = [
            SAFE_FORMS,
            MULTIPLICATIONS,
            &bit_forms(0x1E), // GPIOR0
            &io_forms(0x1E),
            &io_forms(0x2A), // GPIOR1
            &io_forms(0x3F), // SREG
        ];
        Safe { forms: forms.concat(), data: 0x0100..0x0900, stack: 0x0500, sph: true }
    }

    /// On the ATtiny85.
    fn attiny85() -> Safe {
        Safe { data: 0x0100..0x0200, stack: 0x0180, sph: true, ..Safe::attiny25() }
    }

    /// On the ATtiny45.
    fn attiny45() -> Safe {
        Safe { data: 0x0100..0x0160, stack: 0x00C0, ..Safe::attiny85() }
    }

    /// On the ATtiny13A, which has no GPIOR0 to GPIOR2, without LDS and STS as
    /// on the ATtiny24A.
    fn attiny13a() -> Safe {
        // IN of SREG. An OUT of it does not reach the flags of simavr's
        // ATtiny13, which takes all of its registers for RAM.
        let forms = [SAFE_FORMS, &io_forms(0x3F)[..1]];
        Safe { forms: forms.concat(), stack: 0x0090, sph: false, ..Safe::attiny24a() }
    }

    /// On the ATtiny25, without LDS and STS as on the ATtiny24A.
    fn attiny25() -> Safe {
        let forms = [
            SAFE_FORMS,
            &bit_forms(0x11), // GPIOR0
            &bit_forms(0x13), // GPIOR2
            &io_forms(0x11),
            &io_forms(0x12), // GPIOR1
            &io_forms(0x13),
            &io_forms(0x3F), // SREG
        ];
        Safe { forms: forms.concat(), ..Safe::attiny24a() }
    }

    /// On the ATtiny84A.
    fn attiny84a() -> Safe {
        Safe { data: 0x0100..0x0200, stack: 0x0180, sph: true, ..Safe::attiny24a() }
    }

    /// On the ATtiny44A.
    fn attiny44a() -> Safe {
        Safe { data: 0x0100..0x0160, stack: 0x00C0, ..Safe::attiny84a() }
    }

    /// On the ATtiny4313, whose GPIOR0 to GPIOR2 are the ATtiny24A's.
    fn attiny4313() -> Safe {
        Safe::attiny44a()
    }

    /// On the ATtiny24A, without LDS and STS: its SRAM's addresses decode as
    /// reserved opcodes. So do those of the larger chips' SRAM below 0x0100.
    /// From there they decode as MOVW, and from 0x0200 as MULS.
    fn attiny24a() -> Safe {
        let forms = [
            SAFE_FORMS,
            &bit_forms(0x13), // GPIOR0
            &bit_forms(0x15), // GPIOR2
            &io_forms(0x13),
            &io_forms(0x14), // GPIOR1
            &io_forms(0x15),
            &io_forms(0x3F), // SREG
        ];
        Safe { forms: forms.concat(), data: 0..0, stack: 0x00A0, sph: false }
    }
}

/// A random program: straight-line code with skips, short forward branches,
/// pushes and pops, and direct loads and stores into RAM.
///
/// The stack starts in the middle of RAM. Pushes and pops are not balanced,
/// because either can be skipped at run time, so the stack pointer drifts a
/// little in both directions.
fn random_program(safe: &Safe, seed: u64, instructions: usize) -> Vec<u16> {
    let mut rng = Rng(seed);
    // ldi r16, high; out SPH, r16; ldi r16, low; out SPL, r16
    let ldi_r16 = |value: u16| 0xE000 | ((value & 0xF0) << 4) | (value & 0x0F);
    let mut words = Vec::new();
    if safe.sph {
        words.extend([ldi_r16(safe.stack >> 8), 0xBF0E]);
    }
    words.extend([ldi_r16(safe.stack & 0xFF), 0xBF0D]);
    for _ in 0..instructions {
        let reg = (rng.below(32) as u16) << 4;
        match rng.below(40) {
            0 => words.push(0x920F | reg), // push
            1 => words.push(0x900F | reg), // pop
            2 | 3 if !safe.data.is_empty() => {
                let base = if rng.below(2) == 0 { 0x9000 } else { 0x9200 }; // lds or sts
                words.push(base | reg);
                words.push(safe.data.start + rng.below(safe.data.len() as u32) as u16);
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
                let (base, mask) = safe.forms[rng.below(safe.forms.len() as u32) as usize];
                words.push(base | (rng.next() as u16 & mask));
            }
        }
    }
    // Landing pad for the last forward jumps, then halt.
    words.extend([0x0000; 4]);
    words.push(0xCFFF);
    words
}

/// Compare `seeds` random programs of `instructions` each on `chip`, which
/// `board` builds.
#[expect(clippy::print_stdout, reason = "tells whoever runs the test how much it compared")]
fn random_programs_compare(
    chip: &str,
    board: fn() -> Standalone,
    safe: &Safe,
    seeds: u64,
    instructions: usize,
) {
    let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR"));
    let mut total = 0;
    for seed in 1..=seeds {
        let words = random_program(safe, seed.wrapping_mul(0x9E37_79B9_7F4A_7C15), instructions);
        let bytes: Vec<u8> = words.iter().flat_map(|w| w.to_le_bytes()).collect();
        let path = dir.join(format!("simavr-random-{chip}-{seed}.bin"));
        std::fs::write(&path, &bytes).unwrap();

        let mut mcu = board();
        mcu.mem.flash_load(0, &bytes).unwrap();
        let steps = compare_on(chip, mcu, &path, u64::MAX);
        assert!(
            steps > instructions as u64 / 2,
            "seed {seed} ended after only {steps} instructions"
        );
        total += steps;
    }
    println!("compared {total} random instructions on the {chip}");
}

#[test]
#[ignore = "needs the simavr tracer"]
fn random_instruction_streams_run_as_on_simavr() {
    random_programs_compare("atmega328p", crystal_16mhz, &Safe::atmega328p(), 40, 12_000);
}

/// The programs fit the ATtiny84A's 4096 words of flash.
#[test]
#[ignore = "needs the simavr tracer"]
fn random_instruction_streams_run_on_the_attiny84a_as_on_simavr() {
    let board = || attiny_board(attiny84a::device());
    random_programs_compare("attiny84", board, &Safe::attiny84a(), 120, 3_500);
}

/// The programs fit the 2048 words of the ATtiny44A.
#[test]
#[ignore = "needs the simavr tracer"]
fn random_instruction_streams_run_on_the_attiny44a_as_on_simavr() {
    let board = || attiny_board(attiny44a::device());
    random_programs_compare("attiny44", board, &Safe::attiny44a(), 240, 1_700);
}

/// The programs fit the 1024 words of the ATtiny24A.
#[test]
#[ignore = "needs the simavr tracer"]
fn random_instruction_streams_run_on_the_attiny24a_as_on_simavr() {
    let board = || attiny_board(attiny24a::device());
    random_programs_compare("attiny24", board, &Safe::attiny24a(), 480, 850);
}

/// The programs fit the ATtiny85's 4096 words of flash.
#[test]
#[ignore = "needs the simavr tracer"]
fn random_instruction_streams_run_on_the_attiny85_as_on_simavr() {
    let board = || attiny_board(attiny85::device());
    random_programs_compare("attiny85", board, &Safe::attiny85(), 120, 3_500);
}

/// The programs fit the 2048 words of the ATtiny45.
#[test]
#[ignore = "needs the simavr tracer"]
fn random_instruction_streams_run_on_the_attiny45_as_on_simavr() {
    let board = || attiny_board(attiny45::device());
    random_programs_compare("attiny45", board, &Safe::attiny45(), 240, 1_700);
}

/// The programs fit the 1024 words of the ATtiny25.
#[test]
#[ignore = "needs the simavr tracer"]
fn random_instruction_streams_run_on_the_attiny25_as_on_simavr() {
    let board = || attiny_board(attiny25::device());
    random_programs_compare("attiny25", board, &Safe::attiny25(), 480, 850);
}

/// The programs fit the 2048 words of the ATtiny4313. Its SP has a high byte in
/// simavr too.
#[test]
#[ignore = "needs the simavr tracer"]
fn random_instruction_streams_run_on_the_attiny4313_as_on_simavr() {
    let board = || attiny_board(attiny4313::device());
    random_programs_compare("attiny4313", board, &Safe::attiny4313(), 240, 1_700);
}

/// The programs fit the 1024 words of the ATtiny2313A.
#[test]
#[ignore = "needs the simavr tracer"]
fn random_instruction_streams_run_on_the_attiny2313a_as_on_simavr() {
    let board = || attiny_board(attiny2313a::device());
    random_programs_compare("attiny2313a", board, &Safe::attiny24a(), 480, 850);
}

/// The programs fit the 512 words of the ATtiny13A.
#[test]
#[ignore = "needs the simavr tracer"]
fn random_instruction_streams_run_on_the_attiny13a_as_on_simavr() {
    let board = || attiny_board(attiny13a::device());
    random_programs_compare("attiny13", board, &Safe::attiny13a(), 960, 380);
}

/// An ATmega328P on a 16 MHz crystal, undivided: the full swing crystal
/// oscillator, DS40002061B table 9-5, and CKDIV8 unprogrammed. Like simavr, it
/// runs its first instruction at power-on.
fn crystal_16mhz() -> Standalone {
    let config = Config::new(device()).fuse("CKSEL", 0b0111).unprogram("CKDIV8").skip_start_up();
    crystal::on_16_mhz(config, ["PB6", "PB7"])
}
