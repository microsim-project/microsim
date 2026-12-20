//! Differential tests against GDB's MSP430 simulator, the one msp430-elf-run
//! runs: the core and the simulator run the same program, and the registers
//! must agree after every instruction, and RAM at the end.
//!
//! These need the tracer in `tools/msp430-trace`, so they are ignored by
//! default. `nix develop` sets `MSP430_TRACE` to it. Run them with
//! `cargo test --workspace --no-fail-fast -- --include-ignored`.
//!
//! The simulator is a witness, not a judge: where it disagrees with
//! SLAU144K, a comment names both, and the test follows SLAU144K. It counts
//! no cycles, so these tests compare none: the core's own tests check them
//! against SLAU144K's tables. Its registers are 20 bits wide, of CPUX, and
//! are compared in their low 16 bits. It takes the words that are no
//! instruction of the CPU as CPUX's, so illegal words are not compared.

use std::path::{Path, PathBuf};
use std::process::Command;

use microsim_asm::msp430_asm;
use microsim_loader::{EM_MSP430, parse_elf};
use microsim_msp430::bare::{Machine, RAM_BASE, RAM_SIZE, Stepped};
use microsim_msp430::{Registers, flag};

const ROOT: &str = env!("CARGO_MANIFEST_DIR");

/// The most steps a program runs.
const MAX_STEPS: u32 = 100_000;

fn tracer() -> PathBuf {
    let path = match std::env::var_os("MSP430_TRACE") {
        Some(path) => PathBuf::from(path),
        None => Path::new(ROOT).join("../../tools/msp430-trace/msp430-trace"),
    };
    assert!(path.exists(), "{} not found", path.display());
    path
}

/// A record of the trace.
enum Record {
    /// The registers after an instruction.
    Step(Registers),
    /// The simulator stopped the run at the PC, with this message.
    Stop(u16, String),
}

/// Run a program on the simulator, and return its records and RAM at the
/// end.
fn trace(name: &str, elf: &[u8], steps: u32) -> (Vec<Record>, Vec<u8>) {
    let path = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(format!("msp430-{name}.elf"));
    std::fs::write(&path, elf).unwrap();
    let output = Command::new(tracer()).arg(&path).arg(steps.to_string()).output().unwrap();
    assert!(output.status.success(), "{name}: {}", String::from_utf8_lossy(&output.stderr));
    let text = String::from_utf8(output.stdout).unwrap();
    let hex = |s: &str| u32::from_str_radix(s, 16).unwrap() as u16;
    let (mut records, mut ram) = (Vec::new(), Vec::new());
    for line in text.lines() {
        let fields: Vec<&str> = line.split(' ').collect();
        match fields[0] {
            "step" => {
                let mut r = [0; 16];
                for (n, field) in fields[1..17].iter().enumerate() {
                    r[n] = hex(field);
                }
                records.push(Record::Step(Registers { r }));
            }
            "stop" => records.push(Record::Stop(hex(fields[1]), fields[2..].join(" "))),
            "ram" => ram.extend(fields[2..].iter().map(|byte| hex(byte) as u8)),
            _ => panic!("{name}: a record the tracer does not write: {line}"),
        }
    }
    assert_eq!(ram.len(), RAM_SIZE as usize, "{name}: RAM");
    (records, ram)
}

/// The simulator's SR as SLAU144K lays it out.
///
/// The simulator keeps V in bit 7, where SLAU144K figure 3-6 has SCG1 and
/// puts V in bit 8: its arithmetic sets bit 7 on an overflow, its JGE and
/// JL test bit 7, and its RETI drops bit 8. So bit 7 of its SR is taken as
/// V, and SCG1 is not compared. The programs here set neither SCG1 nor V
/// through SR as an operand, where the two layouts cannot be matched.
fn simulator_sr(sr: u16) -> u16 {
    (sr & 0x7F) | if sr & 0x80 != 0 { flag::V } else { 0 }
}

/// An instruction for which the simulator sets some status bits otherwise
/// than SLAU144K.
struct Disagreement {
    /// Whether an instruction word is the one.
    is: fn(u16) -> bool,
    /// The bits of SR in which they may differ.
    bits: u16,
}

/// Where the simulator disagrees with SLAU144K, other than in where it
/// keeps V. The core follows SLAU144K, which its own tests check, and on
/// these instructions takes the simulator's registers so that the runs go
/// on together:
///
/// - SXT leaves C clear on the simulator. SLAU144K section 3.4.6.49: "C: Set if
///   result is not zero".
/// - RRC sets V on the simulator when it rotates a carry into a positive value.
///   SLAU144K's description of RRC says "V: Reset", section 3.4.6.41, as
///   SLAU445I's does, section 4.6.2.41, but its table 3-12 marks V as affected.
///   The core follows the description until a test on hardware settles it.
/// - SUB leaves V clear on the simulator where a difference overflows, as 8115h
///   taken from 0EC4h does. SLAU144K section 3.4.6.46: "V: Set if an arithmetic
///   overflow occurs", and table 3-1. SUBC and CMP agree.
const DISAGREEMENTS: &[Disagreement] = &[
    Disagreement { is: |word| word >> 12 == 0x8, bits: flag::V },
    Disagreement { is: |word| word & 0xFFC0 == 0x1180, bits: flag::C },
    Disagreement { is: |word| word & 0xFF80 == 0x1000, bits: flag::V },
];

/// Whether `got` and `want` differ only where the simulator disagrees with
/// SLAU144K on the instruction `word`.
fn disagreement(word: u16, got: &Registers, want: &Registers) -> bool {
    let mut others = *got;
    others.r[2] = want.r[2];
    let bits = got.r[2] ^ want.r[2];
    others == *want && DISAGREEMENTS.iter().any(|d| (d.is)(word) && bits & !d.bits == 0)
}

/// Run a program on the simulator and on the bare machine, until it
/// reaches an instruction that jumps to itself. Returns the number of
/// instructions compared.
fn compare(name: &str, elf: &[u8]) -> u32 {
    let machine = || {
        let mut machine = Machine::new();
        machine.load(&parse_elf(elf, EM_MSP430).unwrap()).unwrap();
        machine.reset();
        // The simulator starts at the entry point, which is where the reset
        // vector points.
        assert_eq!(machine.step(), Ok(Stepped::Cycles(4)), "{name}: the start");
        machine
    };
    // The simulator is given as many steps as the program takes on the core.
    let mut ahead = machine();
    let mut length = 0;
    while length < MAX_STEPS {
        let pc = ahead.cpu.registers().pc();
        ahead.step().unwrap_or_else(|fault| panic!("{name}: step {length} faulted: {fault}"));
        if ahead.cpu.registers().pc() == pc {
            break;
        }
        length += 1;
    }
    assert!(length < MAX_STEPS, "{name}: the program did not reach its end");
    let (records, ram) = trace(name, elf, length + 1);
    let mut machine = machine();
    let mut steps = 0;
    for record in records {
        let before = machine.cpu.registers();
        let pc = before.pc();
        let words: Vec<u16> =
            (0..3).filter_map(|i| machine.mem.peek_word(u32::from(pc) + 2 * i)).collect();
        match record {
            Record::Step(mut want) => {
                machine.step().unwrap_or_else(|fault| {
                    panic!("{name}: step {steps}: {words:04x?} at {pc:#06x} faulted: {fault}")
                });
                let mut got = machine.cpu.registers();
                got.r[2] &= !flag::SCG1;
                want.r[2] = simulator_sr(want.r[2]);
                // DADD leaves V undefined, SLAU144K section 3.4.6.16.
                if !machine.cpu.v_defined() {
                    got.r[2] &= !flag::V;
                    want.r[2] &= !flag::V;
                }
                if got != want && disagreement(words[0], &got, &want) {
                    machine.cpu.set_registers(want);
                    got = want;
                }
                assert_eq!(
                    got, want,
                    "{name}: step {steps}: {words:04x?} at {pc:#06x} disagrees\nbefore: {before:04x?}"
                );
                steps += 1;
            }
            Record::Stop(at, message) => {
                panic!("{name}: step {steps}: the simulator stopped at {at:#06x}: {message}")
            }
        }
    }
    assert_eq!(steps, length, "{name}: the simulator ran {steps} steps");
    for (offset, &want) in ram.iter().enumerate() {
        let addr = RAM_BASE + offset as u32;
        let got = machine.mem.peek(addr).unwrap();
        assert_eq!(got, want, "{name}: RAM differs at {addr:#06x} after {steps} steps");
    }
    steps
}

/// The arithmetic and logic on words, over many operands: R4 runs through
/// the values in steps of 13Bh, and R10 through others.
#[test]
#[ignore = "needs the msp430-elf-run tracer"]
fn word_arithmetic_runs_as_on_the_simulator() {
    let elf = msp430_asm!(
        "
        mov #0x0400, sp
        clr r4
        mov #0x8000, r10
    loop:
        add #0x3b29, r10
        mov r4, r5
        add r10, r5
        mov r4, r5
        addc r10, r5
        mov r4, r5
        sub r10, r5
        mov r4, r5
        subc r10, r5
        cmp r10, r4
        mov r4, r5
        and r10, r5
        bit r10, r4
        mov r4, r5
        bic r10, r5
        mov r4, r5
        bis r10, r5
        mov r4, r5
        xor r10, r5
        mov r4, r5
        rra r5
        rrc r5
        swpb r5
        sxt r5
        rla r5
        rlc r5
        inv r5
        inc r5
        dec r5
        incd r5
        decd r5
        tst r5
        adc r5
        sbc r5
        add #0x013b, r4
        jnc loop
        jmp .
        "
    );
    assert!(compare("words", elf) > 5_000);
}

/// The arithmetic and logic on bytes, on registers and on RAM: R4 runs
/// through every byte, and R10 through others.
#[test]
#[ignore = "needs the msp430-elf-run tracer"]
fn byte_arithmetic_runs_as_on_the_simulator() {
    let elf = msp430_asm!(
        "
        mov #0x0400, sp
        mov #0xa500, r4
        clr r10
    loop:
        add.b #0x3b, r10
        mov.b r10, &0x0301
        mov r4, r5
        add.b r10, r5
        mov r4, r5
        addc.b r10, r5
        mov r4, r5
        sub.b r10, r5
        mov r4, r5
        subc.b r10, r5
        cmp.b r10, r4
        mov r4, r5
        and.b r10, r5
        bit.b r10, r4
        mov r4, r5
        bic.b r10, r5
        mov r4, r5
        bis.b r10, r5
        mov r4, r5
        xor.b r10, r5
        mov r4, r5
        rra.b r5
        rrc.b r5
        rla.b r5
        rlc.b r5
        inv.b r5
        add.b r4, &0x0301
        addc.b r4, &0x0301
        sub.b r4, &0x0301
        xor.b r4, &0x0301
        rra.b &0x0301
        rrc.b &0x0301
        inc.b &0x0301
        dec.b &0x0301
        tst.b &0x0301
        inc r4
        cmp #0xa600, r4
        jne loop
        jmp .
        "
    );
    assert!(compare("bytes", elf) > 5_000);
}

/// DADD on BCD operands, byte and word: R4 counts up in BCD and is added to
/// R5's BCD sum.
#[test]
#[ignore = "needs the msp430-elf-run tracer"]
fn dadd_runs_as_on_the_simulator() {
    let elf = msp430_asm!(
        "
        mov #0x0400, sp
        clr r4
        clr r5
        clr r6
    loop:
        clrc
        dadd #0x0001, r4
        setc
        dadd #0x0137, r5
        dadd r4, r5
        clrc
        dadd.b r4, r6
        dadd.b #0x99, r6
        cmp #0x0500, r4
        jne loop
        jmp .
        "
    );
    assert!(compare("dadd", elf) > 4_000);
}

/// The addressing modes, byte and word, as source and as destination.
#[test]
#[ignore = "needs the msp430-elf-run tracer"]
fn addressing_modes_run_as_on_the_simulator() {
    let elf = msp430_asm!(
        "
        mov #0x0400, sp
        mov #0x0300, r4
        mov #0x0310, r5
        mov #0x1234, 0(r4)
        mov #0x5678, 2(r4)
        mov.b #0x9a, 4(r4)
        mov.b #0xbc, 5(r4)
        mov @r4, r6
        mov @r4+, r7
        mov.b @r4+, r8
        mov.b @r4+, r9
        mov -4(r4), 0(r5)
        mov.b -1(r4), 2(r5)
        add @r4, 4(r5)
        add.b @r5+, -3(r5)
        mov &0x0300, &0x0320
        mov.b &0x0301, &0x0323
        add &0x0302, r6
        mov data, r10
        mov.b data+1, r11
        add data+2, &0x0324
        mov #data, r12
        mov @r12+, r13
        add @r12+, 0x0326 - 0x0300 + 0x0300(r4)
        mov #4, r14
        mov #8, r15
        add #2, r14
        add #1, r15
        add #-1, r14
        sub #0, r15
        mov.b #-1, &0x0330
        mov sr, r6
        mov r4, r9
        jmp .
    data:
        .word 0x1111, 0x2222, 0x3333
        "
    );
    assert!(compare("modes", elf) > 30);
}

/// Every jump, taken and not, with every value of N, Z and C written to SR,
/// and with V from an overflow.
///
/// V is not written to SR: the simulator keeps it elsewhere, see
/// [`simulator_sr`].
#[test]
#[ignore = "needs the msp430-elf-run tracer"]
fn jumps_run_as_on_the_simulator() {
    let elf = msp430_asm!(
        "
        mov #0x0400, sp
        clr r4
    loop:
        mov r4, r5
        and #7, r5      ; N, Z and C to set
        clr r7
        bit #8, r4      ; V clear
        jz 1f
        mov #0x7fff, r6
        add #1, r6      ; V set by an overflow
    1:  bic #7, sr      ; N, Z and C, leaving V
        bis r5, sr
        jne 1f
        bis #0x0001, r7
    1:  jeq 1f
        bis #0x0002, r7
    1:  jnc 1f
        bis #0x0004, r7
    1:  jc 1f
        bis #0x0008, r7
    1:  jn 1f
        bis #0x0010, r7
    1:  jge 1f
        bis #0x0020, r7
    1:  jl 1f
        bis #0x0040, r7
    1:  inc r4
        cmp #16, r4
        jne loop
        jmp .
        "
    );
    assert!(compare("jumps", elf) > 200);
}

/// Calls and returns, branches, PUSH and POP, byte and word, and RETI from
/// a frame pushed by hand.
///
/// Not POP.B: the simulator adds 1 to SP, where SLAU144K section 3.4.6.34
/// says "The system stack pinter (SP) is always incremented by two,
/// independent of the byte suffix". The core follows SLAU144K, which its
/// own tests check.
#[test]
#[ignore = "needs the msp430-elf-run tracer"]
fn calls_and_the_stack_run_as_on_the_simulator() {
    let elf = msp430_asm!(
        "
        mov #0x0400, sp
        mov #0x1234, r4
        call #sub
        mov #sub, r5
        call r5
        mov #table, r6
        call @r6
        call @r6+
        call 0(r6)
        call &table
        call table
        push r4
        push.b r4
        push #0x5678
        push &table
        pop r7
        pop r8
        pop r9
        pop r10
        mov #1f, r11
        br r11
        mov #0xdead, r4
    1:  br #2f
        mov #0xdead, r4
    2:  push #3f
        push #0x0007
        reti
        mov #0xdead, r4
    3:  add #4, pc
        mov #0xdead, r4
        jmp .
    sub:
        inc r4
        ret
    table:
        .word sub, sub
        "
    );
    assert!(compare("calls", elf) > 30);
}
