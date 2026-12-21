//! Differential tests against ucsim_stm8, SDCC's simulator: the core and
//! ucsim run the same program, and the registers must agree after every
//! instruction, and RAM at the end.
//!
//! These need the tracer in `tools/ucsim-trace`, so they are ignored by
//! default. `nix develop` sets `UCSIM_TRACE` to it. Run them with
//! `cargo test --workspace --no-fail-fast -- --include-ignored`.
//!
//! ucsim is a witness, not a judge: where it disagrees with PM0044, a
//! comment names both, and the test follows PM0044.

use std::path::{Path, PathBuf};
use std::process::Command;

use microsim_asm::stm8_asm;
use microsim_core::ComponentFault;
use microsim_loader::parse_ihex;
use microsim_stm8::Registers;
use microsim_stm8::bare::{Machine, RAM_SIZE};

const ROOT: &str = env!("CARGO_MANIFEST_DIR");

/// The most steps a program runs.
const MAX_STEPS: u32 = 100_000;

fn tracer() -> PathBuf {
    let path = match std::env::var_os("UCSIM_TRACE") {
        Some(path) => PathBuf::from(path),
        None => Path::new(ROOT).join("../../tools/ucsim-trace/ucsim-trace"),
    };
    assert!(path.exists(), "{} not found", path.display());
    path
}

/// A record of the trace.
enum Record {
    /// The registers after an instruction, and the cycles it took.
    Step(Registers, u32),
    /// ucsim stopped the run at the PC, with this code and reason.
    Stop(u32, u32, String),
}

/// Run a program on ucsim, and return its records and RAM at the end.
fn trace(name: &str, hex: &str, steps: u32) -> (Vec<Record>, Vec<u8>) {
    let path = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(format!("ucsim-{name}.ihx"));
    std::fs::write(&path, hex).unwrap();
    let output = Command::new(tracer()).arg(&path).arg(steps.to_string()).output().unwrap();
    assert!(output.status.success(), "{name}: {}", String::from_utf8_lossy(&output.stderr));
    let text = String::from_utf8(output.stdout).unwrap();
    let hex = |s: &str| u32::from_str_radix(s, 16).unwrap();
    let (mut records, mut ram) = (Vec::new(), Vec::new());
    for line in text.lines() {
        let fields: Vec<&str> = line.split(' ').collect();
        match fields[0] {
            "step" => {
                let registers = Registers {
                    pc: hex(fields[1]),
                    a: hex(fields[2]) as u8,
                    x: hex(fields[3]) as u16,
                    y: hex(fields[4]) as u16,
                    sp: hex(fields[5]) as u16,
                    cc: hex(fields[6]) as u8,
                };
                records.push(Record::Step(registers, fields[7].parse().unwrap()));
            }
            "stop" => {
                let reason = fields[3..].join(" ");
                records.push(Record::Stop(hex(fields[1]), fields[2].parse().unwrap(), reason));
            }
            "ram" => ram.extend(fields[2..].iter().map(|byte| hex(byte) as u8)),
            _ => panic!("{name}: a record the tracer does not write: {line}"),
        }
    }
    assert_eq!(ram.len(), RAM_SIZE as usize, "{name}: RAM");
    (records, ram)
}

/// The instructions whose cycles ucsim 0.9.9 counts otherwise than
/// PM0044 rev 3, section 7.4, by their first bytes. Each gives PM0044's
/// count and then ucsim's. The core follows PM0044, which its own tests
/// check, so these cycles are not compared.
const CYCLES_DIFFER: &[(&[u8], &str)] = &[
    (&[0x62], "DIV X,A: 2 to 17, of which the core takes 17. ucsim: 11"),
    (&[0x65], "DIVW X,Y: 2 to 17, of which the core takes 17. ucsim: 11"),
    (&[0x5D], "TNZW X: 2. ucsim: 1"),
    (&[0x90, 0x5D], "TNZW Y: 2. ucsim: 1"),
    (&[0x5E], "SWAPW X: 1. ucsim: 2"),
    (&[0x87], "RETF: 5. ucsim: 6"),
    (&[0x90, 0xAE], "LDW Y,#word: 2. ucsim: 5"),
    (&[0x90, 0xBE], "LDW Y,shortmem: 2. ucsim: 5"),
    (&[0x90, 0xBF], "LDW shortmem,Y: 2. ucsim: 5"),
    (&[0x90, 0xEE], "LDW Y,(shortoff,Y): 2. ucsim: 5"),
    (&[0x90, 0xEF], "LDW (shortoff,Y),X: 2. ucsim: 5"),
    (&[0x92, 0xC7], "LD [shortptr.w],A: 4. ucsim: 1"),
    (&[0x92, 0xBC], "LDF A,[longptr.e]: 5. ucsim: 1"),
    // JRM jumps if "I0 AND I1 = 1", PM0044 rev 3, section 7.4, and "if
    // I1:0=11 (level 3)", RM0016 rev 14, table 11. JRNM jumps otherwise.
    // ucsim takes either bit set as masked, so it disagrees at levels 0
    // and 1. The programs here jump to the next instruction, so only the
    // cycles of a jump taken tell.
    (&[0x90, 0x2C], "JRNM: taken at levels 0, 1 and 2. ucsim: at level 2"),
    (&[0x90, 0x2D], "JRM: taken at level 3. ucsim: at levels 0, 1 and 3"),
];

/// Whether ucsim counts the cycles of the instruction in `bytes`
/// otherwise than PM0044.
fn cycles_differ(bytes: &[u8]) -> bool {
    CYCLES_DIFFER.iter().any(|(start, _)| bytes.starts_with(start))
}

/// Run a program on ucsim and on the bare machine, until the program
/// reaches an instruction that jumps to itself or an illegal opcode.
/// Returns the number of instructions compared.
fn compare(name: &str, hex: &str) -> u32 {
    let machine = || {
        let mut machine = Machine::new();
        machine.load(&parse_ihex(hex).unwrap()).unwrap();
        machine.reset();
        machine
    };
    // ucsim takes as many steps as it is given, so it is given as many as
    // the program takes on the core, and one more.
    let mut ahead = machine();
    let mut length = 1;
    while length < MAX_STEPS {
        let pc = ahead.cpu.registers().pc;
        if ahead.step().is_err() || ahead.cpu.registers().pc == pc {
            break;
        }
        length += 1;
    }
    let (records, ram) = trace(name, hex, length + 1);
    let mut machine = machine();
    let mut cycles_disagree = Vec::new();
    let mut steps = 0;
    for record in records {
        let before = machine.cpu.registers();
        let pc = before.pc;
        let bytes: Vec<u8> = (0..4).filter_map(|i| machine.mem.peek(pc + i)).collect();
        match record {
            Record::Step(want, want_cycles) => {
                let cycles = machine.step().unwrap_or_else(|fault| {
                    panic!("{name}: step {steps}: {bytes:02x?} at {pc:#06x} faulted: {fault}")
                });
                let got = machine.cpu.registers();
                assert_eq!(
                    got, want,
                    "{name}: step {steps}: {bytes:02x?} at {pc:#06x} disagrees\nbefore: {before:x?}"
                );
                if cycles != want_cycles && !cycles_differ(&bytes) {
                    cycles_disagree.push(format!(
                        "{bytes:02x?} at {pc:#06x}: microsim {cycles}, ucsim {want_cycles}, CC {:#04x}",
                        before.cc
                    ));
                }
                steps += 1;
                if got.pc == pc {
                    break;
                }
            }
            Record::Stop(at, 106, reason) => {
                assert_eq!(at, pc, "{name}: step {steps}: ucsim stopped elsewhere: {reason}");
                match machine.step() {
                    Err(ComponentFault::InvalidOpcode { .. }) => break,
                    other => panic!("{name}: step {steps}: ucsim: {reason}, microsim: {other:?}"),
                }
            }
            Record::Stop(at, code, reason) => {
                panic!("{name}: step {steps}: ucsim stopped at {at:#06x} with {code}: {reason}")
            }
        }
    }
    assert!(steps < MAX_STEPS, "{name}: the program did not reach its end");
    for (addr, &want) in ram.iter().enumerate() {
        let got = machine.mem.peek(addr as u32).unwrap();
        assert_eq!(got, want, "{name}: RAM differs at {addr:#06x} after {steps} steps");
    }
    assert!(cycles_disagree.is_empty(), "{name}: cycles differ:\n{}", cycles_disagree.join("\n"));
    steps
}

/// The arithmetic and logic on bytes, over many operands: A runs through
/// every value, and the operand in memory through every value too.
#[test]
#[ignore = "needs the ucsim tracer"]
fn byte_arithmetic_runs_as_on_ucsim() {
    let hex = stm8_asm!(
        "
        clrw x
    loop:
        ld a, 0x10
        add a, #0x3B
        ld 0x10, a
        ld a, xl
        add a, 0x10
        ld a, xl
        adc a, 0x10
        ld a, xl
        sub a, 0x10
        ld a, xl
        sbc a, 0x10
        ld a, xl
        cp a, 0x10
        ld a, xl
        and a, 0x10
        ld a, xl
        or a, 0x10
        ld a, xl
        xor a, 0x10
        ld a, xl
        bcp a, 0x10
        ld a, xl
        neg a
        cpl a
        inc a
        dec a
        sll a
        srl a
        sra a
        rlc a
        rrc a
        swap a
        tnz a
        ld 0x11, a
        neg 0x11
        inc 0x11
        dec 0x11
        sll 0x11
        rrc 0x11
        cpl 0x11
        swap 0x11
        tnz 0x11
        ld a, 0x11
        ld 0x12, a
        ccf
        rvf
        incw x
        cpw x, #0x100
        jrne loop
        jra .
        "
    );
    assert!(compare("bytes", hex) > 10_000);
}

/// The arithmetic on words and the index registers, over many operands.
/// DIVW skips a divisor of zero, after which X and Y are undefined.
#[test]
#[ignore = "needs the ucsim tracer"]
fn word_arithmetic_runs_as_on_ucsim() {
    let hex = stm8_asm!(
        "
    loop:
        ldw y, 0x20
        addw y, #0x3B29
        ldw 0x20, y
        ldw x, 0x22
        addw x, #0x0F1D
        ldw 0x22, x
        addw x, 0x20
        subw x, 0x20
        cpw x, 0x20
        addw y, #0x8001
        subw y, #0x7F03
        cpw y, 0x22
        negw x
        cplw x
        incw x
        decw x
        sllw x
        srlw x
        sraw x
        rlcw x
        rrcw x
        swapw x
        tnzw x
        exgw x, y
        exgw x, y
        ld a, #0x5A
        rrwa x
        rlwa x
        rrwa y
        rlwa y
        ld a, xl
        mul x, a
        ld a, yl
        mul y, a
        ldw x, 0x22
        ld a, 0x21
        jreq 1$
        div x, a
    1$: ldw x, 0x22
        ldw y, 0x20
        tnzw y
        jreq 2$
        divw x, y
    2$: ldw 0x24, x
        ldw 0x26, y
        dec 0x30
        jrne loop
        jra .
        "
    );
    assert!(compare("words", hex) > 10_000);
}

/// The addressing modes, MOV, EXG, LDF, and the bit instructions.
#[test]
#[ignore = "needs the ucsim tracer"]
fn addressing_modes_and_bits_run_as_on_ucsim() {
    let hex = stm8_asm!(
        "
        ldw x, #0x0100
        ldw y, #0x0200
        mov 0x10, #0x01
        mov 0x11, #0x50
        mov 0x0150, #0x77
        mov 0x0250, #0x88
        mov 0x0350, #0x99
        ld a, [0x10]
        ld a, ([0x10], x)
        ld a, ([0x10], y)
        ld [0x10], a
        add a, [0x10]
        add a, ([0x10], x)
        ld a, (0x10, x)
        ld a, (0x1000, y)
        ld (x), a
        ld (y), a
        ld (0x20, x), a
        ld (0x0120, y), a
        ldw x, (x)
        ldw (0x10, y), x
        ldw y, (0x10, y)
        ldw x, #0x0100
        ldw y, #0x0200
        push #0x42
        push #0x24
        ld a, (1, sp)
        add a, (2, sp)
        ld (1, sp), a
        inc (2, sp)
        ldw x, (1, sp)
        popw x
        ldw x, #0x0100
        ldf a, 0x008001
        ldf a, (0x008000, x)
        ldf a, (0x008000, y)
        ldf (0x000100, y), a
        mov 0x40, #0x00
        mov 0x41, #0x80
        mov 0x42, #0x02
        ldf a, [0x0040]
        ldf a, ([0x0040], x)
        bset 0x0150, #3
        bres 0x0150, #0
        bcpl 0x0150, #7
        scf
        bccm 0x0150, #1
        rcf
        bccm 0x0150, #2
        btjt 0x0150, #1, 1$
    1$: btjt 0x0150, #2, 2$
    2$: btjf 0x0150, #1, 3$
    3$: btjf 0x0150, #2, 4$
    4$: mov 0x0151, 0x0150
        mov 0x12, 0x10
        exg a, 0x0150
        exg a, xl
        exg a, yl
        clr 0x0151
        clr (x)
        clr (0x10, y)
        jra .
        "
    );
    assert!(compare("modes", hex) > 60);
}

/// Every conditional jump, taken and not, with every value of CC but the
/// reserved bit 6.
#[test]
#[ignore = "needs the ucsim tracer"]
fn conditional_jumps_run_as_on_ucsim() {
    let hex = stm8_asm!(
        "
    loop:
        ld a, 0x10
        and a, #0xBF
        push a
        pop cc
        jrt 1$
    1$: jrf 2$
    2$: jrugt 3$
    3$: jrule 4$
    4$: jrnc 5$
    5$: jrc 6$
    6$: jrne 7$
    7$: jreq 8$
    8$: jrnv 9$
    9$: jrv 10$
    10$: jrpl 11$
    11$: jrmi 12$
    12$: jrsgt 13$
    13$: jrsle 14$
    14$: jrsge 15$
    15$: jrslt 16$
    16$: jrnh 17$
    17$: jrh 18$
    18$: jrnm 19$
    19$: jrm 20$
    20$: inc 0x10
        jrne loop
        jra .
        "
    );
    assert!(compare("jumps", hex) > 5_000);
}

/// Calls and returns, near and far, jumps, PUSH and POP, and TRAP and
/// IRET. Not BREAK, at which ucsim stops as a debugger would.
#[test]
#[ignore = "needs the ucsim tracer"]
fn calls_jumps_and_traps_run_as_on_ucsim() {
    let hex = stm8_asm!(
        "
        int start
        int trap
    start:
        ldw x, #0x1234
        ldw y, #0x5678
        ld a, #0x9A
        call near
        callr near
        ldw x, #near
        call (x)
        call (0, x)
        clrw y
        call (near, y)
        callf far
        callf [ptr]
        ldw x, #1$
        jp (x)
    1$: ldw y, #2$
        jp (y)
    2$: jpf 3$
    3$: jp [jump]
    back:
        rim
        scf
        trap
        push #0x5A
        pushw x
        pushw y
        push cc
        pop a
        popw x
        popw y
        pop 0x60
        push 0x60
        pop a
        sim
        nop
        jra .
    near:
        incw x
        ret
    far:
        decw y
        retf
    trap:
        clrw x
        clrw y
        clr a
        iret
    ptr:
        .db 0x00
        .dw far
    jump:
        .dw back
        "
    );
    assert!(compare("calls", hex) > 30);
}

/// An illegal opcode stops both.
#[test]
#[ignore = "needs the ucsim tracer"]
fn an_illegal_opcode_stops_as_on_ucsim() {
    let hex = stm8_asm!("ld a, #1\n .db 0x75");
    assert_eq!(compare("illegal", hex), 1);
}
