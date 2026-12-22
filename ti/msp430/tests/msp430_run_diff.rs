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

mod trace;

use microsim_asm::msp430_asm;
use microsim_loader::{EM_MSP430, parse_elf};
use microsim_msp430::bare::{Machine, RAM_SIZE, Stepped};
use microsim_msp430::{Registers, flag};
use trace::{Record, disagreement, simulator_sr, trace};

/// The most steps a program runs.
const MAX_STEPS: u32 = 100_000;

/// Registers of the simulator, cut to 16 bits.
fn registers(r: [u32; 16]) -> Registers {
    Registers { r: r.map(|r| r as u16) }
}

/// Registers of the core, as the simulator's.
fn wide(registers: &Registers) -> [u32; 16] {
    registers.r.map(u32::from)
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
    let trace = trace(name, elf, length + 1, false);
    assert_eq!(trace.ram.len(), RAM_SIZE as usize, "{name}: RAM");
    let mut machine = machine();
    let mut steps = 0;
    for record in trace.records {
        let before = machine.cpu.registers();
        let pc = before.pc();
        let words: Vec<u16> =
            (0..3).filter_map(|i| machine.mem.peek_word(u32::from(pc) + 2 * i)).collect();
        match record {
            Record::Step(want) => {
                let mut want = registers(want);
                machine.step().unwrap_or_else(|fault| {
                    panic!("{name}: step {steps}: {words:04x?} at {pc:#06x} faulted: {fault}")
                });
                let mut got = machine.cpu.registers();
                got.r[2] &= !flag::SCG1;
                want.r[2] = simulator_sr(u32::from(want.r[2])) as u16;
                // DADD leaves V undefined, SLAU144K section 3.4.6.16.
                if !machine.cpu.v_defined() {
                    got.r[2] &= !flag::V;
                    want.r[2] &= !flag::V;
                }
                if got != want && disagreement(words[0], &wide(&got), &wide(&want)) {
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
    for &(addr, want) in &trace.ram {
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
