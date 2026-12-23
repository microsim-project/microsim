//! Differential tests of CPUX against GDB's MSP430 simulator, the one
//! msp430-elf-run runs: the core and the simulator run the same program,
//! and the registers must agree after every instruction, and RAM at the
//! end, below 4000h and from 10000h to 103FFh.
//!
//! These need the tracer in `tools/msp430-trace`, so they are ignored by
//! default. `nix develop` sets `MSP430_TRACE` to it. Run them with
//! `cargo test --workspace --no-fail-fast -- --include-ignored`.
//!
//! The simulator is a witness, not a judge: where it disagrees with
//! SLAU445I, a comment names both, and the test follows SLAU445I. It counts
//! no cycles, so these tests compare none: the core's own tests check them
//! against SLAU445I's tables. The programs leave out what the core faults
//! on because the sources disagree, such as symbolic mode in an X-form
//! instruction.

mod trace;

use microsim_asm::msp430_asm;
use microsim_loader::{EM_MSP430, parse_elf};
use microsim_msp430::bare::{Machine, Stepped};
use microsim_msp430::cpux::{Cpux, Registers};
use microsim_msp430::flag;
use trace::{Record, disagreement, simulator_sr, trace};

/// The most steps a program runs.
const MAX_STEPS: u32 = 100_000;

/// The machine with the program loaded, at its start.
fn machine(name: &str, elf: &[u8]) -> Machine<Cpux> {
    let mut machine = Machine::extended();
    machine.load(&parse_elf(elf, EM_MSP430).unwrap()).unwrap();
    machine.reset();
    // The simulator starts at the entry point, which is where the reset
    // vector points.
    assert_eq!(machine.step(), Ok(Stepped::Cycles(4)), "{name}: the start");
    machine
}

/// The number of instructions the program runs on the core before it
/// reaches one that jumps to itself.
fn length(name: &str, elf: &[u8]) -> u32 {
    let mut machine = machine(name, elf);
    let mut length = 0;
    while length < MAX_STEPS {
        let pc = machine.cpu.registers().pc();
        machine.step().unwrap_or_else(|fault| panic!("{name}: step {length} faulted: {fault}"));
        if machine.cpu.registers().pc() == pc {
            return length;
        }
        length += 1;
    }
    panic!("{name}: the program did not reach its end");
}

/// The instruction word at `pc`, after any extension word.
fn instruction(machine: &Machine<Cpux>, pc: u32) -> u16 {
    let word = machine.mem.peek_word(pc).unwrap();
    if (0x1800..0x2000).contains(&word) { machine.mem.peek_word(pc + 2).unwrap() } else { word }
}

/// Run a program on the simulator and on the bare machine, until it
/// reaches an instruction that jumps to itself. Returns the number of
/// instructions compared.
fn compare(name: &str, elf: &[u8]) -> u32 {
    let length = length(name, elf);
    let trace = trace(name, elf, length + 1, true);
    let mut machine = machine(name, elf);
    let mut steps = 0;
    for record in trace.records {
        let before = machine.cpu.registers();
        let pc = before.pc();
        let words: Vec<u16> = (0..4).filter_map(|i| machine.mem.peek_word(pc + 2 * i)).collect();
        match record {
            Record::Step(r) => {
                machine.step().unwrap_or_else(|fault| {
                    panic!("{name}: step {steps}: {words:04x?} at {pc:#07x} faulted: {fault}")
                });
                let mut want = Registers { r };
                let mut got = machine.cpu.registers();
                got.r[2] &= !u32::from(flag::SCG1);
                want.r[2] = simulator_sr(want.r[2]);
                // DADD leaves V undefined, SLAU445I section 4.6.2.16, and so
                // does RLAM, section 4.6.3.16.
                if !machine.cpu.v_defined() {
                    got.r[2] &= !u32::from(flag::V);
                    want.r[2] &= !u32::from(flag::V);
                }
                if got != want && disagreement(instruction(&machine, pc), &got.r, &want.r) {
                    machine.cpu.set_registers(want);
                    got = want;
                }
                assert_eq!(
                    got, want,
                    "{name}: step {steps}: {words:04x?} at {pc:#07x} disagrees\nbefore: {before:05x?}"
                );
                steps += 1;
            }
            Record::Stop(at, message) => {
                panic!("{name}: step {steps}: the simulator stopped at {at:#07x}: {message}")
            }
        }
    }
    assert_eq!(steps, length, "{name}: the simulator ran {steps} steps");
    for &(addr, want) in &trace.ram {
        let got = machine.mem.peek(addr).unwrap();
        assert_eq!(got, want, "{name}: RAM differs at {addr:#07x} after {steps} steps");
    }
    steps
}

/// The address instructions on registers and immediates, over many 20-bit
/// operands: R4 runs through the values in steps of 1357Bh, and R10
/// through others.
#[test]
#[ignore = "needs the msp430-elf-run tracer"]
fn address_arithmetic_runs_as_on_the_simulator() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        "
        mov #0x0400, sp
        mova #0, r4
        mova #0x80000, r10
    loop:
        adda #0x3b297, r10
        mova r4, r5
        adda r10, r5
        mova r4, r5
        suba r10, r5
        cmpa r10, r4
        mova r4, r5
        adda #0xfffff, r5
        suba #0x12345, r5
        cmpa #0x80000, r5
        adda #0x1357b, r4
        cmpa #0xe0000, r4
        jlo loop
        jmp .
        "
    );
    assert!(compare("address", elf) > 120);
}

/// The X-form arithmetic and logic on address-words, words and bytes in
/// registers, which keep or clear their bits 19 to 8 by the size.
///
/// Not DADDX: the operands are not BCD, and the core faults on a digit
/// above 9, as SLAU445I section 4.6.2.16 leaves the result undefined.
#[test]
#[ignore = "needs the msp430-elf-run tracer"]
fn extended_arithmetic_runs_as_on_the_simulator() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        "
        mov #0x0400, sp
        mova #0, r4
        mova #0x8f00f, r10
    loop:
        addx.a #0x2c3b1, r10
        mova r4, r5
        addx.a r10, r5
        mova r4, r5
        addcx.a r10, r5
        mova r4, r5
        subx.a r10, r5
        mova r4, r5
        subcx.a r10, r5
        cmpx.a r10, r4
        mova r4, r5
        andx.a r10, r5
        bitx.a r10, r4
        mova r4, r5
        bicx.a r10, r5
        mova r4, r5
        bisx.a r10, r5
        mova r4, r5
        xorx.a r10, r5
        mova r4, r5
        addx.w r10, r5
        mova r4, r5
        subx.w r10, r5
        mova r4, r5
        xorx.b r10, r5
        mova r4, r5
        movx.w r10, r5
        mova r4, r5
        rrax.a r5
        rrcx.a r5
        rlax.a r5
        rlcx.a r5
        rrax.w r5
        rrcx.b r5
        adda #0x1357b, r4
        cmpa #0xe0000, r4
        jlo loop
        jmp .
        "
    );
    assert!(compare("extended", elf) > 300);
}

/// Repeated X-form instructions, by a count and by a register, with and
/// without the carry, and RRCM, RRAM, RLAM and RRUM by one to four bits.
#[test]
#[ignore = "needs the msp430-elf-run tracer"]
fn repeats_and_rotations_run_as_on_the_simulator() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        "
        mov #0x0400, sp
        mova #0x9a5c3, r4
        mov #0, r8
    loop:
        mova r4, r5
        rpt #3
        rlax.a r5
        mova r4, r6
        rpt #5
        rrcx.w r6
        mova r4, r7
        rpt r8
        rrax.a r7
        mova r4, r9
        rpt #4
        rrux.a r9
        mova r4, r11
        setc
        rpt r8
        addcx.a r4, r11
        mova r4, r12
        rrcm.a #3, r12
        rram.w #2, r12
        rlam.a #4, r12
        rrum.a #1, r12
        rrcm.w #4, r12
        mova r4, r13
        rram.a #4, r13
        rlam.w #1, r13
        rrum.w #3, r13
        adda #0x0b3d7, r4
        inc r8
        cmp #16, r8
        jne loop
        jmp .
        "
    );
    assert!(compare("repeats", elf) > 400);
}

/// MOVA and the X-form instructions on memory below and above 64 KB, in
/// every addressing mode but symbolic, and the MSP430-form indexed mode on
/// a register above 64 KB.
#[test]
#[ignore = "needs the msp430-elf-run tracer"]
fn addressing_above_64k_runs_as_on_the_simulator() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        "
        mov #0x0400, sp
        mova #0x12345, r4
        mova #0x10200, r9
        mova #0x0300, r10
        mova r4, &0x10100
        mova r4, 4(r9)
        mova r4, 0(r10)
        mova &0x10100, r5
        mova 4(r9), r6
        mova @r9, r7
        mova @r10+, r8
        movx.a #0xabcde, &0x10110
        movx.w #0x1234, &0x10114
        movx.b #0x56, &0x10116
        movx.a &0x10110, 8(r9)
        addx.a @r9, 8(r9)
        addx.w #0x1111, 12(r9)
        movx.a #0x54321, -4(r9)
        movx.a -4(r9), r11
        mov 2(r9), r12
        mov r4, 6(r9)
        mov.b r4, 16(r9)
        add @r9+, 20(r9)
        movx.a @r9+, r13
        movx.w @r9+, r14
        movx.b @r9+, r15
        mova #0x10300, r12
        movx.a r4, 0x0010(r12)
        movx.a 0x0010(r12), &0x0310
        mova #0x0310, r5
        movx.w @r5, 0x0020(r12)
        jmp .
        "
    );
    assert!(compare("modes", elf) > 30);
}

/// PUSHM and POPM, PUSHX and POPX, CALLA and RETA, CALL and RET, and
/// branches, to code above 64 KB and back.
///
/// Not POPX.B: the simulator adds 1 to SP, where SLAU445I section 4.6.3.20
/// says "The SP is incremented by two (byte and word operands)". The core
/// follows SLAU445I, which its own tests check.
///
/// Not CALLA 0(Rn): gas 2.46 assembles it as 1300h, RETI. Nor a negative
/// index of CALLA or MOVA: the simulator sign-extends the index word from
/// bit 19, so that 0FFFCh is +0FFFCh rather than -4. SLAU445I section
/// 4.6.4.3: "X is within R5 + 32 K", and section 4.6.4.8: "Index: +- 32
/// K". The core sign-extends it, which its own tests check.
#[test]
#[ignore = "needs the msp430-elf-run tracer"]
fn calls_and_the_stack_run_as_on_the_simulator() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        "
        mov #0x0400, sp
        mova #0x11111, r12
        mova #0x22222, r13
        mova #0x33333, r14
        pushm.a #3, r14
        pushm.w #2, r13
        popm.w #2, r13
        popm.a #3, r14
        pushx.a r12
        pushx.w #0x1234
        pushx.a r14
        popx.a r7
        popx.w r8
        popx.a r9
        calla #up
        mova #up, r5
        calla r5
        mova #table, r6
        calla @r6
        calla @r6+
        mova #table, r6
        calla 4(r6)
        calla &table
        call #low
        mova #back, r11
        bra #far
    back:
        mov #0x0300, r10
        mova #far2, r11
        mova r11, 0(r10)
        bra @r10
        jmp .
    low:
        inc r4
        ret
    table:
        .long up, up
        .section .upper, \"ax\"
    up:
        incx.a r4
        reta
    far:
        incx.a r4
        bra r11
    far2:
        jmp far3
    far3:
        jmp .
        "
    );
    assert!(compare("calls", elf) > 40);
}
