//! CPU1 of the LPC55S69, which SYSCON starts and stops, against the user
//! manual, UM11126 rev 2.8, and NXP's SDK.

use microsim_asm::thumb_asm;
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::Time;

use crate::bench::{Bench, PMC, SYSCON};

pub const CPUCTRL: u32 = SYSCON + 0x800;
pub const CPBOOT: u32 = SYSCON + 0x804;
pub const CPUCFG: u32 = SYSCON + 0xFD4;
/// Fields of CPUCTRL, with the key that a write needs, and of CPUCFG.
const CLKEN: u32 = 1 << 3;
const RSTEN: u32 = 1 << 5;
const KEY: u32 = 0xC0C4_0000;
const ENABLE: u32 = 1 << 2;

/// Where CPU1's vector table is in the programs here.
pub const TABLE: u32 = 0x400;
/// What a program of CPU1 leaves for the test.
const SEEN: u32 = 0x2000_1000;

/// A chip whose CPU0 does nothing, and whose CPU1 is in reset. Once it runs, it
/// counts its starts and its turns of a loop, and leaves its CPUID, its VTOR,
/// its first stack pointer and its MPU_TYPE.
fn chip() -> Bench {
    Bench::running(thumb_asm!(
        cpu = "cortex-m33",
        base = "0x0",
        "
            .word 0x20008000, first
            .org 0x100
            .thumb_func
        first:
            b .
            .org 0x400
            .word 0x2000A000, second
            .thumb_func
        second:
            ldr r0, =0x20001000
            ldr r1, [r0]
            add r1, #1
            str r1, [r0]
            ldr r1, =0xE000ED00
            ldr r2, [r1]
            str r2, [r0, #8]
            ldr r2, [r1, #8]
            str r2, [r0, #12]
            str sp, [r0, #16]
            ldr r2, [r1, #0x90]
            str r2, [r0, #20]
        1:
            ldr r1, [r0, #4]
            add r1, #1
            str r1, [r0, #4]
            b 1b
        "
    ))
}

/// Start CPU1 as `mcmgr_start_core_internal` of NXP's multicore manager does.
pub fn start(b: &mut Bench) {
    start_at(b, TABLE);
}

/// The same with its vector table at `table`.
pub fn start_at(b: &mut Bench, table: u32) {
    let config = b.read(CPUCFG);
    b.write(CPUCFG, config | ENABLE);
    b.write(CPBOOT, table);
    let control = b.read(CPUCTRL) | 0xC0C4_8000;
    b.write(CPUCTRL, control | RSTEN | CLKEN);
    b.write(CPUCTRL, (control | CLKEN) & !RSTEN);
    b.wait(Time::from_us(10)).unwrap();
}

fn starts(b: &mut Bench) -> u32 {
    b.read(SEEN)
}

/// Whether CPU1 goes round its loop.
fn runs(b: &mut Bench) -> bool {
    b.wait(Time::from_us(10)).unwrap();
    let turns = b.read(SEEN + 4);
    b.wait(Time::from_us(10)).unwrap();
    b.read(SEEN + 4) != turns
}

/// Section 4.5.71: "CPU1 is in reset and stays disabled until CPU0 decides to
/// release it from reset". Tables 136, 137 and 152 have the values after reset,
/// with CPU1CLKEN and CPU1RSTEN at 1.
#[test]
fn cpu1_is_in_reset_after_that_of_the_chip() {
    let mut b = chip();
    assert_eq!(b.read(CPUCTRL) & (CLKEN | RSTEN), CLKEN | RSTEN);
    assert_eq!((b.read(CPBOOT), b.read(CPUCFG)), (0, 0x2));
    b.wait(Time::from_ms(1)).unwrap();
    assert_eq!(starts(&mut b), 0);
}

/// Section 4.5.72: "CPBOOT sets CPU1 Vector Table Offset Register", and "the
/// CPU1 stack pointer is the first entry and the execution address is in the
/// second entry". Section 1.7: CPU1 has no MPU. Its CPUID is that of CPU0, as
/// "a second instance of Cortex M33".
#[test]
fn cpu1_starts_from_the_vector_table_at_cpboot() {
    let mut b = chip();
    start(&mut b);
    assert_eq!(starts(&mut b), 1);
    let seen = [8, 12, 16, 20].map(|offset| b.read(SEEN + offset));
    assert_eq!(seen, [0x410F_D213, TABLE, 0x2000_A000, 0]);
    assert!(runs(&mut b));
}

/// Table 136 has 0 for a clock that is on and 1 for one that is off, and 0 for
/// a CPU1 in reset and 1 for one that is not. By that it would run after reset,
/// against section 4.5.71. NXP's header `PERI_SYSCON.h` and its multicore
/// manager have them the other way round, which the model follows. By table 152
/// CPU1ENABLE has to be set too.
#[test]
fn cpu1_runs_with_its_clock_out_of_reset_and_enabled() {
    for (control, config, expected) in [
        (CLKEN, ENABLE, true),
        (CLKEN | RSTEN, ENABLE, false),
        (RSTEN, ENABLE, false),
        (0, ENABLE, false),
        (CLKEN, 0, false),
    ] {
        for config_first in [true, false] {
            let mut b = chip();
            b.write(CPBOOT, TABLE);
            let mut writes = [(CPUCFG, config), (CPUCTRL, KEY | control)];
            if !config_first {
                writes.reverse();
            }
            for (register, value) in writes {
                b.write(register, value);
            }
            assert_eq!(runs(&mut b), expected, "{control:#x} {config:#x}");
            assert_eq!(b.read(CPUCTRL) & (CLKEN | RSTEN), control);
        }
    }
}

/// Table 136: "Must be written as 0xC0C4 for the write to have an effect".
#[test]
fn a_write_of_cpuctrl_without_its_key_does_nothing() {
    let mut b = chip();
    b.write(CPUCFG, ENABLE);
    b.write(CPBOOT, TABLE);
    for key in [0, 0xC0C5_0000, 0xFFFF_0000] {
        b.write(CPUCTRL, key | CLKEN);
        assert_eq!(b.read(CPUCTRL) & (CLKEN | RSTEN), CLKEN | RSTEN);
        assert!(!runs(&mut b));
    }
}

/// As `mcmgr_stop_core_internal` of NXP's multicore manager stops CPU1, and
/// then starts it again.
#[test]
fn cpu1_starts_anew_after_it_was_held_in_reset() {
    let mut b = chip();
    start(&mut b);
    let control = b.read(CPUCTRL) | 0xC0C4_8000;
    b.write(CPUCTRL, (control | RSTEN) & !CLKEN);
    assert!(!runs(&mut b));
    start(&mut b);
    assert!(runs(&mut b));
    assert_eq!(starts(&mut b), 2);
    // Table 152: "CPU1 is disabled (Processor in reset)".
    b.write(CPUCFG, 0);
    assert!(!runs(&mut b));
    b.write(CPUCFG, ENABLE);
    assert!(runs(&mut b));
    assert_eq!(starts(&mut b), 3);
}

/// A write of CPUCTRL that changes nothing for CPU1 leaves it alone, and so
/// does one of CPBOOT.
#[test]
fn cpu1_runs_on_while_its_registers_say_the_same() {
    let mut b = chip();
    start(&mut b);
    b.write(CPUCTRL, KEY | CLKEN);
    b.write(CPUCFG, ENABLE | 0x2);
    b.write(CPBOOT, 0x800);
    assert!(runs(&mut b));
    assert_eq!((starts(&mut b), b.read(CPBOOT)), (1, 0x800));
}

/// Section 4.5.71 has CPU1 sleep before its clock is turned off, and does not
/// say what it does then. The reserved bits are those of tables 136 and 152.
#[test]
fn what_the_manual_does_not_say_of_cpu1_is_a_fault() {
    let mut b = chip();
    start(&mut b);
    assert!(b.refusal(CPUCTRL, KEY).contains("turning the clock of CPU1 off"));
    for bit in [0, 1, 4, 6, 14] {
        assert!(chip().refusal(CPUCTRL, KEY | 1 << bit).contains("reserved"), "{bit}");
    }
    assert!(chip().refusal(CPUCFG, 1 << 3).contains("reserved"));
    let fault = chip().0.read(SYSCON + 0x80C, Size::Word).unwrap_err().to_string();
    assert!(fault.contains("CPSTAT"), "{fault}");
}

/// Section 4.5.72: the vector table is "128 byte aligned".
#[test]
fn cpu1_needs_an_aligned_vector_table_in_a_memory_that_it_can_read() {
    let fault = |table| {
        let mut b = chip();
        b.write(SYSCON + 0x240, 1 << 3);
        b.write(CPUCFG, ENABLE);
        b.write(CPBOOT, table);
        let started = b.0.write(CPUCTRL, Size::Word, KEY | CLKEN);
        started.and_then(|()| b.wait(Time::from_us(1))).unwrap_err().to_string()
    };
    assert!(fault(TABLE + 0x40).contains("CPBOOT"));
    assert!(fault(0x2001_0000).contains("whose clock is off"), "SRAM 1");
    assert!(fault(0x0800_0000).contains("outside memory at 0x8000000"));
}

/// A reset of the chip holds CPU1 in reset again, also one that it asks for
/// itself: AIRCR.SYSRESETREQ of either CPU is a SYSTEMRESET
/// (section 13.4.13).
#[test]
fn a_reset_of_the_chip_stops_cpu1() {
    let mut b = chip();
    start(&mut b);
    b.0.reset(Reset::External).unwrap();
    assert!(!runs(&mut b));
    assert_eq!((b.read(CPUCTRL) & RSTEN, b.read(CPBOOT), b.read(CPUCFG)), (RSTEN, 0, 2));
    start(&mut b);
    assert!(runs(&mut b));

    let mut b = Bench::running(thumb_asm!(
        cpu = "cortex-m33",
        base = "0x0",
        "
            .word 0x20008000, first
            .org 0x100
            .thumb_func
        first:
            b .
            .org 0x400
            .word 0x2000A000, second
            .thumb_func
        second:
            ldr r0, =0xE000ED0C
            ldr r1, =0x05FA0004
            str r1, [r0]
            b .
        "
    ));
    start(&mut b);
    b.wait(Time::from_us(10)).unwrap();
    assert_eq!((b.read(PMC + 0x84), b.read(CPBOOT)), (1 << 7, 0));
}

/// Section 1.7: "The configuration of this instance does not include MPU, FPU,
/// DSP". The program of each CPU runs UADD8, or VMOV if a test sets a word, and
/// its HardFault handler leaves a mark.
#[test]
fn cpu1_has_no_dsp_instructions_and_no_fpu() {
    for float in [0, 1] {
        let mut b = Bench::running(thumb_asm!(
            cpu = "cortex-m33",
            base = "0x0",
            "
                .fpu fpv5-sp-d16
                .word 0x20008000, first, 0, fault
                .org 0x100
                .thumb_func
            first:
                ldr r4, =0x20001000
            1:
                ldr r2, [r4, #4]
                cmp r2, #0
                beq 1b
                b both
                .org 0x400
                .word 0x2000A000, second, 0, fault
                .thumb_func
            second:
                ldr r4, =0x20002000
                ldr r0, =0x20001000
                ldr r2, [r0, #4]
            both:
                ldr r0, =0xE000ED88 // CPACR
                mov r1, #0xF00000
                str r1, [r0]
                cmp r2, #1
                beq 2f
                vmov s0, r0
                b 3f
            2:
                uadd8 r0, r0, r0
            3:
                mov r1, #1
                str r1, [r4]
                b .
                .thumb_func
            fault:
                mov r1, #2
                str r1, [r4]
                b .
            "
        ));
        b.write(SEEN + 4, 1 + float);
        start(&mut b);
        assert_eq!((b.read(SEEN), b.read(SEEN + 0x1000)), (1, 2), "{float}");
    }
}
