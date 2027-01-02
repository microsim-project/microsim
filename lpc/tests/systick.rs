//! SysTick of the LPC55S69's CPUs on the reference clock that SYSCON gives it,
//! against the user manual, UM11126 rev 2.8.

use microsim_asm::thumb_asm;
use microsim_core::FindingKind;
use microsim_core::sim::Time;

use crate::bench::{Bench, SYSCON};
use crate::cpu1;

const SYSTICKCLKSEL: u32 = SYSCON + 0x260;
const SYSTICKCLKDIV: u32 = SYSCON + 0x300;
const AHBCLKDIV: u32 = SYSCON + 0x380;
const FMCCR: u32 = SYSCON + 0x400;
const CLOCK_CTRL: u32 = SYSCON + 0xA18;
const FRO1MHZ_CLK_ENA: u32 = 1 << 6;

/// What the program has for each CPU: what it writes to SYST_CSR once that is
/// not 0, how often its handler ran, and what SYST_CVR last read as. Those of
/// CPU1 are [`cpu1::TABLE`] further on.
const CSR: u32 = 0x2000_1000;
const COUNT: u32 = CSR + 4;
const CURRENT: u32 = CSR + 8;
/// ENABLE and TICKINT of SYST_CSR, with CLKSOURCE clear.
const START: u32 = 3;
/// SLEEP has the program sleep between two interrupts.
const SLEEP: u32 = 1 << 31;

/// A chip on both of whose CPUs, once CPU1 runs, SysTick goes round in 100 of
/// its clocks.
fn bench() -> Bench {
    Bench::running(thumb_asm!(
        cpu = "cortex-m33",
        base = "0x0",
        "
            .word 0x20008000, main
            .fill 13, 4, 0
            .word tick
            .org 0x400
            .word 0x2000A000, main
            .fill 13, 4, 0
            .word tick
            .thumb_func
        main:
            ldr r1, =0xE000ED08
            ldr r2, [r1]
            ldr r0, =0x20001000
            add r0, r2
            ldr r4, =0xE000E010
            mov r1, #99
            str r1, [r4, #4]
            str r1, [r4, #8]
        1:
            ldr r1, [r0]
            cmp r1, #0
            beq 1b
            bic r2, r1, #0x80000000
            str r2, [r4]
        2:
            ldr r2, [r4, #8]
            str r2, [r0, #8]
            cmp r1, #0
            bpl 2b
            wfi
            b 2b
            .thumb_func
        tick:
            ldr r2, [r0, #4]
            add r2, #1
            str r2, [r0, #4]
            bx lr
        "
    ))
}

/// How often SysTick of CPU0 comes round in `time`.
fn rounds(b: &mut Bench, time: Time) -> u32 {
    let before = b.read(COUNT);
    b.wait(time).unwrap();
    b.read(COUNT) - before
}

/// Table 64: "FRO 1MHz clock", "Oscillator 32 kHz clock" and "System Tick 0
/// divided clock", which table 91 divides by one more than DIV. The main clock
/// is 12 MHz.
#[test]
fn systick_counts_the_clock_that_syscon_selects() {
    for sleeps in [0, SLEEP] {
        for (select, divider, rounds_of_100) in [(1, 0, 100), (2, 0, 3), (0, 11, 100), (0, 4, 240)]
        {
            let mut b = bench();
            b.write(CLOCK_CTRL, FRO1MHZ_CLK_ENA);
            b.write(SYSTICKCLKDIV, divider);
            b.write(SYSTICKCLKSEL, select);
            assert_eq!((b.read(SYSTICKCLKDIV), b.read(SYSTICKCLKSEL)), (divider, select));
            b.write(CSR, START | sleeps);
            b.wait(Time::from_us(1)).unwrap();
            let seen = rounds(&mut b, Time::from_us(10_000));
            assert!(seen.abs_diff(rounds_of_100) <= 1, "{select} / {divider}: {seen}");
            assert_eq!(b.findings(), []);
        }
    }
}

/// Table 65: SYSTICKCLKSEL1 and SYSTICKCLKDIV1 are CPU1's.
#[test]
fn systick_of_cpu1_has_a_clock_of_its_own() {
    let mut b = bench();
    b.write(CLOCK_CTRL, FRO1MHZ_CLK_ENA);
    b.write(SYSTICKCLKSEL, 1);
    b.write(SYSTICKCLKDIV + 4, 23);
    b.write(SYSTICKCLKSEL + 4, 0);
    cpu1::start(&mut b);
    b.write(CSR, START | SLEEP);
    b.write(CSR + cpu1::TABLE, START | SLEEP);
    b.wait(Time::from_us(10_020)).unwrap();
    assert_eq!((b.read(COUNT), b.read(COUNT + cpu1::TABLE)), (100, 50));
}

/// Section 28.5.1: with CLKSOURCE set, "the CPU clock is selected".
#[test]
fn systick_on_the_cpu_clock_does_not_need_the_reference() {
    let mut b = bench();
    b.write(CSR, START | 1 << 2);
    b.wait(Time::from_us(1)).unwrap();
    assert!(rounds(&mut b, Time::from_us(1_000)).abs_diff(120) <= 1);
    assert_eq!(b.findings(), []);
}

/// The reference clock goes on as it was when the CPU clock changes, also while
/// the CPU sleeps.
#[test]
fn a_change_of_the_cpu_clock_leaves_the_reference_as_it_is() {
    for sleeps in [0, SLEEP] {
        let mut b = bench();
        b.write(CLOCK_CTRL, FRO1MHZ_CLK_ENA);
        b.write(SYSTICKCLKSEL, 1);
        b.write(FMCCR, 1 << 12 | 0x1A);
        b.write(CSR, START | sleeps);
        b.wait(Time::from_us(50)).unwrap();
        b.write(AHBCLKDIV, 2);
        assert_eq!(rounds(&mut b, Time::from_us(1_000)), 10);
        b.write(AHBCLKDIV, 0);
        assert_eq!(rounds(&mut b, Time::from_us(1_000)), 10);
    }
}

/// Table 64: "No clock". Table 91: HALT, which is set after reset.
#[test]
fn systick_holds_its_count_while_its_clock_is_stopped() {
    let mut b = bench();
    b.write(CLOCK_CTRL, FRO1MHZ_CLK_ENA);
    b.write(SYSTICKCLKSEL, 1);
    b.write(CSR, START);
    b.wait(Time::from_us(250)).unwrap();
    b.write(SYSTICKCLKSEL, 7);
    b.wait(Time::from_us(10)).unwrap();
    let held = b.read(CURRENT);
    assert!(held > 0);
    assert_eq!(rounds(&mut b, Time::from_us(1_000)), 0);
    assert_eq!(b.read(CURRENT), held);
    // The divided clock is halted.
    b.write(SYSTICKCLKSEL, 0);
    assert_eq!(rounds(&mut b, Time::from_us(1_000)), 0);
    b.write(SYSTICKCLKSEL, 1);
    b.wait(Time::from_us(u64::from(held) + 20)).unwrap();
    assert_eq!(b.read(COUNT), 3);
}

/// Table 64: SEL is 0x7, "No clock", after reset. SysTick never counts then.
#[test]
fn enabling_systick_without_a_clock_is_a_finding() {
    let mut b = bench();
    b.0.sim.allow(FindingKind::ClockStopped);
    b.write(CSR, START);
    b.wait(Time::from_us(100)).unwrap();
    assert_eq!(b.read(COUNT), 0);
    let found = b.findings();
    assert_eq!(found, [(FindingKind::ClockStopped, "SysTick")]);
}

/// Table 576: "When the output of the main clock divider is selected as the
/// clock source, the CPU clock must be at least 2.5 times faster than the
/// divider output."
#[test]
fn a_divided_clock_above_two_fifths_of_the_cpu_clock_is_a_finding() {
    for (divider, found) in [(1, 1), (2, 0)] {
        let mut b = bench();
        b.0.sim.allow(FindingKind::SpeedGrade);
        b.write(SYSTICKCLKSEL, 0);
        b.write(SYSTICKCLKDIV, divider);
        let kinds: Vec<_> = b.findings().into_iter().map(|(kind, _)| kind).collect();
        assert_eq!(kinds, vec![FindingKind::SpeedGrade; found], "{divider}");
    }
}

/// Tables 64 and 91: bits 3 and 28 are reserved.
#[test]
fn reserved_bits_of_the_systick_clocks_are_faults() {
    for (addr, value) in [(SYSTICKCLKSEL, 8), (SYSTICKCLKDIV, 1 << 28)] {
        assert!(bench().refusal(addr, value).contains("a reserved bit"));
    }
}
