//! The LPC55S69's pins, on one of its CPUs and on both, and a CPU that waits
//! for a timer in a loop.

use microsim_core::sim::{Stop, Time};

use crate::benchmark::{Benchmark, Run, Work};
use crate::boards::{self, lpc55s69_asm};

pub const BENCHMARKS: &[Benchmark] = &[
    Benchmark { name: "lpc55s69/toggle", prepare: || toggle(TOGGLE, &["PIO0_2"], 1000) },
    Benchmark {
        name: "lpc55s69/toggle-both",
        prepare: || toggle(BOTH, &["PIO0_2", "PIO0_3"], 1000),
    },
    Benchmark { name: "lpc55s69/timer-wait", prepare: || toggle(WAIT, &["PIO0_2"], 9) },
];

/// Runs `elf`, which toggles each of `pins` more than `least` times.
fn toggle(elf: &[u8], pins: &'static [&str], least: usize) -> Run {
    let mut mcu = boards::lpc55s69(elf);
    Box::new(move || {
        assert_eq!(mcu.run_until(Time::from_ms(10)), Ok(Stop::Deadline));
        for pin in pins {
            let changes = mcu.nets().history(mcu.pad(pin).unwrap()).len();
            assert!(changes > least, "{pin} changed only {changes} times");
        }
        Work::cycles(mcu.cycles())
    })
}

/// CPU0 toggles PIO0_2, and CPU1 is in reset.
const TOGGLE: &[u8] = lpc55s69_asm!(
    "
        .word 0x20008000, main
        .fill 62, 4, 0
        .thumb_func
    main:
        mov r0, #0x40000000     @ SYSCON
        mov r1, #0x6000
        str r1, [r0, #0x220]    @ AHBCLKCTRLSET0: IOCON and GPIO0
        ldr r0, =0x40001000     @ IOCON
        mov r1, #0x100          @ a GPIO, digital
        str r1, [r0, #0x08]     @ PIO0_2
        ldr r0, =0x4008E000     @ GPIO
        movs r1, #4
        str r1, [r0, #0x380]    @ DIRSET0
    1:  str r1, [r0, #0x300]    @ NOT0
        b 1b
    "
);

/// CPU0 toggles PIO0_2, and CPU1 PIO0_3.
const BOTH: &[u8] = lpc55s69_asm!(
    "
        .word 0x20008000, main
        .fill 62, 4, 0
        .thumb_func
    main:
        mov r0, #0x40000000     @ SYSCON
        mov r1, #0x6000
        str r1, [r0, #0x220]    @ AHBCLKCTRLSET0: IOCON and GPIO0
        ldr r2, =0x40001000     @ IOCON
        mov r1, #0x100          @ a GPIO, digital
        str r1, [r2, #0x08]     @ PIO0_2
        str r1, [r2, #0x0C]     @ PIO0_3
        movs r1, #6
        str r1, [r0, #0xFD4]    @ CPUCFG: CPU1ENABLE
        mov r1, #0x200
        str r1, [r0, #0x804]    @ CPBOOT: the vector table of CPU1
        ldr r1, [r0, #0x800]    @ CPUCTRL
        ldr r2, =0xC0C48028     @ the key, CPU1RSTEN and CPU1CLKEN
        orrs r1, r2
        str r1, [r0, #0x800]
        bics r1, r1, #0x20      @ out of reset
        str r1, [r0, #0x800]
        ldr r0, =0x4008E000     @ GPIO
        movs r1, #4
    toggle:
        str r1, [r0, #0x380]    @ DIRSET0
    1:  str r1, [r0, #0x300]    @ NOT0
        b 1b
        .pool

        .org 0x200
        .word 0x2000A000, second
        .thumb_func
    second:
        ldr r0, =0x4008E000     @ GPIO
        movs r1, #8
        b toggle
    "
);

/// CPU0 reads the flag of CTIMER0 until it is set, and then toggles PIO0_2.
/// That is every millisecond.
const WAIT: &[u8] = lpc55s69_asm!(
    "
        .word 0x20008000, main
        .fill 62, 4, 0
        .thumb_func
    main:
        mov r0, #0x40000000     @ SYSCON
        mov r1, #0x6000
        str r1, [r0, #0x220]    @ AHBCLKCTRLSET0: IOCON and GPIO0
        mov r1, #0x04000000
        str r1, [r0, #0x224]    @ AHBCLKCTRLSET1: CTIMER0
        movs r1, #0
        str r1, [r0, #0x26C]    @ CTIMERCLKSEL0: the main clock
        ldr r0, =0x40001000     @ IOCON
        mov r1, #0x100          @ a GPIO, digital
        str r1, [r0, #0x08]     @ PIO0_2
        ldr r0, =0x4008E000     @ GPIO
        movs r1, #4
        str r1, [r0, #0x380]    @ DIRSET0
        ldr r2, =0x40008000     @ CTIMER0
        ldr r3, =11999
        str r3, [r2, #0x18]     @ MR0
        movs r3, #3
        str r3, [r2, #0x14]     @ MCR: MR0I and MR0R
        movs r3, #1
        str r3, [r2, #0x04]     @ TCR: CEN
    1:  ldr r4, [r2]            @ IR
        tst r4, r3              @ MR0INT
        beq 1b
        str r3, [r2]
        str r1, [r0, #0x300]    @ NOT0
        b 1b
    "
);
