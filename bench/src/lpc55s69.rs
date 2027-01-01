//! The LPC55S69's pins, on one of its CPUs and on both.

use microsim_core::sim::{Stop, Time};

use crate::benchmark::{Benchmark, Run, Work};
use crate::boards::{self, lpc55s69_asm};

pub const BENCHMARKS: &[Benchmark] = &[
    Benchmark { name: "lpc55s69/toggle", prepare: || toggle(TOGGLE, &["PIO0_2"]) },
    Benchmark { name: "lpc55s69/toggle-both", prepare: || toggle(BOTH, &["PIO0_2", "PIO0_3"]) },
];

/// Runs `elf`, which toggles each of `pins` all the time.
fn toggle(elf: &[u8], pins: &'static [&str]) -> Run {
    let mut mcu = boards::lpc55s69(elf);
    Box::new(move || {
        assert_eq!(mcu.run_until(Time::from_ms(10)), Ok(Stop::Deadline));
        for pin in pins {
            let changes = mcu.nets().history(mcu.pad(pin).unwrap()).len();
            assert!(changes > 1000, "{pin} changed only {changes} times");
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
