//! The mailbox of the LPC55S69 and the interrupts of its two CPUs, against the
//! user manual, UM11126 rev 2.8, chapter 51, and NXP's SDK.

use microsim_asm::thumb_asm;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;

use crate::bench::{Bench, SYSCON};
use crate::cpu1::start;

const MAILBOX: u32 = 0x4008_B000;
/// The registers of CPU0 and of CPU1: that which requests, and those that set
/// and clear its bits.
const IRQ: [u32; 2] = [MAILBOX + 0x10, MAILBOX];
const SET: [u32; 2] = [MAILBOX + 0x14, MAILBOX + 0x4];
const CLR: [u32; 2] = [MAILBOX + 0x18, MAILBOX + 0x8];
const MUTEX: u32 = MAILBOX + 0xF8;
const MAILBOX_IRQ: u32 = 31;

const AHBCLKCTRLSET: u32 = SYSCON + 0x220;
const PRESETCTRL: u32 = SYSCON + 0x100;
const CLOCK: u32 = 1 << 26;

/// Where each CPU counts its interrupts, by the number of the exception. The
/// first two words are an address and the value that its handler writes there.
const COUNTS: [u32; 2] = [0x2000_0000, 0x2000_1000];

/// A chip whose CPUs both run, with all interrupts enabled, and the clock of
/// the mailbox on.
fn chip() -> Bench {
    let mut b = Bench::running(thumb_asm!(
        cpu = "cortex-m33",
        base = "0x0",
        "
            .word 0x20008000, first
            .fill 14, 4, 0
            .rept 60
            .word handler
            .endr
            .org 0x400
            .word 0x2000A000, second
            .fill 14, 4, 0
            .rept 60
            .word handler
            .endr
            .thumb_func
        first:
            ldr r4, =0x20000000
            b both
            .thumb_func
        second:
            ldr r4, =0x20001000
        both:
            ldr r0, =0xE000E100
            mov r1, #-1
            str r1, [r0]
            str r1, [r0, #4]
            b .
            .thumb_func
        handler:
            mrs r0, ipsr
            ldr r2, [r4, r0, lsl #2]
            add r2, #1
            str r2, [r4, r0, lsl #2]
            ldr r2, [r4]
            ldr r3, [r4, #4]
            str r3, [r2]
            ldr r3, [r2]
            bx lr
        "
    ));
    b.write(AHBCLKCTRLSET, CLOCK);
    start(&mut b);
    b
}

/// How often each CPU had the interrupt `irq`, a while later.
fn interrupts(b: &mut Bench, irq: u32) -> [u32; 2] {
    b.wait(Time::from_us(20)).unwrap();
    COUNTS.map(|counts| b.read(counts + 4 * (16 + irq)))
}

/// Table 1075: "an interrupt request is sent to the CPU1 interrupt controller",
/// by IRQ0, and table 1078 the same of IRQ1 and CPU0. Each CPU's is interrupt
/// 31 in its own NVIC (table 8).
#[test]
fn irq0_interrupts_cpu1_and_irq1_cpu0() {
    for cpu in [0, 1] {
        let mut b = chip();
        b.write(COUNTS[cpu], IRQ[cpu]);
        b.write(SET[cpu], 1 << 9);
        let mut expected = [0; 2];
        expected[cpu] = 1;
        assert_eq!(interrupts(&mut b, MAILBOX_IRQ), expected);
        assert_eq!(b.read(IRQ[cpu]), 0);
    }
}

/// Table 1075: "If any bit is set, an interrupt request is sent".
#[test]
fn the_mailbox_requests_its_interrupt_until_every_bit_is_clear() {
    let mut b = chip();
    // The handler clears one bit of two.
    b.write(COUNTS[1], IRQ[1]);
    b.write(COUNTS[1] + 4, 1 << 31);
    b.write(SET[1], 1 << 31 | 1);
    let [_, before] = interrupts(&mut b, MAILBOX_IRQ);
    let [_, after] = interrupts(&mut b, MAILBOX_IRQ);
    assert!(before > 1 && after > before, "{before} {after}");
    assert_eq!(b.read(IRQ[1]), 1 << 31);
    // Now it clears both.
    b.write(COUNTS[1] + 4, 0);
    let last = interrupts(&mut b, MAILBOX_IRQ);
    assert_eq!((b.read(IRQ[1]), interrupts(&mut b, MAILBOX_IRQ)), (0, last));
}

/// Tables 1075 to 1080.
#[test]
fn the_registers_set_and_clear_the_bits_of_each_cpu() {
    let mut b = Bench::new();
    b.write(AHBCLKCTRLSET, CLOCK);
    for cpu in [0, 1] {
        let other = b.read(IRQ[1 - cpu]);
        b.write(IRQ[cpu], 0xFFFF_0000);
        b.write(SET[cpu], 0x0000_00F1);
        b.write(CLR[cpu], 0x8000_0001);
        assert_eq!(b.read(IRQ[cpu]), 0x7FFF_00F0);
        b.write(IRQ[cpu], 0x5);
        assert_eq!((b.read(IRQ[cpu]), b.read(IRQ[1 - cpu])), (0x5, other));
        for register in [SET[cpu], CLR[cpu]] {
            let fault = b.0.read(register, Size::Word).unwrap_err().to_string();
            assert!(fault.contains("MAILBOX") && fault.contains("only written"), "{fault}");
        }
    }
    let fault = b.0.read(MAILBOX + 0xC, Size::Word).unwrap_err().to_string();
    assert!(fault.contains("MAILBOX") && fault.contains("0xc"), "{fault}");
}

/// Section 51.6.7: "When read for any reason, the current value will be
/// returned and the bit will be cleared. The bit will be set again following
/// any write".
#[test]
fn the_mutex_reads_as_1_once_until_it_is_written() {
    let mut b = Bench::new();
    b.write(AHBCLKCTRLSET, CLOCK);
    assert_eq!([0; 3].map(|_| b.read(MUTEX)), [1, 0, 0]);
    b.write(MUTEX, 0);
    assert_eq!([0; 2].map(|_| b.read(MUTEX)), [1, 0]);
}

/// MAILBOX_RST of PRESETCTRL0 (table 45).
#[test]
fn a_reset_of_the_mailbox_puts_its_registers_back() {
    let mut b = Bench::new();
    b.write(AHBCLKCTRLSET, CLOCK);
    b.write(IRQ[0], 1);
    b.write(IRQ[1], 2);
    b.read(MUTEX);
    b.write(PRESETCTRL, CLOCK);
    b.write(PRESETCTRL, 0);
    assert_eq!([IRQ[0], IRQ[1], MUTEX].map(|register| b.read(register)), [0, 0, 1]);
}

/// Section 4.5.71: "CPU1 has access to all interrupts as CPU0". Each of them
/// has a peripheral's request, here that of the MRT, in its own NVIC.
#[test]
fn a_peripheral_interrupts_both_cpus() {
    const MRT: u32 = 0x4000_D000;
    const MRT_IRQ: u32 = 9;
    let mut b = chip();
    b.write(SYSCON + 0x224, 1);
    for counts in COUNTS {
        b.write(counts, MRT + 0xF8);
        b.write(counts + 4, 0xF);
    }
    // INTEN and one-shot mode, and then the interval.
    b.write(MRT + 0x8, 0b011);
    b.write(MRT, 50);
    assert_eq!(interrupts(&mut b, MRT_IRQ), [1, 1]);
    assert_eq!(interrupts(&mut b, MAILBOX_IRQ), [0, 0]);
}
