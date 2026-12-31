//! The asynchronous Timer/Counter2 in the sleep modes, from DS40002211A
//! section 20.8.
//!
//! The chip runs a loop of SLEEP, which does nothing until a test sets SE in
//! SMCR. TIMER2 OVF counts its interrupts in r20.

use microsim_core::sim::net::{Drive, Electrical};

use super::*;

const EIMSK: u16 = 0x3D;
const SMCR: u16 = 0x53;

// SMCR's SE with SM2:0 of the modes (table 11-2).
const ADC_NOISE_REDUCTION: u8 = 0b001 << 1 | 1;
const POWER_DOWN: u8 = 0b010 << 1 | 1;
const POWER_SAVE: u8 = 0b011 << 1 | 1;

/// INT0's vector, a word address (table 14-1).
const INT0: u16 = 0x02;
/// TIMER2 OVF's vector.
const TIMER2_OVF: u16 = 0x1E;
/// Where the program's loop starts, past the vectors.
const MAIN: u16 = 0x80;

/// A chip with a clock of the watch crystal's frequency on TOSC1 that runs a
/// loop of SLEEP. TIMER2 OVF's handler counts in r20, and clears SE where
/// `once` says, so that the chip sleeps no more. INT0's returns.
fn sleeper(once: bool) -> Standalone {
    let mcu = chip_running(board(), |a: &mut Asm| {
        a.jmp(MAIN);
        a.reti();
        while a.here() < TIMER2_OVF {
            a.nop();
        }
        a.subi(20, 0xFF);
        a.rjmp(MAIN + 4);
        while a.here() < MAIN {
            a.nop();
        }
        // The loop, at MAIN.
        a.sei();
        a.sleep();
        a.nop();
        a.rjmp(MAIN + 1);
        // TIMER2 OVF's handler goes on at MAIN + 4.
        if once {
            a.ldi(16, 0);
            a.out(SMCR - 0x20, 16);
        }
        a.reti();
    });
    clock_on_tosc1(mcu, WATCH_HZ)
}

/// Step until the CPU is at the word address `pc`, and return the cycle.
fn step_to_pc(mcu: &mut Standalone, pc: u16) -> u64 {
    for _ in 0..100_000 {
        mcu.step().unwrap();
        if mcu.cpu.pc == u32::from(pc) {
            return mcu.cycles();
        }
    }
    panic!("never reached {pc:#x}");
}

/// A sleeper whose Timer/Counter2 counts TOSC1 undivided and overflows from
/// 0xFD, which it is written, with TOIE2. The time of that write.
fn overflowing(once: bool) -> (Standalone, Time) {
    let mut mcu = sleeper(once);
    clock_select(&mut mcu);
    start(&mut mcu, 0, UNDIVIDED);
    let written = now(&mcu);
    write(&mut mcu, TCNT2, 0xFD);
    until(&mut mcu, ASSR, |assr| assr & BUSY == 0);
    write(&mut mcu, TIFR2, 0x07);
    write(&mut mcu, TIMSK2, TOV2);
    (mcu, written)
}

/// The write latches at the second rise of TOSC1 after it, and the counter
/// then overflows at the third count, the fifth rise.
const OVERFLOW_RISE: u64 = 5;

/// Awake, TOV2 requests its interrupt [`SYNCHRONISED_AFTER`] cycles after the
/// edge that sees the overflow.
#[test]
fn awake_tov2_requests_its_interrupt_as_tcnt2_wraps() {
    let (mut mcu, written) = overflowing(true);
    let rises = tosc1(&mcu);
    let taken = step_to_pc(&mut mcu, TIMER2_OVF);
    let raised = seeing(&mcu, rises, written, OVERFLOW_RISE) + SYNCHRONISED_AFTER;
    assert!((raised..raised + 10).contains(&taken), "{taken} after {raised}");
}

/// Section 20.8: "When the interrupt condition is met, the wake up process is
/// started on the following cycle of the timer clock". The ADC noise
/// reduction mode keeps the main clock, so the CPU takes the interrupt
/// as soon as it wakes.
// TODO: measure on hardware whether the following cycle is one of TOSC1 or
// of the prescaled clock.
#[test]
fn tov2_wakes_the_chip_from_adc_noise_reduction_mode_at_the_following_rise() {
    let (mut mcu, written) = overflowing(true);
    let rises = tosc1(&mcu);
    write(&mut mcu, SMCR, ADC_NOISE_REDUCTION);
    let taken = step_to_pc(&mut mcu, TIMER2_OVF);
    let woken = seeing(&mcu, rises, written, OVERFLOW_RISE + 1) + SYNCHRONISED_AFTER;
    assert!((woken..woken + 16).contains(&taken), "{taken} after {woken}");
}

/// Table 11-1: Timer/Counter2 wakes the chip from power-save mode, which stops
/// the main clock. It takes the interrupt after the clock's start-up time.
#[test]
fn tov2_wakes_the_chip_from_power_save_mode() {
    let (mut mcu, written) = overflowing(true);
    let rises = tosc1(&mcu);
    write(&mut mcu, SMCR, POWER_SAVE);
    let taken = step_to_pc(&mut mcu, TIMER2_OVF);
    let woken = seeing(&mcu, rises, written, OVERFLOW_RISE + 1) + SYNCHRONISED_AFTER;
    assert!(taken > woken, "{taken} after {woken}");
    mcu.step().unwrap();
    assert_eq!(mcu.cpu.r[20], 1);
}

/// Section 20.8: after a wake from power-save mode "TCNT2 will read as the
/// previous value (before entering sleep) until the next rising TOSC1 edge".
/// The counter counted at the overflow and the following rise meanwhile.
#[test]
fn tcnt2_reads_as_before_sleep_until_the_next_rise_after_the_wake() {
    let (mut mcu, _) = overflowing(true);
    let rises = tosc1(&mcu);
    write(&mut mcu, SMCR, ADC_NOISE_REDUCTION);
    step_to_pc(&mut mcu, TIMER2_OVF);
    assert_eq!(read(&mut mcu, TCNT2), 0xFD);
    let next = seeing(&mcu, rises, now(&mcu), 1) + SYNCHRONISED_AFTER;
    step_to(&mut mcu, next - 1);
    assert_eq!(read(&mut mcu, TCNT2), 0xFD);
    mcu.step().unwrap();
    assert_eq!(read(&mut mcu, TCNT2), 0x02);
}

/// Section 20.8: re-entering power-save or ADC noise reduction mode less than
/// a cycle of TOSC1 after a wake by the timer, "the interrupt will not occur,
/// and the device will fail to wake up". DS40002061B section 18.9 has "the
/// interrupt will immediately occur and the device wake up again" instead.
#[test]
fn sleeping_again_within_a_cycle_of_tosc1_after_the_timer_woke_the_chip_faults() {
    let (mut mcu, _) = overflowing(false);
    write(&mut mcu, SMCR, ADC_NOISE_REDUCTION);
    let what = "a sleep mode less than a cycle of TOSC1 after the Timer/Counter woke the chip from \
                one (ASSR ASn)";
    assert_eq!(mcu.run(200_000), Err(undefined(what)));
}

/// Section 20.8: entering power-save or ADC noise reduction mode while a
/// write waits, "the MCU will enter sleep mode before the changes are
/// effective", and with one of OCR2x "the device will never receive a compare
/// match interrupt".
#[test]
fn sleeping_with_a_write_waiting_and_an_interrupt_enabled_faults() {
    let (mut mcu, _) = overflowing(true);
    write(&mut mcu, OCR2A, 0x40);
    write(&mut mcu, SMCR, POWER_SAVE);
    let what = "a sleep mode that the Timer/Counter is to wake the chip from while a write of it \
                waits for TOSC1 (ASSR, TIMSKn)";
    assert_eq!(mcu.run(1000), Err(undefined(what)));
}

/// Section 20.8: the oscillator stops in power-down mode, and "the contents of
/// all Timer/Counter2 Registers must be considered lost after a wake-up".
/// What its interrupts do then the datasheet does not say.
#[test]
fn power_down_with_an_interrupt_of_timer2_enabled_faults() {
    let (mut mcu, _) = overflowing(true);
    write(&mut mcu, SMCR, POWER_DOWN);
    let what = "power-down or standby mode, which stop the Timer/Counter's oscillator, with its \
                interrupts enabled or a write waiting for TOSC1 (ASSR ASn, TIMSKn)";
    assert_eq!(mcu.run(1000), Err(undefined(what)));
}

/// Section 20.8: after power-down mode the registers are lost, and a read of
/// one faults until it is written. Written again, the timer counts.
#[test]
fn timer2_counts_again_after_power_down_once_its_registers_are_written() {
    let (mut mcu, _) = overflowing(true);
    write(&mut mcu, TIMSK2, 0);
    // INT0, on PD0 (table 13-12), wakes the chip at its low level.
    let pd0 = mcu.pad("PD0").unwrap();
    let int0 =
        mcu.sim.component_build("U2", None).on(mcu.rails).driver_add(pd0, Electrical::PLACEHOLDER);
    mcu.drive(int0, Drive::High);
    write(&mut mcu, EIMSK, 1);
    write(&mut mcu, SMCR, POWER_DOWN);
    mcu.run(1000).unwrap();
    let what = "a read of a register of the Timer/Counter that a switch of ASn may have corrupted, \
                before it is written (ASSR)";
    assert_eq!(get(&mut mcu, TCNT2), Err(undefined(what)));
    mcu.drive(int0, Drive::Low);
    step_to_pc(&mut mcu, INT0);
    write(&mut mcu, EIMSK, 0);
    write(&mut mcu, SMCR, 0);
    mcu.drive(int0, Drive::High);
    start(&mut mcu, 0, UNDIVIDED);
    let from = read(&mut mcu, TCNT2);
    until(&mut mcu, TCNT2, |tcnt| tcnt == from.wrapping_add(3));
}
