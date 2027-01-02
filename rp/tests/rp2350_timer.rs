//! The RP2350's two timers.
//!
//! Section and table numbers are those of the RP2350 datasheet, build
//! f6dffdf503a8. What they have in common with the RP2040's has tests of its
//! own in `src/timer.rs` too.

use microsim_core::sim::Time;
use microsim_riscv::Size::Word;
use microsim_rp::rp2350::{Standalone, Stop};

use crate::rp2350::{CLR, asm, unmodelled, with, x};

const TIMER0: u32 = 0x400B_0000;
const TIMER1: u32 = 0x400B_8000;
const TIMEHW: u32 = 0x00;
const TIMELW: u32 = 0x04;
const TIMEHR: u32 = 0x08;
const TIMELR: u32 = 0x0C;
const ALARM0: u32 = 0x10;
const ARMED: u32 = 0x20;
const TIMERAWH: u32 = 0x24;
const TIMERAWL: u32 = 0x28;
const DBGPAUSE: u32 = 0x2C;
const PAUSE: u32 = 0x30;
const LOCKED: u32 = 0x34;
const SOURCE: u32 = 0x38;
const INTR: u32 = 0x3C;
const INTE: u32 = 0x40;
const INTF: u32 = 0x44;
const INTS: u32 = 0x48;

const RESET: u32 = 0x4002_0000;
/// TIMER0 and TIMER1 in RESET (table 536).
const TIMERS: u32 = 0b11 << 23;

/// CTRL of TIMER0's tick generator, with CYCLES after it. TIMER1's follow
/// (table 649).
const TICKS: u32 = 0x4010_8018;
const CLK_REF_DIV: u32 = 0x4001_0034;

fn read(mcu: &mut Standalone, addr: u32) -> u32 {
    mcu.read(addr, Word).unwrap()
}

fn write(mcu: &mut Standalone, addr: u32, value: u32) {
    mcu.write(addr, Word, value).unwrap();
}

/// Start the tick generator of the timer `index` with `cycles` of the ring
/// oscillator's 11 MHz to a tick.
fn tick(mcu: &mut Standalone, index: u32, cycles: u32) {
    let ctrl = TICKS + 0xC * index;
    write(mcu, ctrl, 0);
    write(mcu, ctrl + 4, cycles);
    write(mcu, ctrl, 1);
}

/// A chip in a loop with both timers out of reset, which have a tick each
/// microsecond.
fn chip() -> Standalone {
    let mut mcu = with(asm!("1: addi a0, a0, 1\nj 1b"));
    tick(&mut mcu, 0, 11);
    tick(&mut mcu, 1, 11);
    write(&mut mcu, RESET + CLR, TIMERS);
    mcu
}

/// Run the chip for `us` microseconds.
fn run(mcu: &mut Standalone, us: u64) {
    let until = mcu.now() + Time::from_us(us);
    mcu.advance_to(until).unwrap();
}

/// Tables 1339 to 1357: every register resets to 0, but for DBG0 and DBG1 of
/// DBGPAUSE. Its bit 0 is reserved, and 1 in Raspberry Pi's SVD.
#[test]
fn both_timers_start_at_zero_with_no_alarm_armed() {
    let mut mcu = chip();
    for timer in [TIMER0, TIMER1] {
        for register in (TIMEHR..=INTS).step_by(4) {
            let expected = if register == DBGPAUSE { 0b111 } else { 0 };
            assert_eq!(read(&mut mcu, timer + register), expected, "{register:#x}");
        }
    }
}

/// Section 12.8.1.1: "the tick source for each timer comes from the
/// system-level tick generators", which has one for each (table 649).
#[test]
fn each_timer_counts_the_ticks_of_its_own_generator() {
    let mut mcu = chip();
    run(&mut mcu, 100);
    tick(&mut mcu, 1, 22);
    run(&mut mcu, 100);
    assert_eq!(read(&mut mcu, TIMER0 + TIMERAWL), 200);
    assert_eq!(read(&mut mcu, TIMER1 + TIMERAWL), 150);
}

/// Section 12.8.4: "The timer's tick must be running for the timer to start
/// counting."
#[test]
fn a_timer_stands_still_without_its_tick() {
    let mut mcu = chip();
    run(&mut mcu, 50);
    write(&mut mcu, TICKS, 0);
    run(&mut mcu, 50);
    assert_eq!(read(&mut mcu, TIMER0 + TIMERAWL), 50);
    assert_eq!(read(&mut mcu, TIMER1 + TIMERAWL), 100);
}

/// Section 12.8.2: "reading the L register latches the value in the H
/// register". Table 1338: "writes do not get copied to time until timehw is
/// written".
#[test]
fn the_time_is_written_and_read_as_two_halves() {
    let mut mcu = chip();
    write(&mut mcu, TIMER1 + TIMELW, 0xFFFF_FFF0);
    run(&mut mcu, 5);
    assert_eq!(read(&mut mcu, TIMER1 + TIMERAWL), 5);
    write(&mut mcu, TIMER1 + TIMEHW, 7);
    assert_eq!(read(&mut mcu, TIMER1 + TIMELR), 0xFFFF_FFF0);
    run(&mut mcu, 0x20);
    assert_eq!(read(&mut mcu, TIMER1 + TIMERAWH), 8);
    assert_eq!(read(&mut mcu, TIMER1 + TIMEHR), 7);
    assert_eq!(read(&mut mcu, TIMER0 + TIMERAWL), 0x25);
}

/// Section 12.8.3: writing the time "sets the ARMED bit as a side effect", and
/// "Once the alarm has fired, the ARMED bit clears to 0". The interrupt
/// registers are 8 bytes further on than the RP2040's (table 1338).
#[test]
fn an_alarm_fires_at_its_time_and_disarms_itself() {
    let mut mcu = chip();
    write(&mut mcu, TIMER1 + ALARM0 + 4, 100);
    write(&mut mcu, TIMER1 + ALARM0 + 8, 100);
    write(&mut mcu, TIMER1 + INTE, 0b0100);
    assert_eq!(read(&mut mcu, TIMER1 + ARMED), 0b0110);
    run(&mut mcu, 99);
    assert_eq!(read(&mut mcu, TIMER1 + INTR), 0);
    run(&mut mcu, 1);
    assert_eq!(read(&mut mcu, TIMER1 + INTR), 0b0110);
    assert_eq!(read(&mut mcu, TIMER1 + INTS), 0b0100);
    assert_eq!(read(&mut mcu, TIMER1 + ARMED), 0);
    assert_eq!(read(&mut mcu, TIMER0 + INTR), 0);
    // "write a 1 to the appropriate bit in INTR", through the alias too.
    write(&mut mcu, TIMER1 + INTR, 0b0010);
    assert_eq!(read(&mut mcu, TIMER1 + INTR), 0b0100);
    write(&mut mcu, TIMER1 + INTR + CLR, 0b0100);
    assert_eq!(read(&mut mcu, TIMER1 + INTR), 0);
}

/// Table 95: TIMER0_IRQ_0 is interrupt 0 and TIMER1_IRQ_0 interrupt 4, with the
/// other alarms' after each. A forced interrupt is requested as one of an alarm
/// is (table 1356).
#[test]
fn each_alarm_has_an_interrupt_of_its_own() {
    let mut mcu = with(asm!(
        "
        .equ MEIPA, 0xBE1
        li t0, 0x40023000           # RESET, at the alias that clears
        li t1, 0x01800000
        sw t1, 0(t0)
        li t0, 0x400B0000           # TIMER0
        li t1, 0b0010
        sw t1, 0x44(t0)             # INTF
        csrr a0, MEIPA
        csrr a0, MEIPA
        csrr a0, MEIPA
        li t0, 0x400B8000           # TIMER1
        li t1, 0b1000
        sw t1, 0x44(t0)
        csrr a1, MEIPA
        csrr a1, MEIPA
        csrr a1, MEIPA
        j .
        "
    ));
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    let pending = |register: usize| x(&mcu, register) >> 16;
    assert_eq!([pending(10), pending(11)], [1 << 1, 1 << 1 | 1 << 7]);
}

/// Table 1353: "Writing to 1 will ignore the tick and count clk_sys cycles
/// instead." The time goes on from where it is, as nothing says that it is set.
#[test]
fn a_timer_counts_the_cycles_of_clk_sys() {
    let mut mcu = chip();
    run(&mut mcu, 100);
    write(&mut mcu, TIMER0 + SOURCE, 1);
    assert_eq!(read(&mut mcu, TIMER0 + SOURCE), 1);
    // It does not need the tick any more.
    write(&mut mcu, TICKS, 0);
    write(&mut mcu, TIMER0 + ALARM0, 100 + 1100);
    run(&mut mcu, 99);
    assert_eq!(read(&mut mcu, TIMER0 + INTR), 0);
    run(&mut mcu, 1);
    // A period of 11 MHz is not a whole number of picoseconds.
    let time = read(&mut mcu, TIMER0 + TIMERAWL);
    assert!((1200..=1201).contains(&time), "{time}");
    assert_eq!(read(&mut mcu, TIMER0 + INTR), 1);
    // Back on the tick, which is stopped.
    write(&mut mcu, TIMER0 + SOURCE, 0);
    run(&mut mcu, 10);
    assert_eq!(read(&mut mcu, TIMER0 + TIMERAWL), time);
}

/// Table 1343: "the alarm fires when TIMER_ALARM0 == TIMELR", however the
/// clocks change until then. The Pico SDK always leaves an alarm armed once it
/// has slept.
#[test]
fn an_armed_alarm_follows_the_clocks() {
    // Ticks of 2 cycles and then of 24, where a generator stands still for a
    // change, and clk_ref divided by 2.
    let ticks: &[_] =
        &[(TICKS, 0), (TICKS + 4, 2), (TICKS, 1), (TICKS, 0), (TICKS + 4, 24), (TICKS, 1)];
    for changes in [ticks, &[(CLK_REF_DIV, 2 << 16), (CLK_REF_DIV, 1 << 16)]] {
        let mut mcu = chip();
        write(&mut mcu, TIMER0 + ALARM0, 100);
        for &(register, value) in changes {
            run(&mut mcu, 10);
            write(&mut mcu, register, value);
        }
        loop {
            let fired = read(&mut mcu, TIMER0 + INTR);
            let time = read(&mut mcu, TIMER0 + TIMERAWL);
            assert_eq!(fired != 0, time >= 100, "{time}");
            if fired != 0 {
                break;
            }
            let next = mcu.now() + Time::from_ns(500);
            mcu.advance_to(next).unwrap();
        }
    }
}

/// Table 1352: "Set locked bit to disable write access to timer. Once set,
/// cannot be cleared (without a reset)". It does not say whether the bus then
/// answers a write with an error.
#[test]
fn a_locked_timer_cannot_be_written_until_it_is_reset() {
    let mut mcu = chip();
    write(&mut mcu, TIMER0 + LOCKED, 1);
    write(&mut mcu, TIMER0 + LOCKED, 0);
    assert_eq!(read(&mut mcu, TIMER0 + LOCKED), 1);
    let what = "a write to a timer that is locked";
    for register in [TIMELW, ALARM0, ARMED, SOURCE, INTE] {
        assert_eq!(unmodelled(mcu.write(TIMER0 + register, Word, 0)), ("TIMER0".into(), what));
    }
    run(&mut mcu, 10);
    assert_eq!(read(&mut mcu, TIMER0 + TIMERAWL), 10);
    write(&mut mcu, TIMER1 + INTE, 1);
    write(&mut mcu, RESET, TIMERS);
    write(&mut mcu, RESET, 0);
    assert_eq!(read(&mut mcu, TIMER0 + LOCKED), 0);
    write(&mut mcu, TIMER0 + INTE, 1);
}

/// Section 7.5: a peripheral in reset has its registers at their reset values.
/// The timer counts ticks again after it.
#[test]
fn a_timer_counts_from_zero_again_after_a_reset() {
    let mut mcu = chip();
    write(&mut mcu, TIMER0 + SOURCE, 1);
    write(&mut mcu, TIMER0 + ALARM0, 50_000);
    run(&mut mcu, 100);
    write(&mut mcu, RESET, 1 << 23);
    run(&mut mcu, 100);
    write(&mut mcu, RESET, 0);
    run(&mut mcu, 10);
    assert_eq!(read(&mut mcu, TIMER0 + TIMERAWL), 10);
    assert_eq!(read(&mut mcu, TIMER0 + ARMED), 0);
    assert_eq!(read(&mut mcu, TIMER0 + SOURCE), 0);
    assert_eq!(read(&mut mcu, TIMER1 + TIMERAWL), 210);
}

/// Table 1351: PAUSE is "Set high to pause the timer".
#[test]
fn pausing_a_timer_is_not_modelled() {
    let mut mcu = chip();
    let paused = unmodelled(mcu.write(TIMER1 + PAUSE, Word, 1));
    assert_eq!(paused, ("TIMER1".into(), "pausing the timer"));
    write(&mut mcu, TIMER1 + DBGPAUSE, 0);
    assert_eq!(read(&mut mcu, TIMER1 + DBGPAUSE), 1);
    write(&mut mcu, TIMER1 + INTF, 0b1111);
    assert_eq!(read(&mut mcu, TIMER1 + INTS), 0b1111);
}
