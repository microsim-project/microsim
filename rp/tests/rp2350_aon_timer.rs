//! The RP2350's always-on timer.
//!
//! Section and table numbers are those of the RP2350 datasheet, build
//! f6dffdf503a8.

use microsim_core::peripheral::Reset;
use microsim_core::sim::Time;
use microsim_riscv::Size::Word;
use microsim_rp::rp2350::{Standalone, Stop};

use crate::rp2350::{CLR, SET, asm, config, unmodelled, with, x};
use crate::rp2350_clocks::{looping, xosc_start};

const POWMAN: u32 = 0x4010_0000;
const LPOSC_FREQ_KHZ_INT: u32 = POWMAN + 0x50;
const LPOSC_FREQ_KHZ_FRAC: u32 = POWMAN + 0x54;
const XOSC_FREQ_KHZ_INT: u32 = POWMAN + 0x58;
const XOSC_FREQ_KHZ_FRAC: u32 = POWMAN + 0x5C;
const SET_TIME_63TO48: u32 = POWMAN + 0x60;
const SET_TIME_15TO0: u32 = POWMAN + 0x6C;
const READ_TIME_UPPER: u32 = POWMAN + 0x70;
const READ_TIME_LOWER: u32 = POWMAN + 0x74;
const ALARM_TIME_63TO48: u32 = POWMAN + 0x78;
const ALARM_TIME_15TO0: u32 = POWMAN + 0x84;
const TIMER: u32 = POWMAN + 0x88;
const INTR: u32 = POWMAN + 0xE0;
const INTE: u32 = POWMAN + 0xE4;
const INTF: u32 = POWMAN + 0xE8;
const INTS: u32 = POWMAN + 0xEC;
const PASSWORD: u32 = 0x5AFE_0000;

const USING_LPOSC: u32 = 1 << 17;
const USING_XOSC: u32 = 1 << 16;
const USE_XOSC: u32 = 1 << 9;
const USE_LPOSC: u32 = 1 << 8;
const ALARM: u32 = 1 << 6;
const ALARM_ENAB: u32 = 1 << 4;
const CLEAR: u32 = 1 << 2;
const RUN: u32 = 1 << 1;
/// The alarm's bit of INTR to INTS.
const IN_INTR: u32 = 1 << 1;

const CLK_REF_CTRL: u32 = 0x4001_0030;
const CLK_REF_DIV: u32 = 0x4001_0034;

fn read(mcu: &mut Standalone, addr: u32) -> u32 {
    mcu.read(addr, Word).unwrap()
}

/// Write the low half of a register, with the password.
fn write(mcu: &mut Standalone, addr: u32, value: u32) {
    mcu.write(addr, Word, PASSWORD | value).unwrap();
}

/// Write a time to the four registers from `first` on.
fn time_write(mcu: &mut Standalone, first: u32, time: u64) {
    for (index, addr) in (first..first + 16).step_by(4).enumerate() {
        write(mcu, addr, (time >> (48 - 16 * index)) as u32 & 0xFFFF);
    }
}

fn time(mcu: &mut Standalone) -> u64 {
    let [upper, lower] = [READ_TIME_UPPER, READ_TIME_LOWER].map(|half| read(mcu, half));
    u64::from(upper) << 32 | u64::from(lower)
}

/// Run the chip until `us` microseconds from `start`.
fn run_to(mcu: &mut Standalone, start: Time, us: u64) {
    mcu.advance_to(start + Time::from_us(us)).unwrap();
}

/// A chip in a loop, with `clk_ref` on a stable crystal oscillator of 12 MHz.
fn on_crystal() -> Standalone {
    let mut mcu = looping(config(), 12);
    xosc_start(&mut mcu, 0xAA0);
    mcu.write(CLK_REF_CTRL, Word, 2).unwrap();
    mcu
}

/// Tables 530 to 544: the divisors are 32.768 and 12000, and the rest is 0.
#[test]
fn the_timer_starts_stopped_at_zero() {
    let mut mcu = looping(config(), 12);
    let divisors = [LPOSC_FREQ_KHZ_INT, LPOSC_FREQ_KHZ_FRAC, XOSC_FREQ_KHZ_INT, XOSC_FREQ_KHZ_FRAC];
    assert_eq!(divisors.map(|register| read(&mut mcu, register)), [32, 0xC49C, 12_000, 0]);
    run_to(&mut mcu, Time::ZERO, 5000);
    for register in (SET_TIME_63TO48..=TIMER).step_by(4) {
        assert_eq!(read(&mut mcu, register), 0, "{register:#x}");
    }
}

/// Section 12.10.5.1: LPOSC "nominally runs at 32.768 kHz", and the tick of 1
/// ms comes from it by a divisor "initialised to 32.768". The first tick is the
/// 33rd period, after 1007 µs. The divisor's fraction of 0xC49C is a little
/// more than 0.768, so the thousandth is period 32769, after 1000.03 ms.
#[test]
fn the_timer_counts_milliseconds_of_the_low_power_oscillator() {
    let mut mcu = looping(config(), 12);
    write(&mut mcu, TIMER, RUN);
    let start = mcu.now();
    assert_eq!(read(&mut mcu, TIMER), USING_LPOSC | RUN);
    for (us, count) in [(1006, 0), (1008, 1), (999_999, 999), (1_000_029, 999), (1_000_032, 1000)] {
        run_to(&mut mcu, start, us);
        assert_eq!(time(&mut mcu), count, "{us}");
    }
}

/// Table 544: "Setting this bit loads the timer with the values within the
/// SET_TIME registers", and "Clearing this bit stops the timer". A write of a 1
/// while it runs does not load it again, as software sets other bits then.
#[test]
fn run_loads_the_time_that_is_set() {
    let mut mcu = looping(config(), 12);
    let set = 0x0123_4567_FFFF_FFFF;
    time_write(&mut mcu, SET_TIME_63TO48, set);
    assert_eq!(read(&mut mcu, SET_TIME_63TO48), 0x0123);
    assert_eq!(read(&mut mcu, SET_TIME_15TO0), 0xFFFF);
    write(&mut mcu, TIMER + SET, RUN);
    let start = mcu.now();
    assert_eq!(time(&mut mcu), set);
    run_to(&mut mcu, start, 1500);
    write(&mut mcu, TIMER + SET, RUN);
    assert_eq!(time(&mut mcu), set + 1);
    write(&mut mcu, TIMER + CLR, RUN);
    run_to(&mut mcu, start, 5000);
    assert_eq!(time(&mut mcu), set + 1);
    assert_eq!(read(&mut mcu, TIMER), 0);
    write(&mut mcu, TIMER + SET, RUN);
    assert_eq!(time(&mut mcu), set);
}

/// Table 544: CLEAR "Clears the timer, does not disable the timer and does not
/// affect the alarm." Section 12.10.3: it "returns to 0".
#[test]
fn clear_takes_the_running_timer_back_to_zero() {
    let mut mcu = looping(config(), 12);
    time_write(&mut mcu, SET_TIME_63TO48, 1000);
    time_write(&mut mcu, ALARM_TIME_63TO48, 3);
    write(&mut mcu, TIMER, RUN);
    let start = mcu.now();
    run_to(&mut mcu, start, 2500);
    write(&mut mcu, TIMER + SET, CLEAR);
    assert_eq!(read(&mut mcu, TIMER), USING_LPOSC | RUN);
    assert_eq!(time(&mut mcu), 0);
    write(&mut mcu, TIMER + SET, ALARM_ENAB);
    // The ticks go on as they were.
    for (us, count, fired) in [(2990, 0, 0), (3030, 1, 0), (4970, 2, 0), (5030, 3, ALARM)] {
        run_to(&mut mcu, start, us);
        assert_eq!(time(&mut mcu), count, "{us}");
        assert_eq!(read(&mut mcu, TIMER) & ALARM, fired, "{us}");
    }
}

/// Section 12.10.5.3: the tick comes from `clk_ref` by a divisor of 12000. "The
/// newly selected tick will be synchronised to the current tick, so the
/// operation may take up to 1 tick cycle", after which "USE_XOSC will
/// self-clear and TIMER.USING_XOSC will be set". Section 12.10.5.1 has the same
/// of the LPOSC.
#[test]
fn another_source_takes_over_at_the_next_tick() {
    let mut mcu = on_crystal();
    write(&mut mcu, TIMER, RUN);
    let start = mcu.now();
    run_to(&mut mcu, start, 500);
    write(&mut mcu, TIMER + SET, USE_XOSC);
    assert_eq!(read(&mut mcu, TIMER), USING_LPOSC | USE_XOSC | RUN);
    // The first tick of the LPOSC is its 33rd period, at 1007.1 µs.
    run_to(&mut mcu, start, 1006);
    assert_eq!(read(&mut mcu, TIMER), USING_LPOSC | USE_XOSC | RUN);
    run_to(&mut mcu, start, 1008);
    assert_eq!(read(&mut mcu, TIMER), USING_XOSC | RUN);
    for (us, count) in [(1_001_006, 1000), (1_001_008, 1001)] {
        run_to(&mut mcu, start, us);
        assert_eq!(time(&mut mcu), count, "{us}");
    }
    write(&mut mcu, TIMER + SET, USE_LPOSC);
    assert_eq!(read(&mut mcu, TIMER), USING_XOSC | USE_LPOSC | RUN);
    run_to(&mut mcu, start, 1_002_008);
    assert_eq!(read(&mut mcu, TIMER), USING_LPOSC | RUN);
    assert_eq!(time(&mut mcu), 1002);
}

/// Table 544: RUN "will start the timer running from the LPOSC". The Pico SDK
/// selects the XOSC before it, and waits for USING_XOSC.
#[test]
fn a_source_selected_before_the_start_takes_over_after_it() {
    let mut mcu = on_crystal();
    write(&mut mcu, TIMER, USE_XOSC);
    assert_eq!(read(&mut mcu, TIMER), USE_XOSC);
    write(&mut mcu, TIMER + SET, RUN);
    let start = mcu.now();
    assert_eq!(read(&mut mcu, TIMER), USING_LPOSC | USE_XOSC | RUN);
    run_to(&mut mcu, start, 1008);
    assert_eq!(read(&mut mcu, TIMER), USING_XOSC | RUN);
}

/// Section 12.10.5.3: "The reference clock may be a divided version of the
/// XOSC", for which the divisor is changed. Section 12.10.8: "if the frequency
/// value is divided by 4 then the AON Timer will tick 4 times per ms".
#[test]
fn the_divisors_set_the_length_of_a_tick() {
    let mut mcu = on_crystal();
    mcu.write(CLK_REF_DIV, Word, 2 << 16).unwrap();
    write(&mut mcu, LPOSC_FREQ_KHZ_INT, 8);
    write(&mut mcu, LPOSC_FREQ_KHZ_FRAC, 0xC49C >> 2);
    // 6 MHz over 1500.5 is a tick every 250.08 µs.
    write(&mut mcu, XOSC_FREQ_KHZ_INT, 1500);
    write(&mut mcu, XOSC_FREQ_KHZ_FRAC, 0x8000);
    write(&mut mcu, TIMER, RUN);
    let start = mcu.now();
    run_to(&mut mcu, start, 99_900);
    assert_eq!(time(&mut mcu), 399);
    write(&mut mcu, TIMER + SET, USE_XOSC);
    run_to(&mut mcu, start, 1_000_000);
    // From the 400th tick on, period 3277 of the LPOSC, after 100.006 ms.
    assert_eq!(time(&mut mcu), 400 + 899_994_000 / 250_083);
    // `clk_ref` at its full speed doubles the rate.
    let count = time(&mut mcu);
    mcu.write(CLK_REF_DIV, Word, 1 << 16).unwrap();
    run_to(&mut mcu, start, 1_125_042);
    assert!((1000..=1001).contains(&(time(&mut mcu) - count)));
}

/// Section 12.10.4: "When the alarm fires, the AON Timer sets the alarm status
/// flag TIMER.ALARM", and a write of a 1 clears it. Tables 556 to 559: TIMER is
/// bit 1 of the interrupt registers.
#[test]
fn the_alarm_fires_when_the_timer_reaches_its_time() {
    let mut mcu = looping(config(), 12);
    time_write(&mut mcu, SET_TIME_63TO48, 0xFFFF_FFF0);
    time_write(&mut mcu, ALARM_TIME_63TO48, 0x1_0000_0002);
    assert_eq!([0x78, 0x7C, 0x80, 0x84].map(|at| read(&mut mcu, POWMAN + at)), [0, 1, 0, 2]);
    mcu.write(INTE, Word, IN_INTR).unwrap();
    write(&mut mcu, TIMER, RUN | ALARM_ENAB);
    let start = mcu.now();
    run_to(&mut mcu, start, 17_980);
    assert_eq!(time(&mut mcu), 0x1_0000_0001);
    assert_eq!(read(&mut mcu, TIMER) & ALARM, 0);
    assert_eq!([INTR, INTS].map(|register| read(&mut mcu, register)), [0, 0]);
    run_to(&mut mcu, start, 18_035);
    assert_eq!(read(&mut mcu, TIMER) & ALARM, ALARM);
    assert_eq!([INTR, INTS].map(|register| read(&mut mcu, register)), [IN_INTR; 2]);
    mcu.write(INTE, Word, 0).unwrap();
    assert_eq!([INTR, INTS].map(|register| read(&mut mcu, register)), [IN_INTR, 0]);
    write(&mut mcu, TIMER + CLR, ALARM_ENAB);
    assert_eq!(read(&mut mcu, TIMER) & ALARM, ALARM);
    write(&mut mcu, TIMER + CLR, ALARM);
    run_to(&mut mcu, start, 20_000);
    assert_eq!(read(&mut mcu, TIMER), USING_LPOSC | RUN);
    assert_eq!(read(&mut mcu, INTR), 0);
}

/// The Pico SDK 2.3.1 has of `aon_timer_enable_alarm`: "On RP2350 the alarm
/// will fire if it is in the past".
#[test]
fn an_alarm_in_the_past_fires_at_once() {
    let mut mcu = looping(config(), 12);
    time_write(&mut mcu, SET_TIME_63TO48, 1000);
    time_write(&mut mcu, ALARM_TIME_63TO48, 999);
    write(&mut mcu, TIMER, RUN);
    assert_eq!(read(&mut mcu, TIMER) & ALARM, 0);
    write(&mut mcu, TIMER + SET, ALARM_ENAB);
    assert_eq!(read(&mut mcu, TIMER) & ALARM, ALARM);
}

/// Table 95: POWMAN_IRQ_POW is interrupt 44 and POWMAN_IRQ_TIMER interrupt 45.
/// Table 558: INTF forces an interrupt.
#[test]
fn the_alarm_has_the_interrupt_of_the_timer() {
    let mcu = with(asm!(
        "
        .equ MEIPA, 0xBE1
        li t0, 0x40100000
        li t1, 0x5AFE0002
        sw t1, 0x84(t0)             # ALARM_TIME_15TO0
        li t1, 0x5AFE0012
        sw t1, 0x88(t0)             # TIMER: RUN and ALARM_ENAB
        li t1, 2
        sw t1, 0xE4(t0)             # INTE
        csrrsi a0, MEIPA, 2         # interrupts 32 to 47
    1:  csrrsi a1, MEIPA, 2
        srli a1, a1, 16
        beqz a1, 1b
        lw a2, 0x74(t0)             # READ_TIME_LOWER
        sw zero, 0xE4(t0)
        li t1, 8
        sw t1, 0xE8(t0)             # INTF
        csrrsi a3, MEIPA, 2
        csrrsi a3, MEIPA, 2
        csrrsi a3, MEIPA, 2
        srli a3, a3, 16
        j .
        "
    ));
    let mut mcu = mcu;
    assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
    assert_eq!([10, 11, 12, 13].map(|register| x(&mcu, register)), [0, 1 << 13, 2, 1 << 12]);
    assert_eq!([INTF, INTS].map(|register| read(&mut mcu, register)), [8, 8]);
}

/// Table 521: a reset by the watchdog that restarts the power-on state machine
/// does not reset the timer, and one by RUN does.
#[test]
fn the_timer_counts_on_over_a_reset_by_the_watchdog() {
    let mut mcu = looping(config(), 12);
    time_write(&mut mcu, ALARM_TIME_63TO48, 5);
    write(&mut mcu, TIMER, RUN | ALARM_ENAB);
    let start = mcu.now();
    run_to(&mut mcu, start, 2500);
    mcu.write(0x4001_8008, Word, 0x1FF_FFFF).unwrap();
    mcu.write(0x400D_8000, Word, 1 << 31).unwrap();
    run_to(&mut mcu, start, 4500);
    assert_eq!(mcu.chip.last_reset().map(|(cause, _)| cause), Some(Reset::Watchdog));
    assert_eq!(time(&mut mcu), 4);
    run_to(&mut mcu, start, 5500);
    assert_eq!(read(&mut mcu, INTR), IN_INTR);
    mcu.reset(Reset::External).unwrap();
    run_to(&mut mcu, start, 8000);
    assert_eq!((read(&mut mcu, TIMER), time(&mut mcu)), (0, 0));
}

/// Tables 530 to 543 say when each register "must only be written". Section
/// 12.10.8: "The minimum value that can be written to the frequency registers
/// is 2.0".
#[test]
fn what_the_datasheet_forbids_stops_the_run() {
    let running = RUN | ALARM_ENAB;
    let forbidden = [
        (running, SET_TIME_15TO0, 1, "a write to SET_TIME while the always-on timer runs"),
        (running, ALARM_TIME_15TO0, 1, "a write to ALARM_TIME while the alarm is enabled"),
        (
            RUN,
            LPOSC_FREQ_KHZ_FRAC,
            1,
            "a change of the divisor of the LPOSC while the always-on timer runs from it",
        ),
        (0, LPOSC_FREQ_KHZ_INT, 1, "a divisor of the always-on timer's tick below 2"),
        (0, XOSC_FREQ_KHZ_INT, 0, "a divisor of the always-on timer's tick below 2"),
        (
            0,
            TIMER,
            USE_XOSC,
            "the XOSC as the always-on timer's source while clk_ref does not run from it",
        ),
        (0, TIMER, USE_XOSC | USE_LPOSC, "two sources for the always-on timer's tick"),
        (0, TIMER, 1 << 10, "a pin as the always-on timer's tick"),
        (0, TIMER, 1 << 13, "a pin as the always-on timer's tick"),
        (0, TIMER, 1, "Non-secure writes to the always-on timer"),
        (0, READ_TIME_LOWER, 0, "a write to a read-only register"),
        (0, INTS, 0, "a write to a read-only register"),
    ];
    for (control, addr, value, what) in forbidden {
        let mut mcu = looping(config(), 12);
        write(&mut mcu, TIMER, control);
        let stopped = unmodelled(mcu.write(addr, Word, PASSWORD | value));
        assert_eq!(stopped, ("POWMAN".into(), what), "{addr:#x}");
    }
    let mut mcu = on_crystal();
    write(&mut mcu, TIMER, RUN | USE_XOSC);
    let until = mcu.now() + Time::from_us(1100);
    mcu.advance_to(until).unwrap();
    write(&mut mcu, LPOSC_FREQ_KHZ_FRAC, 1);
    let stopped = unmodelled(mcu.write(XOSC_FREQ_KHZ_INT, Word, PASSWORD | 1));
    let what = "a change of the divisor of the XOSC while the always-on timer runs from it";
    assert_eq!(stopped, ("POWMAN".into(), what));
}
