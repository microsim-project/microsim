//! The multi-rate timer of the LPC55S69 against the user manual, UM11126 rev
//! 2.8 chapter 26.

use microsim_core::sim::Time;

use crate::bench::{Bench, SYSCON};

const PRESETCTRLSET1: u32 = SYSCON + 0x124;
const PRESETCTRLCLR1: u32 = SYSCON + 0x144;
const AHBCLKCTRLSET0: u32 = SYSCON + 0x220;
const AHBCLKCTRLSET1: u32 = SYSCON + 0x224;
const AHBCLKCTRLCLR1: u32 = SYSCON + 0x244;
const MRT_BIT: u32 = 1;
const MRT_IRQ: u32 = 9;

/// The registers of table 559.
const MRT: u32 = 0x4000_D000;
const INTVAL: u32 = MRT;
const TIMER: u32 = MRT + 0x4;
const CTRL: u32 = MRT + 0x8;
const STAT: u32 = MRT + 0xC;
const MODCFG: u32 = MRT + 0xF0;
const IDLE_CH: u32 = MRT + 0xF4;
const IRQ_FLAG: u32 = MRT + 0xF8;

const LOAD: u32 = 1 << 31;
const INTEN: u32 = 1;
const ONE_SHOT: u32 = 1 << 1;
const INTFLAG: u32 = 1;
const RUN: u32 = 1 << 1;
const INUSE: u32 = 1 << 2;
const MULTITASK: u32 = 1 << 31;
const IDLE: u32 = 0xFF_FFFF;

/// A chip at 12 MHz with the clock of the MRT on.
fn mrt() -> Bench {
    clocked(Bench::new())
}

fn clocked(mut b: Bench) -> Bench {
    b.write(AHBCLKCTRLSET1, MRT_BIT);
    b
}

/// Run until `cycles` after `start`, an even number, as the program's branch
/// takes two.
fn until(b: &mut Bench, start: u64, cycles: u64) {
    let time = b.0.time_of_cycle(start + cycles);
    b.0.advance_to(time).unwrap();
    assert_eq!(b.0.cycles(), start + cycles);
}

/// Write to INTVAL0, and return the cycle of that.
fn start(b: &mut Bench, value: u32) -> u64 {
    b.write(INTVAL, value);
    b.0.cycles()
}

/// Table 559, and table 564 for MODCFG.
#[test]
fn the_registers_have_their_reset_values() {
    let mut b = mrt();
    for channel in 0..4 {
        let registers = [INTVAL, TIMER, CTRL, STAT].map(|register| register + 16 * channel);
        assert_eq!(registers.map(|register| b.read(register)), [0, IDLE, 0, 0]);
    }
    assert_eq!([MODCFG, IDLE_CH, IRQ_FLAG].map(|register| b.read(register)), [0x173, 0, 0]);
}

/// Section 26.5.1: writing a value to an idle channel "immediately loads the
/// time interval value IVALUE - 1, and the timer begins to count down from this
/// value. When the timer reaches zero, an interrupt is generated", and it is
/// loaded again.
#[test]
fn a_channel_counts_down_and_starts_again() {
    let mut b = mrt();
    let start = start(&mut b, 1001);
    assert_eq!((b.read(INTVAL), b.read(STAT)), (1001, RUN));
    for elapsed in [100, 600, 998] {
        until(&mut b, start, elapsed);
        assert_eq!((b.read(TIMER), b.read(STAT)), (1000 - elapsed as u32, RUN));
    }
    until(&mut b, start, 1000);
    assert_eq!((b.read(TIMER), b.read(STAT)), (0, RUN | INTFLAG));
    b.write(STAT, INTFLAG);
    assert_eq!(b.read(STAT), RUN);
    until(&mut b, start, 1002);
    assert_eq!((b.read(TIMER), b.read(STAT)), (999, RUN));
    // Nobody looks at it for long.
    until(&mut b, start, 1_001_100);
    assert_eq!((b.read(TIMER), b.read(STAT)), (900, RUN | INTFLAG));
}

/// Section 26.5.1, for a channel whose registers nobody uses for a while.
#[test]
fn a_flag_is_set_again_at_the_end_of_each_interval() {
    let mut b = mrt();
    let start = start(&mut b, 1001);
    until(&mut b, start, 1000);
    b.write(STAT, INTFLAG);
    // At the third 0, and then after the fifth.
    until(&mut b, start, 3002);
    assert_eq!((b.read(TIMER), b.read(STAT)), (0, RUN | INTFLAG));
    b.write(STAT, INTFLAG);
    assert_eq!(b.read(STAT), RUN);
    until(&mut b, start, 5100);
    assert_eq!((b.read(TIMER), b.read(STAT)), (905, RUN | INTFLAG));
}

/// Section 26.5.1: without LOAD "an interrupt is generated when the timer
/// reaches zero. On the next cycle, the timer counts down from the new value",
/// and with it "the timer immediately starts to count down from the new timer
/// interval value".
#[test]
fn a_new_interval_starts_at_the_end_of_the_old_one_or_with_load_at_once() {
    let mut b = mrt();
    let first = start(&mut b, 1000);
    b.write(INTVAL, 50);
    until(&mut b, first, 990);
    assert_eq!((b.read(TIMER), b.read(INTVAL)), (9, 50));
    until(&mut b, first, 1000);
    assert_eq!((b.read(TIMER), b.read(STAT)), (49, RUN | INTFLAG));
    let second = start(&mut b, LOAD | 2000);
    assert_eq!(b.read(INTVAL), 2000);
    until(&mut b, second, 10);
    assert_eq!(b.read(TIMER), 1989);
}

/// Section 26.5.1: writing 0 stops the timer "at the end of time interval", in
/// which "an interrupt is generated when the timer reaches zero", or with LOAD
/// "immediately", when "no interrupt is generated". Table 561: an idle one
/// reads as -1.
#[test]
fn an_interval_of_0_stops_a_channel() {
    let mut b = mrt();
    let started = start(&mut b, 1001);
    b.write(INTVAL, 0);
    until(&mut b, started, 1000);
    assert_eq!((b.read(TIMER), b.read(STAT)), (0, RUN | INTFLAG));
    until(&mut b, started, 1002);
    assert_eq!((b.read(TIMER), b.read(STAT)), (IDLE, INTFLAG));

    let mut b = mrt();
    let started = start(&mut b, 1000);
    b.write(INTVAL, LOAD);
    assert_eq!((b.read(TIMER), b.read(STAT)), (IDLE, 0));
    until(&mut b, started, 2000);
    assert_eq!((b.read(TIMER), b.read(STAT)), (IDLE, 0));
}

/// Section 26.5.2: "When the timer reaches 0, an interrupt is generated and the
/// timer stops and enters the idle state." A new interval with LOAD starts it
/// anew.
#[test]
fn a_one_shot_channel_stops_after_an_interval() {
    let mut b = mrt();
    b.write(CTRL, ONE_SHOT);
    assert_eq!(b.read(CTRL), ONE_SHOT);
    let first = start(&mut b, 1000);
    until(&mut b, first, 500);
    let second = start(&mut b, LOAD | 1000);
    until(&mut b, second, 998);
    assert_eq!((b.read(TIMER), b.read(STAT)), (1, RUN));
    until(&mut b, second, 1000);
    assert_eq!((b.read(TIMER), b.read(STAT)), (IDLE, INTFLAG));
    b.write(STAT, INTFLAG);
    until(&mut b, second, 5000);
    assert_eq!(b.read(STAT), 0);
    let third = start(&mut b, 100);
    until(&mut b, third, 100);
    assert_eq!(b.read(STAT), INTFLAG);
}

/// Table 563: with INTEN "the interrupt for timer channel n and the global
/// interrupt are raised".
#[test]
fn an_enabled_channel_interrupts_once_in_an_interval() {
    let mut b = clocked(Bench::counting(IRQ_FLAG, 0xF));
    b.write(CTRL + 0x20, INTEN);
    b.write(INTVAL + 0x20, 1200);
    // One without INTEN.
    b.write(INTVAL, 700);
    b.wait(Time::from_us(1050)).unwrap();
    assert_eq!(b.interrupts(MRT_IRQ), 10);
    b.write(CTRL + 0x20, 0);
    b.wait(Time::from_us(1000)).unwrap();
    assert_eq!(b.interrupts(MRT_IRQ), 10);
    // The flag that is set by now requests it.
    b.write(CTRL + 0x20, INTEN | ONE_SHOT);
    b.wait(Time::from_us(1000)).unwrap();
    assert_eq!(b.interrupts(MRT_IRQ), 12);
}

/// Table 566: "Setting and clearing each flag behaves in the same way as
/// setting and clearing the INTFLAG bit".
#[test]
fn irq_flag_has_the_flags_of_all_channels() {
    let mut b = mrt();
    for channel in 0..4 {
        b.write(CTRL + 16 * channel, ONE_SHOT);
        b.write(INTVAL + 16 * channel, 10);
    }
    b.wait(Time::from_us(10)).unwrap();
    assert_eq!(b.read(IRQ_FLAG), 0xF);
    b.write(IRQ_FLAG, 0b0101);
    assert_eq!(b.read(IRQ_FLAG), 0b1010);
    assert_eq!([0, 1, 2, 3].map(|channel| b.read(STAT + 16 * channel)), [0, INTFLAG, 0, INTFLAG]);
    b.write(STAT + 16, INTFLAG);
    assert_eq!(b.read(IRQ_FLAG), 0b1000);
}

/// Section 26.6.6: in hardware status mode "a channel is considered idle if its
/// RUN flag = 0, and there is no interrupt pending", and table 565: "If all
/// timer channels are running, CHAN = 0xF."
#[test]
fn idle_ch_is_the_lowest_idle_channel() {
    let mut b = mrt();
    assert_eq!(b.read(IDLE_CH), 0);
    assert_eq!(b.read(IDLE_CH), 0);
    b.write(CTRL, ONE_SHOT);
    b.write(INTVAL, 10);
    b.write(INTVAL + 0x10, 100_000);
    b.wait(Time::from_us(10)).unwrap();
    // The flag of the first is still set.
    assert_eq!(b.read(IDLE_CH), 0x20);
    b.write(INTVAL + 0x20, 100_000);
    b.write(INTVAL + 0x30, 100_000);
    assert_eq!(b.read(IDLE_CH), 0xF0);
    b.write(STAT, INTFLAG);
    assert_eq!((b.read(IDLE_CH), b.read(STAT)), (0, 0));
}

/// Section 26.6.6: in multi-task mode reading IDLE_CH reserves the channel,
/// until INUSE is cleared.
#[test]
fn idle_ch_reserves_a_channel_in_multi_task_mode() {
    let mut b = mrt();
    b.write(MODCFG, MULTITASK);
    assert_eq!(b.read(MODCFG), MULTITASK | 0x173);
    assert_eq!([0; 5].map(|_| b.read(IDLE_CH)), [0, 0x10, 0x20, 0x30, 0xF0]);
    assert_eq!(b.read(STAT + 0x20), INUSE);
    b.write(STAT + 0x20, INUSE);
    assert_eq!(b.read(STAT + 0x20), 0);
    assert_eq!(b.read(IDLE_CH), 0x20);
    // "The INUSE flags for all MRT channels are reset."
    b.write(MODCFG, 0);
    assert_eq!((b.read(STAT), b.read(IDLE_CH)), (0, 0));
}

/// Section 26.3: the MRT has its clock from AHBCLKCTRL1 and its reset from
/// PRESETCTRL1.
#[test]
fn the_mrt_stands_still_without_its_clock_and_starts_over_after_a_reset() {
    let mut b = mrt();
    let started = start(&mut b, 100_000);
    until(&mut b, started, 1000);
    b.write(AHBCLKCTRLCLR1, MRT_BIT);
    let stopped = b.0.cycles() - started;
    b.wait(Time::from_ms(100)).unwrap();
    // The clock of another peripheral.
    b.write(AHBCLKCTRLSET0, 1 << 13);
    b.wait(Time::from_ms(100)).unwrap();
    b.write(AHBCLKCTRLSET1, MRT_BIT);
    assert_eq!(b.read(TIMER), 99_999 - stopped as u32);
    assert_eq!(b.read(STAT), RUN);
    b.write(PRESETCTRLSET1, MRT_BIT);
    b.write(PRESETCTRLCLR1, MRT_BIT);
    assert_eq!((b.read(TIMER), b.read(INTVAL), b.read(STAT)), (IDLE, 0, 0));
}

/// Tables 560, 562, 564 and 566: "only zero should be written" to reserved
/// bits, and tables 561 and 565 for the registers that only read.
#[test]
fn what_is_not_modelled_is_a_fault() {
    for (register, value) in [
        (INTVAL, 1 << 24),
        (TIMER, 0),
        (CTRL, 2 << 1),
        (CTRL, 3 << 1),
        (CTRL, 1 << 3),
        (MODCFG, 1 << 9),
        (IDLE_CH, 0),
        (IRQ_FLAG, 1 << 4),
        (MRT + 0x40, 0),
    ] {
        let fault = mrt().refusal(register, value);
        assert!(fault.contains("MRT0"), "{register:#x}: {fault}");
    }
}
