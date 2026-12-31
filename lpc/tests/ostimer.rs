//! The OS event timer of the LPC55S69 against the user manual, UM11126 rev 2.8
//! chapter 30 and section 13.4.16.

use microsim_core::FindingKind;
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::Time;

use crate::bench::{Bench, PMC, RTC, SYSCON};

const PRESETCTRLSET1: u32 = SYSCON + 0x124;
const PRESETCTRLCLR1: u32 = SYSCON + 0x144;
const AHBCLKCTRLSET1: u32 = SYSCON + 0x224;
const AHBCLKCTRLCLR1: u32 = SYSCON + 0x244;
const AHBCLKDIV: u32 = SYSCON + 0x380;
const MAINCLKSELB: u32 = SYSCON + 0x284;
const OSTIMER_BIT: u32 = 1 << 1;
/// OSTIMER of the PMC (table 310).
const OSTIMER: u32 = PMC + 0x9C;
const SOFTRESET: u32 = 1;
const CLOCKENABLE: u32 = 1 << 1;
const OSC32KPD: u32 = 1 << 3;

const EVTIMERL: u32 = 0x4002_D000;
const EVTIMERH: u32 = EVTIMERL + 0x04;
const CAPTURE_L: u32 = EVTIMERL + 0x08;
const MATCH_L: u32 = EVTIMERL + 0x10;
const MATCH_H: u32 = EVTIMERL + 0x14;
const OSEVENT_CTRL: u32 = EVTIMERL + 0x1C;
const IRQ: u32 = 38;

const INTRFLAG: u32 = 1;
const INTENA: u32 = 1 << 1;
const MATCH_WR_RDY: u32 = 1 << 2;

/// Run on until a microsecond after `clocks` clocks of 32 kHz from `start`.
fn until(b: &mut Bench, start: Time, clocks: u64) {
    let time = start + Time::from_ps(clocks * 1_000_000_000_000 / 32_768 + 1_000_000);
    b.wait(time - b.0.now()).unwrap();
}

/// `b` with the clocks of the timer on from now, and that time.
fn clocked(mut b: Bench) -> (Bench, Time) {
    b.write(AHBCLKCTRLSET1, OSTIMER_BIT);
    b.write(OSTIMER, CLOCKENABLE);
    let start = b.0.now();
    (b, start)
}

fn timer() -> (Bench, Time) {
    clocked(Bench::sleeping())
}

fn gray(value: u64) -> u64 {
    value ^ value >> 1
}

fn count(b: &mut Bench) -> u64 {
    u64::from(b.read(EVTIMERH)) << 32 | u64::from(b.read(EVTIMERL))
}

fn match_write(b: &mut Bench, value: u64) {
    b.write(MATCH_L, gray(value) as u32);
    b.write(MATCH_H, (gray(value) >> 32) as u32);
}

/// Table 588. The registers have 42 bits.
#[test]
fn the_registers_have_their_reset_values() {
    let mut b = Bench::new();
    assert_eq!(b.read(OSTIMER), OSC32KPD);
    b.write(AHBCLKCTRLSET1, OSTIMER_BIT);
    b.wait(Time::from_ms(1)).unwrap();
    let registers = [EVTIMERL, EVTIMERH, MATCH_L, MATCH_H, OSEVENT_CTRL].map(|r| b.read(r));
    assert_eq!(registers, [0, 0, !0, 0x3FF, 0]);
}

/// Section 30.5.1: it "counts up continuously" and "is implemented as a
/// gray-coded counter". Table 310: CLOCKENABLE.
#[test]
fn the_timer_counts_the_32_khz_clock_in_gray_code() {
    let (mut b, start) = timer();
    for (n, code) in [0b0000, 0b0001, 0b0011, 0b0010, 0b0110, 0b0111, 0b0101, 0b0100, 0b1100]
        .into_iter()
        .enumerate()
    {
        until(&mut b, start, n as u64);
        assert_eq!(count(&mut b), code, "{n}");
    }
    until(&mut b, start, 100_000);
    assert_eq!(count(&mut b), gray(100_000));
    // Without its clock it stands still.
    b.write(OSTIMER, 0);
    until(&mut b, start, 200_000);
    assert_eq!(count(&mut b), gray(100_000));
    b.write(OSTIMER, CLOCKENABLE);
    let start = b.0.now();
    until(&mut b, start, 5);
    assert_eq!(count(&mut b), gray(100_005));
}

/// Section 30.5.2: "A match to this register pair will set a flag which can be
/// enabled to generate the interrupt". Table 595: it is "cleared by writing a
/// '1'".
#[test]
fn a_match_sets_the_flag() {
    let (mut b, start) = timer();
    match_write(&mut b, 500);
    assert_eq!((b.read(MATCH_L), b.read(MATCH_H)), (gray(500) as u32, 0));
    until(&mut b, start, 499);
    assert_eq!(b.read(OSEVENT_CTRL), 0);
    until(&mut b, start, 500);
    assert_eq!(b.read(OSEVENT_CTRL), INTRFLAG);
    b.write(OSEVENT_CTRL, 0);
    assert_eq!(b.read(OSEVENT_CTRL), INTRFLAG);
    b.write(OSEVENT_CTRL, INTRFLAG | INTENA);
    assert_eq!(b.read(OSEVENT_CTRL), INTENA);
    // One that the counter has passed is a whole round of 42 bits away.
    match_write(&mut b, 500);
    until(&mut b, start, 100_000);
    assert_eq!(b.read(OSEVENT_CTRL), INTENA);
}

/// Section 30.5.2: the shadow registers "are automatically transferred to the
/// actual match registers following a write to the Match_H register".
#[test]
fn a_write_of_the_low_half_alone_does_nothing() {
    let (mut b, start) = timer();
    b.write(MATCH_L, gray(20) as u32);
    b.write(OSEVENT_CTRL, MATCH_WR_RDY);
    until(&mut b, start, 100);
    assert_eq!(b.read(OSEVENT_CTRL), 0);
    // Nor does the low half of a value whose other half differs.
    match_write(&mut b, 1 << 32 | 200);
    until(&mut b, start, 1000);
    assert_eq!(b.read(OSEVENT_CTRL), 0);
    assert_eq!(b.read(MATCH_H), gray(1 << 32 | 200).wrapping_shr(32) as u32);
}

/// Table 595: MATCH_WR_RDY "will be low when it is safe to write", which is
/// after "3 bus clocks".
#[test]
fn a_match_value_takes_three_bus_clocks() {
    let (mut b, _) = timer();
    match_write(&mut b, 50);
    assert_eq!(b.read(OSEVENT_CTRL), MATCH_WR_RDY);
    b.wait(Time::from_ns(150)).unwrap();
    assert_eq!(b.read(OSEVENT_CTRL), MATCH_WR_RDY);
    b.wait(Time::from_ns(200)).unwrap();
    assert_eq!(b.read(OSEVENT_CTRL), 0);
    for register in [MATCH_L, MATCH_H] {
        let (mut b, _) = timer();
        match_write(&mut b, 50);
        assert!(b.refusal(register, 0).contains("before MATCH_WR_RDY"));
    }
    // With a bus slower than the timer's clock, one within them is missed.
    let (mut b, _) = timer();
    b.write(AHBCLKDIV, 0xFF);
    b.wait(Time::from_ms(1)).unwrap();
    let now = b.read(EVTIMERL);
    let now = (0..).find(|&value| gray(value) == u64::from(now)).unwrap();
    match_write(&mut b, now + 1);
    b.wait(Time::from_ms(1)).unwrap();
    assert_eq!(b.read(OSEVENT_CTRL), 0);
}

/// Table 595: OSTIMER_INTENA. Table 9: the interrupt.
#[test]
fn the_flag_requests_the_interrupt_if_it_is_enabled() {
    let (mut b, start) = clocked(Bench::counting(OSEVENT_CTRL, INTENA | INTRFLAG));
    match_write(&mut b, 20);
    until(&mut b, start, 40);
    assert_eq!(b.read(OSEVENT_CTRL), INTRFLAG);
    b.wait(Time::from_us(10)).unwrap();
    assert_eq!(b.interrupts(IRQ), 0);
    b.write(OSEVENT_CTRL, INTRFLAG | INTENA);
    match_write(&mut b, 50);
    until(&mut b, start, 49);
    assert_eq!(b.interrupts(IRQ), 0);
    until(&mut b, start, 51);
    assert_eq!((b.interrupts(IRQ), b.read(OSEVENT_CTRL)), (1, INTENA));
}

/// Sections 30.6.1 to 30.6.7: a software reset resets the counter and
/// OSEVENT_CTRL, and not the match registers.
#[test]
fn softreset_holds_the_counter_at_0() {
    let (mut b, start) = timer();
    match_write(&mut b, 100);
    until(&mut b, start, 200);
    b.write(OSEVENT_CTRL, INTENA);
    assert_eq!(b.read(OSEVENT_CTRL), INTENA | INTRFLAG);
    b.write(OSTIMER, CLOCKENABLE | SOFTRESET);
    assert_eq!(b.read(OSTIMER), CLOCKENABLE | SOFTRESET);
    until(&mut b, start, 300);
    assert_eq!((count(&mut b), b.read(OSEVENT_CTRL)), (0, 0));
    assert_eq!(b.read(MATCH_L), gray(100) as u32);
    b.write(OSTIMER, CLOCKENABLE);
    let start = b.0.now();
    until(&mut b, start, 99);
    assert_eq!((count(&mut b), b.read(OSEVENT_CTRL)), (gray(99), 0));
    until(&mut b, start, 100);
    assert_eq!((count(&mut b), b.read(OSEVENT_CTRL)), (gray(100), INTRFLAG));
}

/// Sections 30.6.1 to 30.6.7: the counter "resets only on POR or a software
/// reset", and the others on "system reset". Table 310: the PMC's register is
/// "Reset by: PoR, Brown Out Detectors Reset".
#[test]
fn the_counter_goes_on_through_a_reset() {
    let (mut b, start) = timer();
    match_write(&mut b, 100);
    until(&mut b, start, 200);
    b.write(OSEVENT_CTRL, INTENA);
    b.0.reset(Reset::Software).unwrap();
    assert_eq!(b.read(OSTIMER), CLOCKENABLE);
    until(&mut b, start, 400);
    b.write(AHBCLKCTRLSET1, OSTIMER_BIT);
    assert_eq!(count(&mut b), gray(400));
    let registers = [MATCH_L, MATCH_H, OSEVENT_CTRL].map(|register| b.read(register));
    assert_eq!(registers, [!0, 0x3FF, 0]);
    match_write(&mut b, 410);
    until(&mut b, start, 410);
    assert_eq!(b.read(OSEVENT_CTRL), INTRFLAG);
    // OSTIMER_RST of PRESETCTRL1.
    b.write(PRESETCTRLSET1, OSTIMER_BIT);
    b.write(PRESETCTRLCLR1, OSTIMER_BIT);
    assert_eq!((count(&mut b), b.read(OSEVENT_CTRL)), (gray(410), 0));
    b.0.reset(Reset::BrownOut).unwrap();
    assert_eq!(b.read(OSTIMER), OSC32KPD);
    until(&mut b, start, 500);
    b.write(AHBCLKCTRLSET1, OSTIMER_BIT);
    assert_eq!(count(&mut b), gray(410));
    b.0.reset(Reset::PowerOn).unwrap();
    b.write(AHBCLKCTRLSET1, OSTIMER_BIT);
    assert_eq!(count(&mut b), 0);
}

#[test]
fn the_timer_counts_while_its_registers_have_no_clock() {
    let (mut b, start) = timer();
    b.write(AHBCLKCTRLCLR1, OSTIMER_BIT);
    until(&mut b, start, 100);
    b.write(AHBCLKCTRLSET1, OSTIMER_BIT);
    assert_eq!(count(&mut b), gray(100));
}

/// Table 310: OSC32KPD. Table 311: the 32 kHz FRO is on "when the OSC32KPD bit
/// in OSTIMER register = 0 and the SEL bit in the RTCOSC32K = 0".
#[test]
fn osc32kpd_has_the_oscillator_run() {
    let mut b = Bench::new();
    b.rtc_oscillator_off();
    assert!(b.refusal(MAINCLKSELB, 3).contains("the 32 kHz FRO, which is off"));
    let mut b = Bench::new();
    b.write(OSTIMER, 0);
    b.rtc_oscillator_off();
    assert_eq!(b.read(RTC), 1 << 8);
    b.write(MAINCLKSELB, 3);
    assert_eq!(b.hz(), 32_768);
}

#[test]
fn a_match_without_the_clock_is_a_finding() {
    let mut b = Bench::new();
    b.write(AHBCLKCTRLSET1, OSTIMER_BIT);
    assert!(b.0.write(MATCH_L, Size::Word, 5).is_err());
    assert_eq!(b.findings(), [(FindingKind::ClockStopped, "OSTIMER")]);
    b.0.sim.allow(FindingKind::ClockStopped);
    b.write(MATCH_H, 0);
    b.wait(Time::from_ms(1)).unwrap();
    assert_eq!(b.read(OSEVENT_CTRL), 0);
}

#[test]
fn what_is_not_modelled_is_a_fault() {
    for (register, value, what) in [
        (EVTIMERL, 0, "only read"),
        (CAPTURE_L, 0, "only read"),
        (MATCH_H, 1 << 10, "reserved"),
        (OSEVENT_CTRL, 1 << 3, "reserved"),
        (EVTIMERL + 0x18, 0, "OSTIMER"),
        (OSTIMER, 1 << 4, "reserved"),
    ] {
        let fault = timer().0.refusal(register, value);
        assert!(fault.contains(what), "{fault}");
    }
    for register in [CAPTURE_L, CAPTURE_L + 4] {
        let fault = timer().0.0.read(register, Size::Word).unwrap_err().to_string();
        assert!(fault.contains("OSTIMER") && fault.contains("SEV"), "{fault}");
    }
}
