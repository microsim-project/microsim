//! The real-time clock of the LPC55S69 against the user manual, UM11126 rev 2.8
//! chapter 27.

use microsim_core::FindingKind;
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::Time;

use crate::bench::{Bench, PMC, RTC, SYSCON};

const PRESETCTRLSET0: u32 = SYSCON + 0x120;
const PRESETCTRLCLR0: u32 = SYSCON + 0x140;
const AHBCLKCTRLSET0: u32 = SYSCON + 0x220;
const AHBCLKCTRLCLR0: u32 = SYSCON + 0x240;
const RTC_BIT: u32 = 1 << 23;
const RTCOSC32K: u32 = PMC + 0x98;
const STATUSCLK: u32 = PMC + 0x74;
const PDRUNCFGCLR0: u32 = PMC + 0xC8;
const PDEN_XTAL32K: u32 = 1 << 7;

const CTRL: u32 = RTC;
const MATCH: u32 = RTC + 0x04;
const COUNT: u32 = RTC + 0x08;
const WAKE: u32 = RTC + 0x0C;
const SUBSEC: u32 = RTC + 0x10;
const GPREG0: u32 = RTC + 0x40;
const IRQ: u32 = 29;

const SWRESET: u32 = 1;
const ALARM1HZ: u32 = 1 << 2;
const WAKE1KHZ: u32 = 1 << 3;
const RTC1KHZ_EN: u32 = 1 << 6;
const RTC_EN: u32 = 1 << 7;
const RTC_OSC_PD: u32 = 1 << 8;
const RTC_SUBSEC_ENA: u32 = 1 << 10;

/// `clocks` of 32.768 kHz, and a part of a clock.
fn clocks(clocks: u64) -> Time {
    Time::from_ps(clocks * 1_000_000_000_000 / 32_768 + 1_000_000)
}

/// Run on until `count` clocks after `start`.
fn until(b: &mut Bench, start: Time, count: u64) {
    let time = start + clocks(count);
    b.wait(time - b.0.now()).unwrap();
}

/// `b` with the clock of the registers on and the RTC out of reset, a little
/// after an edge of the 32 kHz clock, and the time of that.
fn released(mut b: Bench) -> (Bench, Time) {
    b.write(AHBCLKCTRLSET0, RTC_BIT);
    b.write(CTRL, 0);
    b.wait(clocks(3) - b.0.now()).unwrap();
    let start = clocks(3) - Time::from_us(1);
    (b, start)
}

fn rtc() -> (Bench, Time) {
    released(Bench::sleeping())
}

/// Table 568.
#[test]
fn the_registers_have_their_reset_values() {
    let mut b = Bench::new();
    b.write(AHBCLKCTRLSET0, RTC_BIT);
    let registers = [CTRL, MATCH, COUNT, WAKE, SUBSEC].map(|register| b.read(register));
    assert_eq!(registers, [SWRESET, !0, 0, 0, 0]);
    for n in 0..8 {
        assert_eq!(b.read(GPREG0 + 4 * n), 0);
    }
}

/// Table 569: "The first clock to the RTC counter occurs 1 s after this bit is
/// set", and section 27.4.1: "it counts continuously at a 1 Hz clock rate".
/// Table 571: "A write loads a new initial value into the timer."
#[test]
fn the_rtc_counts_seconds_from_when_it_is_enabled() {
    let (mut b, start) = rtc();
    b.write(COUNT, 0xFFFF_FFFE);
    b.write(CTRL, RTC_EN);
    for (second, count) in [(1, !0_u32), (2, 0), (3, 1)] {
        until(&mut b, start, second * 32_768 - 1);
        assert_eq!(b.read(COUNT), count.wrapping_sub(1), "{second}");
        until(&mut b, start, second * 32_768);
        assert_eq!(b.read(COUNT), count, "{second}");
    }
    // It stands still without RTC_EN, and has a whole second after it.
    until(&mut b, start, 3 * 32_768 + 20_000);
    b.write(CTRL, 0);
    until(&mut b, start, 5 * 32_768);
    b.write(CTRL, RTC_EN);
    until(&mut b, start, 6 * 32_768 - 1);
    assert_eq!(b.read(COUNT), 1);
    until(&mut b, start, 6 * 32_768);
    assert_eq!(b.read(COUNT), 2);
}

/// Table 569: ALARM1HZ is set as the counter becomes MATCH, and "Writing a 1
/// clears this bit" where "Writing a 0 has no effect".
#[test]
fn a_match_sets_the_alarm() {
    let (mut b, start) = rtc();
    b.write(MATCH, 2);
    assert_eq!(b.read(MATCH), 2);
    b.write(CTRL, RTC_EN);
    until(&mut b, start, 2 * 32_768 - 1);
    assert_eq!(b.read(CTRL), RTC_EN);
    until(&mut b, start, 2 * 32_768);
    assert_eq!(b.read(CTRL), RTC_EN | ALARM1HZ);
    b.write(CTRL, RTC_EN);
    assert_eq!(b.read(CTRL), RTC_EN | ALARM1HZ);
    b.write(CTRL, RTC_EN | ALARM1HZ);
    assert_eq!(b.read(CTRL), RTC_EN);
    // Among several seconds that pass at once.
    b.write(MATCH, 4);
    until(&mut b, start, 6 * 32_768);
    assert_eq!((b.read(COUNT), b.read(CTRL)), (6, RTC_EN | ALARM1HZ));
}

/// Section 27.4.3: WAKE will "count from the pre-loaded value down to zero,
/// generate an interrupt and/or a wake-up command, and then turn itself off",
/// at 1024 Hz.
#[test]
fn wake_counts_down_once() {
    let (mut b, start) = rtc();
    b.write(CTRL, RTC_EN | RTC1KHZ_EN);
    b.write(WAKE, 100);
    until(&mut b, start, 31);
    assert_eq!(b.read(WAKE), 100);
    until(&mut b, start, 32);
    assert_eq!(b.read(WAKE), 99);
    until(&mut b, start, 3200 - 1);
    assert_eq!((b.read(WAKE), b.read(CTRL)), (1, RTC_EN | RTC1KHZ_EN));
    until(&mut b, start, 3200);
    assert_eq!((b.read(WAKE), b.read(CTRL)), (0, RTC_EN | RTC1KHZ_EN | WAKE1KHZ));
    // "Writing a 0 has no effect."
    b.write(CTRL, RTC_EN | RTC1KHZ_EN);
    assert_eq!(b.read(CTRL), RTC_EN | RTC1KHZ_EN | WAKE1KHZ);
    b.write(CTRL, RTC_EN | RTC1KHZ_EN | WAKE1KHZ);
    until(&mut b, start, 40_000);
    assert_eq!(b.read(CTRL), RTC_EN | RTC1KHZ_EN);
    // 0 does not start it.
    b.write(WAKE, 0);
    // The last clock before 40000 at which a millisecond starts is 1250 x 32.
    b.write(WAKE, 2);
    until(&mut b, start, 40_000 + 63);
    assert_eq!(b.read(WAKE), 1);
    until(&mut b, start, 40_000 + 64);
    assert_eq!(b.read(CTRL) & WAKE1KHZ, WAKE1KHZ);
    // "Disabling the RTC 1 kHz clock also clears the WAKE1kHz flag."
    b.write(CTRL, RTC_EN);
    assert_eq!(b.read(CTRL), RTC_EN);
}

/// Table 569: RTC1kHz_EN "has no effect when the RTC is disabled".
#[test]
fn wake_needs_both_enables() {
    let (mut b, start) = rtc();
    b.write(CTRL, RTC_EN | RTC1KHZ_EN);
    b.write(WAKE, 10);
    b.write(CTRL, RTC1KHZ_EN);
    until(&mut b, start, 1000);
    assert_eq!((b.read(WAKE), b.read(CTRL)), (10, RTC1KHZ_EN));
    b.write(CTRL, RTC_EN);
    until(&mut b, start, 2000);
    assert_eq!((b.read(WAKE), b.read(CTRL)), (10, RTC_EN));
}

/// Section 27.4.2: "Once enabled, the counter waits until the start of the next
/// one-second interval and then begins incrementing at a 32 kHz rate. It will
/// roll-over to zero and resume counting at the start of each one-second
/// interval".
#[test]
fn the_sub_second_counter_follows_the_seconds() {
    let (mut b, start) = rtc();
    b.write(CTRL, RTC_EN);
    until(&mut b, start, 1000);
    b.write(CTRL, RTC_EN | RTC_SUBSEC_ENA);
    assert_eq!(b.read(CTRL), RTC_EN | RTC_SUBSEC_ENA);
    for (at, count, clocks) in [
        (32_767, 0, 0),
        (32_768, 1, 0),
        (32_769, 1, 1),
        (65_535, 1, 32_767),
        (65_536, 2, 0),
        (70_000, 2, 70_000 - 65_536),
    ] {
        until(&mut b, start, at);
        assert_eq!((b.read(COUNT), b.read(SUBSEC)), (count, clocks), "{at}");
        b.write(CTRL, RTC_EN | RTC_SUBSEC_ENA);
    }
    // Table 573: "This counter is cleared whenever the SUBSEC_ENA bit [...] is
    // low."
    b.write(CTRL, RTC_EN);
    b.write(CTRL, RTC_EN | RTC_SUBSEC_ENA);
    until(&mut b, start, 98_303);
    assert_eq!(b.read(SUBSEC), 0);
    until(&mut b, start, 98_304 + 5);
    assert_eq!(b.read(SUBSEC), 5);
    // Table 569: it "is cleared [...] by the RTC_ENA bit".
    b.write(CTRL, RTC_SUBSEC_ENA);
    assert_eq!((b.read(CTRL), b.read(SUBSEC)), (0, 0));
}

/// Section 27.2: both "generate independent interrupt requests that go to one
/// NVIC channel".
#[test]
fn the_alarm_and_the_wake_up_timer_request_the_interrupt() {
    let control = RTC_EN | RTC1KHZ_EN;
    let (mut b, _) = released(Bench::counting(CTRL, control | ALARM1HZ | WAKE1KHZ));
    b.write(CTRL, control);
    for count in 1..3 {
        b.write(WAKE, 5);
        b.wait(Time::from_ms(3)).unwrap();
        assert_eq!(b.interrupts(IRQ), count - 1);
        b.wait(Time::from_ms(2)).unwrap();
        assert_eq!((b.interrupts(IRQ), b.read(CTRL)), (count, control));
    }
    b.write(MATCH, 1);
    b.write(SYSCON + 0x380, 0xFF);
    b.wait(Time::from_ms(1500)).unwrap();
    assert_eq!((b.interrupts(IRQ), b.read(CTRL)), (3, control));
}

/// Table 569: with SWRESET, "All register bits within the RTC will be forced to
/// their reset value except the RTC_OSC_PD and RTC_OSC_BYPASS bits".
#[test]
fn swreset_resets_the_rtc() {
    let (mut b, start) = rtc();
    b.write(GPREG0 + 28, 0x1234_5678);
    b.write(MATCH, 1);
    b.write(CTRL, RTC_EN | RTC1KHZ_EN);
    b.write(WAKE, 1);
    until(&mut b, start, 40_000);
    assert_eq!(b.read(CTRL), RTC_EN | RTC1KHZ_EN | ALARM1HZ | WAKE1KHZ);
    b.write(CTRL, RTC_EN | RTC_OSC_PD | SWRESET);
    let registers = [CTRL, MATCH, COUNT, WAKE, GPREG0 + 28].map(|register| b.read(register));
    assert_eq!(registers, [RTC_OSC_PD | SWRESET, !0, 0, 0, 0]);
    b.write(CTRL, RTC_OSC_PD);
    assert_eq!(b.read(CTRL), RTC_OSC_PD);
}

/// Table 569: "Do not attempt to write to any bits of this register at the same
/// time that the reset bit is being cleared."
#[test]
fn a_write_that_clears_swreset_and_sets_other_bits_is_a_finding() {
    for bits in [RTC_EN, RTC_EN | RTC_SUBSEC_ENA, RTC_OSC_PD] {
        let mut b = Bench::new();
        b.write(AHBCLKCTRLSET0, RTC_BIT);
        assert!(b.refusal(CTRL, bits).contains("clears SWRESET"));
        let mut b = Bench::new();
        b.0.sim.allow(FindingKind::Busy);
        b.write(AHBCLKCTRLSET0, RTC_BIT);
        b.write(CTRL, bits);
        assert_eq!(b.findings().len(), 1);
        assert_eq!(b.read(CTRL), 0);
    }
}

/// Section 27.4.4 and table 574.
#[test]
fn the_backup_registers_hold_a_value_each() {
    let (mut b, _) = rtc();
    for n in 0..8 {
        b.write(GPREG0 + 4 * n, 0x1111_1111 * n);
    }
    for n in 0..8 {
        assert_eq!(b.read(GPREG0 + 4 * n), 0x1111_1111 * n);
    }
}

/// Section 27.3: "The RTC is reset only by initial power-up of the device or
/// when an RTC software reset is applied; it is not initialized by other system
/// resets."
#[test]
fn the_rtc_counts_on_through_a_reset() {
    let (mut b, start) = rtc();
    b.write(GPREG0, 5);
    b.write(MATCH, 3);
    b.write(CTRL, RTC_EN);
    until(&mut b, start, 1);
    b.write(CTRL, RTC_EN | RTC_SUBSEC_ENA);
    for (at, reset) in [(33_000, Reset::Software), (80_000, Reset::External)] {
        until(&mut b, start, at);
        b.0.reset(reset).unwrap();
    }
    until(&mut b, start, 3 * 32_768 - 1);
    b.write(AHBCLKCTRLSET0, RTC_BIT);
    let control = RTC_EN | RTC_SUBSEC_ENA;
    assert_eq!([CTRL, COUNT, SUBSEC].map(|r| b.read(r)), [control, 2, 32_767]);
    until(&mut b, start, 3 * 32_768);
    assert_eq!([CTRL, COUNT, SUBSEC].map(|r| b.read(r)), [control | ALARM1HZ, 3, 0]);
    until(&mut b, start, 3 * 32_768 + 100);
    // RTC_SUBSEC_ENA "is cleared by a system-level POR or BOD reset".
    b.0.reset(Reset::BrownOut).unwrap();
    b.write(AHBCLKCTRLSET0, RTC_BIT);
    assert_eq!([CTRL, COUNT, SUBSEC].map(|r| b.read(r)), [RTC_EN | ALARM1HZ, 3, 0]);
    until(&mut b, start, 4 * 32_768);
    assert_eq!((b.read(COUNT), b.read(GPREG0)), (4, 5));
    b.0.reset(Reset::PowerOn).unwrap();
    b.write(AHBCLKCTRLSET0, RTC_BIT);
    assert_eq!([CTRL, COUNT, GPREG0].map(|r| b.read(r)), [SWRESET, 0, 0]);
}

/// Neither RTC_RST of PRESETCTRL0 nor its clock enable stops it.
#[test]
fn the_rtc_counts_while_its_registers_are_off() {
    let (mut b, start) = rtc();
    b.write(CTRL, RTC_EN);
    b.write(PRESETCTRLSET0, RTC_BIT);
    b.write(PRESETCTRLCLR0, RTC_BIT);
    b.write(AHBCLKCTRLCLR0, RTC_BIT);
    until(&mut b, start, 32_768);
    b.write(AHBCLKCTRLSET0, RTC_BIT);
    assert_eq!(b.read(COUNT), 1);
}

/// Table 309: SEL. The RTC runs from the crystal and keeps it running through
/// a reset, which powers it down in PDRUNCFG0.
#[test]
fn the_rtc_keeps_its_crystal_running() {
    let mut b = Bench::sleeping();
    b.crystal_add("XTAL32K", 32_768, Some(Time::from_ms(10)));
    b.write(AHBCLKCTRLSET0, RTC_BIT);
    b.write(CTRL, 0);
    b.write(PDRUNCFGCLR0, PDEN_XTAL32K);
    b.write(RTCOSC32K, 0x03FF_0009);
    b.wait(Time::from_ms(11)).unwrap();
    b.write(CTRL, RTC_EN);
    b.wait(Time::from_ms(500)).unwrap();
    b.0.reset(Reset::Software).unwrap();
    assert_eq!(b.read(STATUSCLK) & 1, 1);
    // Powering it up again does not start it anew.
    b.write(PDRUNCFGCLR0, PDEN_XTAL32K);
    b.write(PMC + 0xC0, PDEN_XTAL32K);
    assert_eq!(b.read(STATUSCLK) & 1, 1);
    b.write(AHBCLKCTRLSET0, RTC_BIT);
    b.wait(Time::from_ms(499)).unwrap();
    assert_eq!(b.read(COUNT), 0);
    b.wait(Time::from_ms(2)).unwrap();
    assert_eq!(b.read(COUNT), 1);
    // Without the RTC, nothing powers it.
    b.write(CTRL, RTC_OSC_PD);
    assert_eq!(b.read(STATUSCLK) & 1, 0);
}

/// Table 309: SEL is "Reset by: PoR, Brown Out Detectors reset". The crystal
/// oscillator stops at a reset, or as PDEN_XTAL32K is set, unless the RTC needs
/// it.
#[test]
fn the_crystal_stops_when_nothing_powers_it() {
    let crystal = || {
        let (mut b, _) = rtc();
        b.crystal_add("XTAL32K", 32_768, Some(Time::from_ms(1)));
        b.write(PDRUNCFGCLR0, PDEN_XTAL32K);
        b.wait(Time::from_ms(2)).unwrap();
        assert_eq!(b.read(STATUSCLK) & 1, 1);
        b
    };
    let mut b = crystal();
    b.write(PMC + 0xC0, PDEN_XTAL32K);
    assert_eq!(b.read(STATUSCLK) & 1, 0);
    let mut b = crystal();
    b.write(RTCOSC32K, 0x03FF_0009);
    b.write(CTRL, RTC_OSC_PD);
    b.0.reset(Reset::Software).unwrap();
    assert_eq!((b.read(RTCOSC32K), b.read(STATUSCLK) & 1), (0x03FF_0009, 0));
    let mut b = crystal();
    b.write(RTCOSC32K, 0x03FF_0009);
    b.0.reset(Reset::BrownOut).unwrap();
    assert_eq!((b.read(RTCOSC32K), b.read(STATUSCLK) & 1), (0x03FF_0008, 0));
}

/// Table 569: "All register bits within the RTC will be forced to their reset
/// value except the RTC_OSC_PD" and no other reset reaches it.
#[test]
fn rtc_osc_pd_stays_through_a_reset() {
    let (mut b, _) = rtc();
    b.write(CTRL, RTC_OSC_PD);
    b.0.reset(Reset::Software).unwrap();
    assert!(b.refusal(SYSCON + 0x284, 3).contains("the 32 kHz FRO, which is off"));
}

/// Table 569: "RTC operation is disabled" with RTC_OSC_PD, also while
/// PDEN_FRO32K has the oscillator run.
#[test]
fn rtc_osc_pd_stops_the_rtc() {
    let (mut b, start) = rtc();
    b.write(PDRUNCFGCLR0, 1 << 6);
    b.write(CTRL, RTC_EN);
    b.write(CTRL, RTC_EN | RTC_OSC_PD);
    until(&mut b, start, 70_000);
    assert_eq!(b.read(COUNT), 0);
}

/// Table 569: "RTC operation is disabled" with RTC_OSC_PD.
#[test]
fn enabling_the_rtc_without_its_clock_is_a_finding() {
    let (mut b, _) = rtc();
    b.write(CTRL, RTC_OSC_PD);
    assert_eq!(b.findings(), []);
    assert!(b.0.write(CTRL, Size::Word, RTC_OSC_PD | RTC_EN).is_err());
    assert_eq!(b.findings(), [(FindingKind::ClockStopped, "RTC")]);
    // On a crystal that does not run.
    let (mut b, _) = rtc();
    b.write(RTCOSC32K, 0x03FF_0009);
    assert!(b.0.write(CTRL, Size::Word, RTC_EN).is_err());
    assert_eq!(b.findings(), [(FindingKind::ClockStopped, "RTC")]);
}

/// Tables 569, 571 and 572 have what not to do.
#[test]
fn what_is_not_modelled_is_a_fault() {
    let held = |register, value| {
        let mut b = Bench::new();
        b.write(AHBCLKCTRLSET0, RTC_BIT);
        b.refusal(register, value)
    };
    for (register, value) in [(CTRL, SWRESET | RTC_OSC_PD), (MATCH, 0), (WAKE, 0)] {
        let fault = held(register, value);
        assert!(fault.contains("RTC") && fault.contains("SWRESET"), "{fault}");
    }
    let running = |register, value| {
        let (mut b, _) = rtc();
        b.write(CTRL, RTC_EN | RTC1KHZ_EN);
        b.write(WAKE, 5);
        b.refusal(register, value)
    };
    assert!(running(COUNT, 0).contains("while the RTC runs"));
    assert!(running(WAKE, 5).contains("while it counts"));
    for (register, value, what) in [
        (CTRL, 1 << 1, "reserved"),
        (CTRL, 1 << 11, "reserved"),
        (CTRL, 1 << 9, "bypass"),
        (CTRL, RTC_EN | RTC_SUBSEC_ENA, "before RTC_EN"),
        (WAKE, 1 << 16, "reserved"),
        (WAKE, 1, "1 kHz"),
        (SUBSEC, 0, "only read"),
        (RTC + 0x60, 0, "RTC"),
    ] {
        let fault = rtc().0.refusal(register, value);
        assert!(fault.contains(what), "{fault}");
    }
}
