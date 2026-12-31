//! The windowed watchdog timer of the LPC55S69 against the user manual, UM11126
//! rev 2.8 chapter 29.

use microsim_core::FindingKind;
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::Time;

use crate::bench::{Bench, PMC, SYSCON};

const PRESETCTRLSET0: u32 = SYSCON + 0x120;
const PRESETCTRLCLR0: u32 = SYSCON + 0x140;
const AHBCLKCTRLSET0: u32 = SYSCON + 0x220;
const AHBCLKCTRLCLR0: u32 = SYSCON + 0x240;
const WWDT_BIT: u32 = 1 << 22;
const WDTCLKDIV: u32 = SYSCON + 0x38C;
const HALT: u32 = 1 << 30;
const AOREG1: u32 = PMC + 0x84;
const WDTRESET: u32 = 1 << 8;

const MOD: u32 = 0x4000_C000;
const TC: u32 = MOD + 0x04;
const FEED: u32 = MOD + 0x08;
const TV: u32 = MOD + 0x0C;
const WARNINT: u32 = MOD + 0x14;
const WINDOW: u32 = MOD + 0x18;
const IRQ: u32 = 0;

const WDEN: u32 = 1;
const WDRESET: u32 = 1 << 1;
const WDTOF: u32 = 1 << 2;
const WDINT: u32 = 1 << 3;
const WDPROTECT: u32 = 1 << 4;

fn us(count: u64) -> Time {
    Time::from_us(count)
}

/// `b` with the clocks of the watchdog on, whose edges are half a microsecond
/// from now.
fn clocked(mut b: Bench) -> Bench {
    b.write(AHBCLKCTRLSET0, WWDT_BIT);
    b.write(WDTCLKDIV, 0);
    b.wait(Time::from_ns(500)).unwrap();
    b
}

fn feed(b: &mut Bench) {
    b.write(FEED, 0xAA);
    b.write(FEED, 0x55);
}

/// A watchdog with `mode`, which counts down from `constant` from the next
/// clock on. The registers after those are set first.
fn running(mode: u32, constant: u32, registers: &[(u32, u32)]) -> Bench {
    let mut b = clocked(Bench::sleeping());
    b.write(TC, constant);
    b.write(MOD, mode);
    for &(register, value) in registers {
        b.write(register, value);
    }
    feed(&mut b);
    b
}

/// Whether the watchdog has reset the chip, by the cause that the PMC has.
fn was_reset(b: &mut Bench) -> bool {
    b.read(AOREG1) == WDTRESET
}

/// Table 580, and table 105 of WDTCLKDIV.
#[test]
fn the_registers_have_their_reset_values() {
    let mut b = Bench::new();
    assert_eq!(b.read(WDTCLKDIV), HALT);
    b.write(AHBCLKCTRLSET0, WWDT_BIT);
    let registers = [MOD, TC, TV, WARNINT, WINDOW].map(|register| b.read(register));
    assert_eq!(registers, [0, 0xFF, 0xFF, 0, 0xFF_FFFF]);
}

/// Section 29.5: "a fixed (divide by 4) pre-scaler and a 24-bit counter which
/// decrements when clocked". Table 105: WDTCLKDIV divides by DIV + 1.
#[test]
fn the_watchdog_counts_down_every_four_clocks() {
    let mut b = running(WDEN, 1000, &[]);
    assert_eq!(b.read(TV), 0xFF);
    b.wait(us(1)).unwrap();
    assert_eq!(b.read(TV), 1000);
    b.wait(us(3)).unwrap();
    assert_eq!(b.read(TV), 1000);
    b.wait(us(1)).unwrap();
    assert_eq!(b.read(TV), 999);
    b.wait(us(400)).unwrap();
    assert_eq!(b.read(TV), 899);
    b.write(WDTCLKDIV, 63);
    b.wait(us(400 * 64 + 100)).unwrap();
    assert_eq!(b.read(TV), 799);
    b.write(WDTCLKDIV, HALT);
    b.wait(us(10_000)).unwrap();
    assert_eq!(b.read(TV), 799);
}

/// Section 29.2: a time-out after TWDCLK x 256 x 4 at least. Section 29.6.2:
/// "Writing a value below 0xFF will cause 0x00 00FF to be loaded into the TC."
/// Table 581: WDTOF "Causes a chip reset if WDRESET = 1."
#[test]
fn a_watchdog_that_is_not_fed_resets_the_chip() {
    for (constant, warning, clocks) in
        [(0, 0, 1024), (0xFF, 0, 1024), (0x100, 0x80, 1028), (5000, 0, 20_004)]
    {
        let mut b = running(WDEN | WDRESET, constant, &[(WARNINT, warning)]);
        assert_eq!(b.read(TC), constant.max(0xFF));
        b.wait(us(clocks)).unwrap();
        assert!(!was_reset(&mut b), "{constant}");
        b.wait(us(1)).unwrap();
        assert!(was_reset(&mut b), "{constant}");
        b.write(AHBCLKCTRLSET0, WWDT_BIT);
        assert_eq!((b.read(MOD), b.read(TC)), (WDTOF, 0xFF));
        // It does not run again by itself.
        b.wait(us(100_000)).unwrap();
        b.0.reset(Reset::Software).unwrap();
        b.write(AHBCLKCTRLSET0, WWDT_BIT);
        assert_eq!(b.read(MOD), WDTOF);
        b.write(MOD, 0);
        assert_eq!(b.read(MOD), 0);
    }
}

/// Section 29.6.3.
#[test]
fn a_feed_loads_tc_again() {
    let mut b = running(WDEN | WDRESET, 300, &[]);
    for _ in 0..10 {
        b.wait(us(1100)).unwrap();
        feed(&mut b);
    }
    assert!(!was_reset(&mut b));
    // "Every time a feed sequence occurs the value in the TC is loaded."
    b.write(TC, 2000);
    b.wait(us(4)).unwrap();
    assert_eq!(b.read(TV), 300);
    feed(&mut b);
    b.wait(us(1)).unwrap();
    assert_eq!(b.read(TV), 2000);
}

/// Section 29.6.3: "Setting the WDEN bit in the WDMOD register is not
/// sufficient to enable the watchdog. [...] Until then, the watchdog will
/// ignore feed errors."
#[test]
fn the_watchdog_starts_with_a_feed_after_wden() {
    let mut b = clocked(Bench::sleeping());
    b.write(TC, 1000);
    feed(&mut b);
    b.wait(us(100)).unwrap();
    assert_eq!(b.read(TV), 1000);
    b.write(MOD, WDEN | WDRESET);
    for value in [0x55, 0xAA, 0x12, 0xAA] {
        b.write(FEED, value);
    }
    b.write(WINDOW, 500);
    b.wait(us(10_000)).unwrap();
    assert_eq!((b.read(TV), b.read(MOD)), (1000, WDEN | WDRESET));
    // The first is not bound by the window.
    feed(&mut b);
    b.wait(us(5)).unwrap();
    assert_eq!((b.read(TV), b.read(MOD)), (999, WDEN | WDRESET));
}

/// Section 29.6.3: "After writing 0xAA to WDFEED, access to any watchdog
/// register other than writing 0x55 to WDFEED causes an immediate
/// reset/interrupt when the watchdog is enabled, and sets the WDTOF flag."
#[test]
fn a_wrong_feed_is_a_watchdog_event() {
    type Accesses = fn(&mut Bench);
    let errors: [(&str, Accesses); 6] = [
        ("0x55 alone", |b| b.write(FEED, 0x55)),
        ("another value", |b| {
            b.write(FEED, 0xAA);
            b.write(FEED, 0x56);
        }),
        ("0xAA twice", |b| {
            b.write(FEED, 0xAA);
            b.write(FEED, 0xAA);
        }),
        ("a write", |b| {
            b.write(FEED, 0xAA);
            b.write(WARNINT, 0);
        }),
        ("a read", |b| {
            b.write(FEED, 0xAA);
            b.read(TV);
        }),
        ("a value above a byte's", |b| {
            b.write(FEED, 0xAA);
            assert!(b.refusal(FEED, 0x155).contains("reserved"));
            b.write(FEED, 0x54);
        }),
    ];
    for (what, error) in errors {
        for mode in [WDEN, WDEN | WDRESET] {
            let mut b = running(mode, 1000, &[]);
            b.wait(us(10)).unwrap();
            error(&mut b);
            b.wait(us(1)).unwrap();
            let resets = mode & WDRESET != 0;
            assert_eq!(was_reset(&mut b), resets, "{what}");
            if !resets {
                assert_eq!(b.read(MOD), WDEN | WDTOF, "{what}");
            }
        }
    }
}

/// Table 581: "Once this bit is set", WDEN, WDRESET and WDPROTECT stay. WDTOF
/// is "Cleared by software writing a 0".
#[test]
fn the_mode_bits_can_only_be_set() {
    let mode = WDEN | WDRESET | WDPROTECT;
    let mut b = clocked(Bench::sleeping());
    b.write(MOD, WDTOF | WDINT);
    assert_eq!(b.read(MOD), 0);
    b.write(MOD, mode);
    b.write(MOD, 0);
    assert_eq!(b.read(MOD), mode);
    let mut b = running(WDEN, 0xFF, &[]);
    b.wait(us(2000)).unwrap();
    assert_eq!(b.read(MOD), WDEN | WDTOF | WDINT);
    b.write(MOD, WDTOF);
    assert_eq!(b.read(MOD), WDEN | WDTOF | WDINT);
    b.write(MOD, 0);
    assert_eq!(b.read(MOD), WDEN | WDINT);
}

/// Figure 104: WDTOF resets the chip through the switch that WDRESET closes.
/// The flag stays through a watchdog reset (note 1 to table 581).
#[test]
fn setting_wdreset_with_wdtof_set_resets_the_chip() {
    let mut b = running(WDEN | WDRESET, 0xFF, &[]);
    b.wait(us(1100)).unwrap();
    b.write(AHBCLKCTRLSET0, WWDT_BIT);
    b.write(MOD, WDTOF | WDRESET);
    b.wait(us(1)).unwrap();
    b.write(AHBCLKCTRLSET0, WWDT_BIT);
    assert_eq!(b.read(MOD), WDTOF);
    b.write(MOD, WDRESET);
    b.wait(us(1)).unwrap();
    assert_eq!(b.read(MOD), WDRESET);
    // Only these two clear it.
    for (reset, kept) in [
        (Reset::Software, true),
        (Reset::BrownOut, true),
        (Reset::External, false),
        (Reset::PowerOn, false),
    ] {
        let mut b = running(WDEN, 0xFF, &[]);
        b.wait(us(1100)).unwrap();
        b.0.reset(reset).unwrap();
        b.write(AHBCLKCTRLSET0, WWDT_BIT);
        assert_eq!(b.read(MOD), if kept { WDTOF } else { 0 }, "{reset:?}");
    }
}

/// Figure 107 and section 29.6.5: WDINT is set "after the subsequent WDCLK"
/// once the counter is no longer greater than WARNINT.
#[test]
fn the_warning_comes_before_the_time_out() {
    let mut b = running(WDEN | WDRESET, 0x500, &[(WARNINT, 0x3FF)]);
    b.wait(us(1 + 4 * (0x500 - 0x3FF))).unwrap();
    assert_eq!((b.read(TV), b.read(MOD)), (0x3FF, WDEN | WDRESET));
    b.wait(us(1)).unwrap();
    assert_eq!((b.read(TV), b.read(MOD)), (0x3FF, WDEN | WDRESET | WDINT));
    // "this bit cannot be cleared while the WARNINT value is equal to the value
    // of the TV register"
    b.write(MOD, WDINT);
    assert_eq!(b.read(MOD), WDEN | WDRESET | WDINT);
    b.wait(us(3)).unwrap();
    assert_eq!(b.read(TV), 0x3FE);
    b.write(MOD, 0);
    assert_eq!(b.read(MOD), WDEN | WDRESET | WDINT);
    b.write(MOD, WDINT);
    b.wait(us(100)).unwrap();
    assert_eq!(b.read(MOD), WDEN | WDRESET);
    // The next is a feed later, or as WARNINT is above the counter again.
    b.write(WARNINT, 0x100);
    b.write(WARNINT, 0x3F0);
    b.wait(us(1)).unwrap();
    assert_eq!(b.read(MOD), WDEN | WDRESET | WDINT);
    b.write(MOD, WDINT);
    feed(&mut b);
    b.wait(us(4 * (0x500 - 0x3F0))).unwrap();
    assert_eq!(b.read(MOD), WDEN | WDRESET);
    b.wait(us(3)).unwrap();
    assert_eq!(b.read(MOD), WDEN | WDRESET | WDINT);
}

/// Section 29.6.5: "If WARNINT is 0, the interrupt will occur at the same time
/// as the watchdog event." Table 581: it cannot be cleared then.
#[test]
fn without_a_warning_the_interrupt_comes_with_the_time_out() {
    let mut b = running(WDEN, 0x100, &[]);
    b.wait(us(1028)).unwrap();
    assert_eq!((b.read(TV), b.read(MOD)), (0, WDEN));
    b.wait(us(1)).unwrap();
    assert_eq!((b.read(TV), b.read(MOD)), (0, WDEN | WDTOF | WDINT));
    b.write(MOD, WDINT);
    assert_eq!(b.read(MOD), WDEN | WDINT);
    feed(&mut b);
    b.wait(us(1)).unwrap();
    b.write(MOD, WDINT);
    assert_eq!((b.read(TV), b.read(MOD)), (0x100, WDEN));
}

/// Table 582: "the watchdog interrupt request will be generated".
#[test]
fn the_warning_requests_the_interrupt() {
    let mut b = clocked(Bench::counting(MOD, WDINT));
    b.write(MOD, WDEN);
    b.write(WARNINT, 0x80);
    b.write(TC, 0x180);
    for _ in 0..3 {
        feed(&mut b);
        b.wait(us(1000)).unwrap();
        assert_eq!(b.read(MOD), WDEN);
        b.wait(us(100)).unwrap();
        assert_eq!(b.read(MOD), WDEN);
        // The handler runs again until the counter has gone on.
        assert!(b.interrupts(IRQ) > 0);
        b.write(0x2000_0000 + 4 * (16 + IRQ), 0);
    }
}

/// Figures 105 and 106: with WINDOW = 0x1200, a feed at 0x1258 resets the chip,
/// and one from 0x1200 on does not. Section 29.6.6: "If a feed sequence occurs
/// when TV is greater than the value in WINDOW, a watchdog event will occur."
#[test]
fn a_feed_before_the_window_resets_the_chip() {
    for (at, resets) in [(0x1258, true), (0x1201, true), (0x1200, false), (0x11FD, false)] {
        let mut b = running(WDEN | WDRESET, 0x2000, &[(WINDOW, 0x1200), (WARNINT, 0x3FF)]);
        b.wait(us(1 + 4 * (0x2000 - at))).unwrap();
        assert_eq!(b.read(TV), at as u32);
        feed(&mut b);
        b.wait(us(1)).unwrap();
        assert_eq!(was_reset(&mut b), resets, "{at:#x}");
        if !resets {
            assert_eq!(b.read(TV), 0x2000);
        }
    }
}

/// Table 581: with WDPROTECT, a feed "can be performed only after the watchdog
/// timer is below the value of WDWARNING and WDWINDOW", and "an attempt [...]
/// to write to the TC register" sets WDTOF (section 29.6.1).
#[test]
fn wdprotect_has_a_feed_wait_for_the_warning() {
    let protected = || {
        let mut b = running(WDEN | WDRESET, 0x200, &[(WARNINT, 0x100)]);
        b.wait(us(3)).unwrap();
        b.write(MOD, WDPROTECT);
        b
    };
    for (at, resets) in [(0x101, true), (0x100, false), (0x80, false)] {
        let mut b = protected();
        b.wait(us(4 * (0x200 - at) - 2)).unwrap();
        assert_eq!(b.read(TV), at as u32);
        feed(&mut b);
        b.wait(us(1)).unwrap();
        assert_eq!(was_reset(&mut b), resets, "{at:#x}");
    }
    let mut b = protected();
    b.write(TC, 0x300);
    b.wait(us(1)).unwrap();
    assert!(was_reset(&mut b));
}

/// Its clock is that of the FRO.
#[test]
fn the_watchdog_counts_while_its_registers_have_no_clock() {
    let mut b = running(WDEN | WDRESET, 0xFF, &[]);
    b.write(AHBCLKCTRLCLR0, WWDT_BIT);
    b.wait(us(1100)).unwrap();
    assert!(was_reset(&mut b));
}

/// Table 45: WWDT_RST, which NXP's driver uses before it starts the watchdog.
/// Section 29.2: "Once enabled, requires a hardware reset or a watchdog reset
/// to be disabled."
#[test]
fn wwdt_rst_resets_a_watchdog_that_does_not_run() {
    let mut b = clocked(Bench::sleeping());
    b.write(MOD, WDEN);
    b.write(TC, 1000);
    b.write(PRESETCTRLSET0, WWDT_BIT);
    b.write(PRESETCTRLCLR0, WWDT_BIT);
    assert_eq!((b.read(MOD), b.read(TC)), (0, 0xFF));
    let mut b = running(WDEN, 1000, &[]);
    b.write(PRESETCTRLSET0, WWDT_BIT);
    let fault = b.wait(us(1)).unwrap_err().to_string();
    assert!(fault.contains("while the watchdog runs"), "{fault}");
}

/// Table 105: HALT and RESET of the divider, which is halted after reset.
#[test]
fn starting_the_watchdog_without_its_clock_is_a_finding() {
    for divider in [HALT, 1 << 29] {
        let mut b = Bench::new();
        b.write(AHBCLKCTRLSET0, WWDT_BIT);
        b.write(WDTCLKDIV, divider);
        b.write(MOD, WDEN);
        b.write(FEED, 0xAA);
        assert_eq!(b.findings(), []);
        assert!(b.0.write(FEED, Size::Word, 0x55).is_err());
        assert_eq!(b.findings(), [(FindingKind::ClockStopped, "WWDT")]);
    }
}

/// Tables 581 to 587, and section 29.5.2: "software must add a delay of three
/// WDCLK clock cycles between the feed sequence and the time the WDPROTECT bit
/// is enabled".
#[test]
fn what_is_not_modelled_is_a_fault() {
    for (register, value, what) in [
        (MOD, 1 << 5, "reserved"),
        (TC, 1 << 24, "reserved"),
        (WINDOW, 1 << 24, "reserved"),
        (WARNINT, 1 << 10, "reserved"),
        (TV, 0, "only read"),
        (MOD + 0x10, 0, "WWDT"),
        (WDTCLKDIV, 0x40, "reserved"),
        (MOD, WDPROTECT, "within three clocks"),
    ] {
        let fault = running(WDEN, 1000, &[]).refusal(register, value);
        assert!(fault.contains(what), "{fault}");
    }
    let mut b = running(WDEN, 1000, &[]);
    b.wait(us(2)).unwrap();
    assert!(b.refusal(MOD, WDPROTECT).contains("within three clocks"));
    b.wait(us(1)).unwrap();
    b.write(MOD, WDPROTECT);
    let fault = Bench::new().0.read(FEED, Size::Word);
    assert!(fault.is_err());
}
