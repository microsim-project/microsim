//! The micro-tick timer of the LPC55S69 against the user manual, UM11126 rev
//! 2.8 chapter 25.

use microsim_core::FindingKind;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId};

use crate::bench::{Bench, SYSCON};

const PRESETCTRLSET1: u32 = SYSCON + 0x124;
const PRESETCTRLCLR1: u32 = SYSCON + 0x144;
const AHBCLKCTRLSET0: u32 = SYSCON + 0x220;
const AHBCLKCTRLSET1: u32 = SYSCON + 0x224;
const AHBCLKCTRLCLR1: u32 = SYSCON + 0x244;
const CLOCK_CTRL: u32 = SYSCON + 0xA18;
const FRO1MHZ_UTICK_ENA: u32 = 1 << 2;
const UTICK_BIT: u32 = 1 << 10;

const UTICK: u32 = 0x4000_E000;
const CTRL: u32 = UTICK;
const STAT: u32 = UTICK + 0x04;
const CFG: u32 = UTICK + 0x08;
const CAPCLR: u32 = UTICK + 0x0C;
const CAP0: u32 = UTICK + 0x10;
const IRQ: u32 = 8;

const REPEAT: u32 = 1 << 31;
const INTR: u32 = 1;
const ACTIVE: u32 = 1 << 1;
const VALID: u32 = 1 << 31;
const DIGIMODE: u32 = 1 << 8;
const EGP: u32 = 1 << 14;

fn us(count: u64) -> Time {
    Time::from_us(count)
}

/// `b` with the timer's clocks and that of IOCON on. The clock's edges are half
/// a microsecond from now.
fn clocked(mut b: Bench) -> Bench {
    b.write(AHBCLKCTRLSET0, 1 << 13);
    b.write(AHBCLKCTRLSET1, UTICK_BIT);
    b.write(CLOCK_CTRL, FRO1MHZ_UTICK_ENA);
    b.wait(Time::from_ns(500)).unwrap();
    b
}

fn timer() -> Bench {
    clocked(Bench::new())
}

/// Table 553.
#[test]
fn the_registers_have_their_reset_values() {
    let mut b = timer();
    for register in [CTRL, STAT, CFG, CAP0, CAP0 + 4, CAP0 + 8, CAP0 + 12] {
        assert_eq!(b.read(register), 0, "{register:#x}");
    }
}

/// Table 554: "The delay will be equal to DELAYVAL + 1 periods of the timer
/// clock", and "The minimum usable value is 1, for a delay of 2 timer clocks."
#[test]
fn a_delay_is_a_clock_longer_than_delayval() {
    for delay in [1, 2, 999] {
        let mut b = timer();
        b.write(CTRL, delay);
        assert_eq!(b.read(CTRL), delay);
        b.wait(us(delay.into())).unwrap();
        assert_eq!(b.read(STAT), ACTIVE, "{delay}");
        b.wait(us(1)).unwrap();
        assert_eq!(b.read(STAT), INTR, "{delay}");
        // "One-time delay."
        b.write(STAT, 0);
        b.wait(us(5000)).unwrap();
        assert_eq!(b.read(STAT), 0, "{delay}");
    }
}

/// Table 554: with REPEAT, "Delay repeats continuously."
#[test]
fn a_repeated_delay_goes_on() {
    let mut b = timer();
    b.write(CTRL, REPEAT | 9);
    b.wait(us(9)).unwrap();
    for _ in 0..5 {
        assert_eq!(b.read(STAT), ACTIVE);
        b.wait(us(1)).unwrap();
        assert_eq!(b.read(STAT), ACTIVE | INTR);
        b.write(STAT, INTR);
        b.wait(us(9)).unwrap();
    }
    // Several at once.
    b.wait(us(100)).unwrap();
    b.write(STAT, INTR);
    assert_eq!(b.read(STAT), ACTIVE);
    b.wait(us(1)).unwrap();
    assert_eq!(b.read(STAT), ACTIVE | INTR);
}

/// Table 554: "A value of 0 stops the timer", and section 25.6.1: "Any write to
/// the CTRL register resets the counter".
#[test]
fn a_write_of_ctrl_starts_again_or_stops() {
    let mut b = timer();
    b.write(CTRL, 9);
    b.wait(us(8)).unwrap();
    b.write(CTRL, 9);
    b.wait(us(9)).unwrap();
    assert_eq!(b.read(STAT), ACTIVE);
    b.write(CTRL, REPEAT);
    assert_eq!(b.read(STAT), 0);
    b.wait(us(100)).unwrap();
    assert_eq!(b.read(STAT), 0);
}

/// Table 555: "A write of any value to this register clears this flag." Table
/// 9: UTICK is interrupt 8.
#[test]
fn the_flag_requests_the_interrupt() {
    let mut b = clocked(Bench::counting(STAT, 0));
    b.write(CTRL, REPEAT | 99);
    b.wait(us(1050)).unwrap();
    assert_eq!(b.interrupts(IRQ), 10);
    assert_eq!(b.read(STAT), ACTIVE);
}

/// Table 556: the inputs that are enabled capture at the edge that their
/// polarity selects. Table 558: "The value 1 is lower than the actual value of
/// the Micro-tick Timer at the moment of the capture event." Table 552 has the
/// pins, and table 340 their functions.
#[test]
fn an_edge_captures_the_count() {
    let pins = [
        (0, 13, 2),
        (1, 14, 2),
        (2, 15, 2),
        (0, 19, 2),
        (3, 21, 2),
        (1, 22, 2),
        (2, 46, 2),
        (3, 47, 2),
        (0, 57, 4),
        (1, 58, 4),
    ];
    for (input, pin, function) in pins {
        for falls in [false, true] {
            let mut b = timer();
            let (from, to) = match falls {
                false => (Drive::Low, Drive::High),
                true => (Drive::High, Drive::Low),
            };
            let driver = b.driver_add(&format!("PIO{}_{}", pin / 32, pin % 32));
            b.drive(driver, from);
            // PIO0_13 and PIO0_14 would be in I2C mode without EGP.
            let egp = if matches!(pin, 13 | 14) { EGP } else { 0 };
            b.write(0x4000_1000 + 4 * pin, DIGIMODE | egp | function);
            let config = (1 | u32::from(falls) << 8) << input;
            b.write(CFG, config);
            assert_eq!(b.read(CFG), config);
            b.write(CTRL, 1000);
            // It is at 1000 after one clock, and at 951 after 50.
            b.wait(us(50)).unwrap();
            b.drive(driver, to);
            assert_eq!(b.read(CAP0 + 4 * input), 0);
            b.wait(us(1)).unwrap();
            for other in 0..4 {
                let expected = if other == input { VALID | 950 } else { 0 };
                assert_eq!(b.read(CAP0 + 4 * other), expected, "pin {pin}, {falls}");
            }
            // The other edge does nothing.
            b.write(CAPCLR, 0xF);
            b.wait(us(2)).unwrap();
            b.drive(driver, from);
            b.wait(us(2)).unwrap();
            assert_eq!(b.read(CAP0 + 4 * input), 0);
        }
    }
}

/// A chip whose timer captures the rising edges of PIO0_15 as input 2.
fn capturing() -> (Bench, DriverId) {
    let mut b = timer();
    let driver = b.driver_add("PIO0_15");
    b.drive(driver, Drive::Low);
    b.write(0x4000_1000 + 4 * 15, DIGIMODE | 2);
    b.write(CFG, 1 << 2);
    (b, driver)
}

fn pulse(b: &mut Bench, driver: DriverId, high: Time) {
    b.drive(driver, Drive::High);
    b.wait(high).unwrap();
    b.drive(driver, Drive::Low);
    b.wait(us(10)).unwrap();
}

/// Section 25.6.4: CAPCLR "allows clearing previous capture values, allowing
/// new captures to take place."
#[test]
fn a_capture_stays_until_it_is_cleared() {
    let (mut b, driver) = capturing();
    b.write(CTRL, 1000);
    b.wait(us(100)).unwrap();
    pulse(&mut b, driver, us(10));
    assert_eq!(b.read(CAP0 + 8), VALID | 900);
    pulse(&mut b, driver, us(10));
    b.write(CAPCLR, 0b1011);
    assert_eq!(b.read(CAP0 + 8), VALID | 900);
    b.write(CAPCLR, 1 << 2);
    assert_eq!(b.read(CAP0 + 8), 0);
    pulse(&mut b, driver, us(10));
    assert_eq!(b.read(CAP0 + 8), VALID | 860);
}

/// The timer looks at an input at its clock edges, and at one that is enabled
/// from the level on that it has then.
#[test]
fn only_an_edge_between_two_clocks_is_captured() {
    let (mut b, driver) = capturing();
    b.write(CTRL, 1000);
    b.wait(us(10)).unwrap();
    pulse(&mut b, driver, Time::from_ns(200));
    assert_eq!(b.read(CAP0 + 8), 0);
    b.write(CFG, 0);
    b.drive(driver, Drive::High);
    b.wait(us(10)).unwrap();
    b.write(CFG, 1 << 2);
    b.wait(us(10)).unwrap();
    assert_eq!(b.read(CAP0 + 8), 0);
}

/// The manual does not say what is 1 lower than 0.
#[test]
fn a_capture_at_0_cannot_be_read() {
    // Before the start, and 0, 1 and 10 clocks after the timer was at 1.
    for (start, wait, value) in [
        (None, 0, None),
        (Some(9), 9, Some(0)),
        (Some(9), 10, None),
        (Some(9), 20, None),
        (Some(REPEAT | 9), 9, Some(0)),
        (Some(REPEAT | 9), 10, None),
        (Some(REPEAT | 9), 11, Some(8)),
    ] {
        let (mut b, driver) = capturing();
        if let Some(start) = start {
            b.write(CTRL, start);
        }
        b.wait(us(wait)).unwrap();
        pulse(&mut b, driver, us(1));
        match value {
            Some(value) => assert_eq!(b.read(CAP0 + 8), VALID | value, "{start:?} {wait}"),
            None => {
                let fault = b.0.read(CAP0 + 8, Size::Word).unwrap_err().to_string();
                assert!(fault.contains("UTICK0") && fault.contains("at 0"), "{fault}");
            }
        }
    }
}

/// An input that is enabled needs a level.
#[test]
fn a_capture_input_without_a_level_is_a_finding() {
    let mut b = timer();
    assert!(b.0.write(CFG, Size::Word, 1).is_err());
    assert_eq!(b.findings(), [(FindingKind::FloatingInput, "UTICK0")]);
}

/// Table 140: FRO1MHZ_UTICK_ENA enables the "FRO 1 MHz clock for Micro-tick
/// timer module", where section 25.3 has bit 4 for it.
#[test]
fn starting_without_the_clock_is_a_finding() {
    let mut b = Bench::new();
    b.write(AHBCLKCTRLSET1, UTICK_BIT);
    b.write(CLOCK_CTRL, 0x3FF & !FRO1MHZ_UTICK_ENA);
    b.write(CTRL, 0);
    assert_eq!(b.findings(), []);
    assert!(b.0.write(CTRL, Size::Word, 5).is_err());
    assert_eq!(b.findings(), [(FindingKind::ClockStopped, "UTICK0")]);
}

/// Its clock is not that of the bus.
#[test]
fn the_timer_counts_while_its_registers_have_no_clock() {
    let mut b = timer();
    b.write(CTRL, 9);
    b.write(AHBCLKCTRLCLR1, UTICK_BIT);
    b.wait(us(10)).unwrap();
    b.write(AHBCLKCTRLSET1, UTICK_BIT);
    assert_eq!(b.read(STAT), INTR);
}

/// Table 46: UTICK_RST.
#[test]
fn a_reset_puts_the_timer_back() {
    let (mut b, driver) = capturing();
    b.write(CTRL, REPEAT | 5);
    b.wait(us(2)).unwrap();
    pulse(&mut b, driver, us(1));
    assert_ne!(b.read(CAP0 + 8), 0);
    b.write(PRESETCTRLSET1, UTICK_BIT);
    b.write(PRESETCTRLCLR1, UTICK_BIT);
    b.wait(us(20)).unwrap();
    for register in [CTRL, STAT, CFG, CAP0 + 8] {
        assert_eq!(b.read(register), 0, "{register:#x}");
    }
}

/// Tables 553, 556 and 557.
#[test]
fn what_is_not_modelled_is_a_fault() {
    for (register, value) in
        [(CFG, 1 << 4), (CFG, 1 << 12), (CAPCLR, 1 << 4), (CAP0, 0), (CAP0 + 0x10, 0)]
    {
        let fault = timer().refusal(register, value);
        assert!(fault.contains("UTICK0"), "{fault}");
    }
    let fault = timer().0.read(CAPCLR, Size::Word).unwrap_err().to_string();
    assert!(fault.contains("UTICK0"), "{fault}");
}
