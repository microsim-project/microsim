//! The secure GPIO and the secure PINT of the LPC55S69 against the user manual,
//! UM11126 rev 2.8 chapters 17 and 19. What they share with the GPIO and PINT
//! is tested there.

use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Level};

use crate::bench::{Bench, SYSCON};

const PRESETCTRLSET2: u32 = SYSCON + 0x128;
const PRESETCTRLCLR2: u32 = SYSCON + 0x148;
const AHBCLKCTRLSET0: u32 = SYSCON + 0x220;
const AHBCLKCTRLSET2: u32 = SYSCON + 0x228;
const AHBCLKCTRLCLR2: u32 = SYSCON + 0x248;
/// The clocks of INPUTMUX, IOCON, both ports of the GPIO and PINT.
const CLOCKS: u32 = 1 << 11 | 1 << 13 | 3 << 14 | 1 << 18;
/// The bits of the secure GPIO and the secure PINT (table 57).
const GPIO_SEC: u32 = 1 << 29;
const GPIO_SEC_INT: u32 = 1 << 30;

/// The registers of port 0 of the GPIO, and those of the secure GPIO (table
/// 357).
const GPIO: u32 = 0x4008_C000;
const SECGPIO: u32 = 0x400A_8000;
const BYTES: u32 = 0x0000;
const WORDS: u32 = 0x1000;
const DIR: u32 = 0x2000;
const MASK: u32 = 0x2080;
const PIN: u32 = 0x2100;
const MPIN: u32 = 0x2180;
const SET: u32 = 0x2200;
const CLR: u32 = 0x2280;
const NOT: u32 = 0x2300;
const DIRSET: u32 = 0x2380;
const DIRCLR: u32 = 0x2400;
const DIRNOT: u32 = 0x2480;

/// The function P0_SEC of a pin (table 342), with the digital input on.
const SECURE: u32 = 10 | DIGIMODE;
const DIGIMODE: u32 = 1 << 8;

const fn iocon(pin: u32) -> u32 {
    0x4000_1000 + 4 * pin
}

/// A chip with the clocks on that these need.
fn chip() -> Bench {
    clocked(Bench::new())
}

fn clocked(mut b: Bench) -> Bench {
    b.write(AHBCLKCTRLSET0, CLOCKS);
    b.write(AHBCLKCTRLSET2, GPIO_SEC | GPIO_SEC_INT);
    b
}

/// Section 17.6.2: "Two conditions must be met in order for a pin's output bit
/// to be driven onto the pin", FUNC of 10 and a 1 in DIR.
#[test]
fn a_pin_follows_the_gpio_that_is_its_function() {
    let mut b = chip();
    b.write(SECGPIO + DIRSET, 1 << 4);
    b.write(SECGPIO + SET, 1 << 4);
    b.write(GPIO + DIRSET, 1 << 4);
    assert_eq!(b.level("PIO0_4"), Level::Low);
    b.write(iocon(4), SECURE);
    assert_eq!(b.level("PIO0_4"), Level::High);
    b.write(GPIO + DIRCLR, 1 << 4);
    assert_eq!(b.level("PIO0_4"), Level::High);
    b.write(SECGPIO + DIRCLR, 1 << 4);
    assert_eq!(b.level("PIO0_4"), Level::Floating);
}

/// Table 357 and sections 17.5.1 to 17.5.12.
#[test]
fn the_secure_gpio_has_the_registers_of_one_port() {
    let mut b = chip();
    for register in [DIR, MASK, SET] {
        assert_eq!(b.read(SECGPIO + register), 0, "{register:#x}");
    }
    for pin in [0, 4, 31] {
        b.write(iocon(pin), SECURE);
    }
    let all = 1 << 31 | 1 << 4 | 1;
    b.write(SECGPIO + DIR, all);
    for (register, value, out) in [
        (SET, all, all),
        (CLR, 1 << 4, 1 << 31 | 1),
        (NOT, 1 << 4 | 1, 1 << 31 | 1 << 4),
        (PIN, 1, 1),
        (MASK, 1, 1),
        (MPIN, 1 << 31, 1 << 31 | 1),
        (BYTES + 4, 0x0101_0101, 1 << 31 | 0xF << 4 | 1),
        (WORDS + 4 * 31, 0, 0xF << 4 | 1),
        (WORDS + 4 * 31, 2, 1 << 31 | 0xF << 4 | 1),
    ] {
        b.write(SECGPIO + register, value);
        b.wait(Time::from_us(1)).unwrap();
        assert_eq!(b.read(SECGPIO + SET), out, "{register:#x} {value:#x}");
        assert_eq!(b.read(SECGPIO + PIN) & all, out & all, "{register:#x} {value:#x}");
    }
    assert_eq!(b.read(SECGPIO + MPIN) & all, 1 << 31 | 1 << 4);
    assert_eq!(b.read(SECGPIO + WORDS + 4 * 31), !0);
    assert_eq!(b.0.read(SECGPIO + BYTES + 31, Size::Byte).unwrap(), 1);
    b.write(SECGPIO + DIRNOT, 1 << 4 | 1 << 6);
    assert_eq!(b.read(SECGPIO + DIR), 1 << 31 | 1 << 6 | 1);
    // The GPIO has its own.
    for register in [DIR, MASK, SET] {
        assert_eq!(b.read(GPIO + register), 0, "{register:#x}");
    }
}

/// Section 17.1: "Secure GPIO registers support up to the 32 pins on port 0".
/// Table 342 has FUNC 10 on the pins of port 0 alone.
#[test]
fn the_secure_gpio_has_no_port_1() {
    let mut b = chip();
    for (register, size) in [
        (32, Size::Byte),
        (WORDS + 4 * 32, Size::Word),
        (DIR + 4, Size::Word),
        (PIN + 4, Size::Word),
    ] {
        let fault = b.0.read(SECGPIO + register, size).unwrap_err().to_string();
        assert!(fault.contains("SECGPIO: offset"), "{fault}");
    }
    let fault = b.refusal(iocon(32 + 4), SECURE);
    assert!(fault.contains("a function of a pin without a model"), "{fault}");
}

/// Sections 46.3.4 and 46.4.68: the masks are for the normal GPIO.
#[test]
fn the_secure_gpio_reads_a_pin_that_is_hidden_from_the_gpio() {
    let mut b = chip();
    b.write(iocon(4), SECURE);
    let driver = b.driver_add("PIO0_4");
    b.drive(driver, Drive::High);
    b.write(0x400A_CF80, !(1 << 4));
    b.wait(Time::from_us(1)).unwrap();
    assert_eq!([GPIO, SECGPIO].map(|gpio| b.read(gpio + PIN) >> 4 & 1), [0, 1]);
}

/// Tables 47 and 57.
#[test]
fn the_secure_gpio_has_a_clock_and_a_reset() {
    let mut b = chip();
    b.write(iocon(4), SECURE);
    for register in [DIR, SET, MASK] {
        b.write(SECGPIO + register, 1 << 4);
    }
    b.write(GPIO + DIR, 1 << 5);
    b.write(PRESETCTRLSET2, GPIO_SEC);
    assert_eq!(b.level("PIO0_4"), Level::Floating);
    b.write(PRESETCTRLCLR2, GPIO_SEC);
    assert_eq!([DIR, SET, MASK].map(|register| b.read(SECGPIO + register)), [0; 3]);
    assert_eq!(b.read(GPIO + DIR), 1 << 5);
    b.write(AHBCLKCTRLCLR2, GPIO_SEC);
    let fault = b.refusal(SECGPIO + DIR, 0);
    assert!(fault.contains("SECGPIO") && fault.contains("clock"), "{fault}");
}

const PINTSEL0: u32 = 0x4000_60C0;
const PINTSECSEL0: u32 = 0x4000_61E0;
const SECPINT: u32 = 0x4000_5000;
const ISEL: u32 = SECPINT;
const IENR: u32 = SECPINT + 0x04;
const IENF: u32 = SECPINT + 0x10;
const RISE: u32 = SECPINT + 0x1C;
const IST: u32 = SECPINT + 0x24;
const PMCTRL: u32 = SECPINT + 0x28;
const PMSRC: u32 = SECPINT + 0x2C;
const PMCFG: u32 = SECPINT + 0x30;

/// A chip that counts its interrupts, with PIO0_5 and PIO0_9 as the inputs 0
/// and 1 of the secure PINT, which are low, and as 1 and 0 of PINT.
fn inputs() -> (Bench, [DriverId; 2]) {
    let mut b = clocked(Bench::counting(IST, 3));
    let drivers = [5, 9].map(|pin| {
        let driver = b.driver_add(&format!("PIO0_{pin}"));
        b.drive(driver, Drive::Low);
        b.write(iocon(pin), DIGIMODE);
        driver
    });
    for (n, pin) in [(0, 5), (1, 9)] {
        b.write(PINTSECSEL0 + 4 * n, pin);
        b.write(PINTSEL0 + 4 * (1 - n), pin);
    }
    b.wait(Time::from_us(10)).unwrap();
    (b, drivers)
}

fn drive(b: &mut Bench, driver: DriverId, drive: Drive) {
    b.drive(driver, drive);
    b.wait(Time::from_us(20)).unwrap();
}

/// How often each interrupt of the secure PINT was taken (table 8).
fn taken(b: &mut Bench) -> [u32; 2] {
    [50, 51].map(|irq| b.interrupts(irq))
}

/// Table 375: "PIO0_0 to PIO0_31 correspond to numbers 0 to 31", and the value
/// after reset.
#[test]
fn pintsecsel_selects_a_pin_of_port_0() {
    let mut b = chip();
    for register in [PINTSECSEL0, PINTSECSEL0 + 4] {
        assert_eq!(b.read(register), 0x3F);
        b.write(register, 31);
        assert_eq!(b.read(register), 31);
        b.write(register, 0x3F);
        assert!(b.refusal(register, 32).contains("a pin number of 32 or more"));
    }
    assert_eq!(b.read(PINTSEL0), 0x7F);
}

/// Table 8 and sections 19.6.2 and 19.6.5.
#[test]
fn each_secure_input_has_an_interrupt_of_its_own() {
    let (mut b, [first, second]) = inputs();
    b.write(IENR, 1);
    b.write(IENF, 2);
    drive(&mut b, first, Drive::High);
    assert_eq!(taken(&mut b), [1, 0]);
    drive(&mut b, second, Drive::High);
    assert_eq!((taken(&mut b), b.read(RISE)), ([1, 0], 2));
    drive(&mut b, second, Drive::Low);
    assert_eq!(taken(&mut b), [1, 1]);
    // PINT has its own edges, and none of its interrupts is enabled.
    assert_eq!(b.read(0x4000_4000 + 0x1C), 3);
    assert_eq!([4, 5].map(|irq| b.interrupts(irq)), [0, 0]);
}

/// Section 19.6.1.
#[test]
fn a_secure_input_can_be_level_sensitive() {
    let (mut b, [first, _]) = inputs();
    b.write(ISEL, 1);
    b.write(IENF, 1);
    b.write(IENR, 1);
    assert_eq!(b.read(IST), 0);
    // Its handler writes IST, which inverts the active level.
    drive(&mut b, first, Drive::High);
    assert_eq!((taken(&mut b), b.read(IENF)), ([1, 0], 0));
}

/// Table 395 and those after it: "Reserved. [...] only zero should be written".
#[test]
fn the_secure_pint_has_the_bits_of_two_inputs() {
    let mut b = chip();
    for register in (ISEL..=IST).step_by(4) {
        b.write(register, 3);
        let fault = b.refusal(register, 4);
        assert!(fault.contains("SECPINT: setting a reserved bit"), "{register:#x}: {fault}");
    }
}

/// Have each slice have an input and a condition, and end the product terms at
/// `endpoints`.
fn pattern(b: &mut Bench, slices: &[(u32, u32)], endpoints: u32) {
    let fields = slices.iter().zip(0..).fold((0, 0), |(sources, terms), (slice, n)| {
        (sources | slice.0 << (8 + 3 * n), terms | slice.1 << (8 + 3 * n))
    });
    b.write(PMSRC, fields.0);
    b.write(PMCFG, fields.1 | endpoints);
    b.write(PMCTRL, 1);
    b.wait(Time::from_us(20)).unwrap();
}

/// Section 19.6.13: "Only 2 interrupt requests (from slices 0 and 1) are driven
/// to the NVIC." Table 406: the inputs 2 to 7 are "Tied to '0' as the source".
/// Table 407 has 4 for a high level and 5 for a low one.
#[test]
fn the_secure_pattern_match_has_two_inputs_and_two_interrupts() {
    let (mut b, [first, _]) = inputs();
    // For the handler, as IST has nothing for a pattern.
    b.write(0x2000_0000, RISE);
    drive(&mut b, first, Drive::High);
    // IN0 in slice 2 alone. The term of slice 7 has no condition.
    pattern(&mut b, &[(0, 6), (0, 6), (0, 4)], 0b111);
    assert_eq!(b.read(PMCTRL) >> 24, 1 << 7 | 0b100);
    assert_eq!((0..60).map(|irq| b.interrupts(irq)).sum::<u32>(), 0);
    // A low level of input 7 with IN0, and a high one of input 2.
    pattern(&mut b, &[(7, 5), (0, 4), (2, 4)], 0b110);
    assert_eq!(b.read(PMCTRL) >> 24, 1 << 7 | 0b010);
    assert_eq!(b.interrupts(50), 0);
    assert_ne!(b.interrupts(51), 0);
}

/// Tables 47 and 57.
#[test]
fn the_secure_pint_has_a_clock_and_a_reset() {
    let (mut b, [first, _]) = inputs();
    b.write(IENR, 1);
    b.write(PRESETCTRLSET2, GPIO_SEC_INT);
    b.write(PRESETCTRLCLR2, GPIO_SEC_INT);
    assert_eq!(b.read(IENR), 0);
    b.write(IENR, 1);
    b.write(AHBCLKCTRLCLR2, GPIO_SEC_INT);
    b.drive(first, Drive::High);
    let fault = b.wait(Time::from_us(1)).unwrap_err().to_string();
    assert!(fault.contains("SECPINT: a pin interrupt while its clock is off"), "{fault}");
}
