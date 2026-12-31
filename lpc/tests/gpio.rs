//! The pins of the LPC55S69 with IOCON and the GPIO, against the user manual,
//! UM11126 rev 2.8, and the data sheet, LPC55S6x rev 2.5.

use microsim_core::FindingKind;
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, Element, Level};
use microsim_core::units::Resistance;
use microsim_lpc::lpc55s69::Param;

use crate::bench::{Bench, SYSCON, config};

const PRESETCTRLSET0: u32 = SYSCON + 0x120;
const PRESETCTRLCLR0: u32 = SYSCON + 0x140;
const AHBCLKCTRLSET0: u32 = SYSCON + 0x220;
const AHBCLKCTRLCLR0: u32 = SYSCON + 0x240;
const IOCON_BIT: u32 = 1 << 13;
const GPIO_BITS: u32 = 3 << 14;

/// The registers of table 344, for port 0.
const GPIO: u32 = 0x4008_C000;
const WORDS: u32 = GPIO + 0x1000;
const DIR: u32 = GPIO + 0x2000;
const MASK: u32 = GPIO + 0x2080;
const PIN: u32 = GPIO + 0x2100;
const MPIN: u32 = GPIO + 0x2180;
const SET: u32 = GPIO + 0x2200;
const CLR: u32 = GPIO + 0x2280;
const NOT: u32 = GPIO + 0x2300;
const DIRSET: u32 = GPIO + 0x2380;
const DIRCLR: u32 = GPIO + 0x2400;
const DIRNOT: u32 = GPIO + 0x2480;

/// The register of a pin in IOCON (table 333).
const fn iocon(port: u32, pin: u32) -> u32 {
    0x4000_1000 + 0x80 * port + 4 * pin
}

/// Its fields (tables 334, 335 and 337).
const PULL_DOWN: u32 = 1 << 4;
const PULL_UP: u32 = 2 << 4;
const INVERT: u32 = 1 << 7;
const DIGIMODE: u32 = 1 << 8;
const OD: u32 = 1 << 9;
const EGP: u32 = 1 << 14;

/// A chip with the clocks of IOCON and of both ports on.
fn pins() -> Bench {
    let mut b = Bench::new();
    b.write(AHBCLKCTRLSET0, IOCON_BIT | GPIO_BITS);
    b
}

/// Section 15.4.2.2: "Pull-up enable [...] P0(12), [...] P0(5). [...] Pull-down
/// enable [...] P0(11), [...] P0(2)", and the others without either.
#[test]
fn four_pins_are_pulled_after_reset() {
    let b = Bench::new();
    for port in 0..2 {
        for pin in 0..32 {
            let level = match (port, pin) {
                (0, 5 | 12) => Level::High,
                (0, 2 | 11) => Level::Low,
                _ => Level::Floating,
            };
            assert_eq!(b.level(&format!("PIO{port}_{pin}")), level, "PIO{port}_{pin}");
        }
    }
}

/// Section 16.6.2 and tables 347 and 351 to 356.
#[test]
fn the_direction_and_output_bits_drive_the_pins() {
    let mut b = pins();
    for (port, pads) in [(0, ["PIO0_4", "PIO0_31"]), (4, ["PIO1_4", "PIO1_31"])] {
        let levels = |b: &Bench| pads.map(|pad| b.level(pad));
        b.write(DIRSET + port, 1 << 31 | 1 << 4);
        assert_eq!(levels(&b), [Level::Low; 2]);
        b.write(SET + port, 1 << 31);
        assert_eq!(levels(&b), [Level::Low, Level::High]);
        b.write(NOT + port, 1 << 31 | 1 << 4);
        assert_eq!(levels(&b), [Level::High, Level::Low]);
        assert_eq!(b.read(SET + port), 1 << 4);
        b.write(PIN + port, 1 << 31);
        assert_eq!(levels(&b), [Level::Low, Level::High]);
        b.write(CLR + port, 1 << 31);
        assert_eq!(levels(&b), [Level::Low; 2]);
        b.write(DIRCLR + port, 1 << 4);
        assert_eq!(levels(&b), [Level::Floating, Level::Low]);
        b.write(DIRNOT + port, 1 << 31 | 1 << 4);
        assert_eq!(levels(&b), [Level::Low, Level::Floating]);
        assert_eq!(b.read(DIR + port), 1 << 4);
        b.write(DIR + port, 1 << 31);
        assert_eq!(levels(&b), [Level::Floating, Level::Low]);
    }
}

/// Tables 345 and 346: a byte register writes from bit 0, and a word register
/// sets the bit for "any value 0x0000 0001 to 0xFFFF FFFF". Section 16.5.1:
/// "can read or write half words to sense or set the state of two pins, and
/// read or write words to sense or set the state of four pins".
#[test]
fn a_pin_has_a_byte_and_a_word_of_its_own() {
    let mut b = pins();
    b.write(DIR + 4, 0xF0);
    for pin in 4..8 {
        b.write(iocon(1, pin), DIGIMODE);
    }
    let bytes = GPIO + 0x20;
    b.0.write(bytes + 5, Size::Byte, 0xFF).unwrap();
    assert_eq!(b.read(SET + 4), 1 << 5);
    b.0.write(bytes + 5, Size::Byte, 0xFE).unwrap();
    assert_eq!(b.read(SET + 4), 0);
    b.0.write(bytes + 6, Size::Half, 0x0100).unwrap();
    assert_eq!(b.read(SET + 4), 1 << 7);
    b.write(bytes + 4, 0x0001_0001);
    assert_eq!(b.read(SET + 4), 1 << 4 | 1 << 6);
    assert_eq!(b.read(bytes + 4), 0x0001_0001);
    assert_eq!(b.0.read(bytes + 6, Size::Half).unwrap(), 1);
    assert_eq!(b.0.read(bytes + 6, Size::Byte).unwrap(), 1);

    let word = WORDS + 0x80 + 4 * 5;
    b.write(word, 0x8000_0000);
    assert_eq!((b.read(SET + 4), b.read(word)), (7 << 4, u32::MAX));
    assert_eq!(b.0.read(word + 2, Size::Half).unwrap(), 0xFFFF);
    b.0.write(word, Size::Byte, 0).unwrap();
    assert_eq!((b.read(SET + 4), b.read(word)), (5 << 4, 0));
}

/// Tables 348 and 350: a one in MASK has MPIN read as 0 and not write.
#[test]
fn mask_hides_pins_from_mpin() {
    let mut b = pins();
    for pin in 20..22 {
        b.write(iocon(0, pin), DIGIMODE);
    }
    b.write(DIR, 3 << 20);
    b.write(MASK, 1 << 20);
    b.write(MPIN, 3 << 20);
    assert_eq!(b.read(SET), 1 << 21);
    b.write(PIN, 3 << 20);
    let read = |b: &mut Bench, addr| b.read(addr) & 3 << 20;
    assert_eq!((read(&mut b, PIN), read(&mut b, MPIN)), (3 << 20, 1 << 21));
    b.write(MPIN, 0);
    assert_eq!(b.read(SET), 1 << 20);
}

/// Section 16.5: "GPIO port addresses can be read and written as bytes,
/// half-words, or words."
#[test]
fn a_part_of_a_port_register_is_of_those_pins() {
    let mut b = pins();
    b.write(DIR + 4, 0xFFFF_FFFF);
    b.0.write(DIR + 4 + 1, Size::Byte, 0x0F).unwrap();
    assert_eq!(b.read(DIR + 4), 0xFFFF_0FFF);
    b.0.write(SET + 4 + 2, Size::Half, 0x8001).unwrap();
    assert_eq!(b.read(SET + 4), 0x8001_0000);
    b.0.write(PIN + 4 + 3, Size::Byte, 0x01).unwrap();
    assert_eq!(b.read(SET + 4), 0x0101_0000);
    assert_eq!(b.0.read(SET + 4 + 3, Size::Byte).unwrap(), 0x01);
}

/// Section 16.6.1: "the Input Enable bit of the pad must be set in I/O
/// Configuration otherwise its value is 0". Table 334: INVERT.
#[test]
fn a_pin_reads_as_its_level_once_its_digital_input_is_on() {
    let mut b = pins();
    let driver = b.driver_add("PIO0_7");
    b.drive(driver, Drive::High);
    assert_eq!(b.read(PIN), 1 << 5 | 1 << 12, "those that are pulled up after reset");
    b.write(iocon(0, 7), DIGIMODE);
    assert_eq!(b.read(PIN) & 1 << 7, 1 << 7);
    assert_eq!(b.0.read(GPIO + 7, Size::Byte).unwrap(), 1);
    b.write(iocon(0, 7), DIGIMODE | INVERT);
    assert_eq!(b.read(PIN) & 1 << 7, 0);
    b.drive(driver, Drive::Low);
    assert_eq!(b.read(PIN) & 1 << 7, 1 << 7);
    b.write(iocon(0, 7), DIGIMODE);
    assert_eq!(b.read(PIN) & 1 << 7, 0);
}

/// The same section. The port's register has the pin among others.
#[test]
fn reading_a_single_pin_with_its_digital_input_off_is_a_finding() {
    for addr in [GPIO + 7, WORDS + 4 * 7] {
        let mut b = pins();
        let fault = b.0.read(addr, Size::Byte).unwrap_err().to_string();
        assert!(fault.contains("PIO0_7") && fault.contains("an input that is off"), "{fault}");
        let mut b = pins();
        b.0.sim.allow(FindingKind::InputDisabled);
        assert_eq!(b.0.read(addr, Size::Byte).unwrap(), 0);
    }
}

#[test]
fn reading_a_pin_that_floats_is_a_finding() {
    let mut b = pins();
    b.driver_add("PIO1_9");
    b.write(iocon(1, 9), DIGIMODE);
    let fault = b.0.read(PIN + 4, Size::Word).unwrap_err().to_string();
    assert!(fault.contains("PIO1_9"), "{fault}");
    // One that nothing is connected to is only when it is asked for.
    let mut b = pins();
    b.write(iocon(1, 9), DIGIMODE);
    assert_eq!(b.read(PIN + 4), 0);
    assert!(b.0.read(GPIO + 0x29, Size::Byte).is_err());
}

/// Table 334: MODE and OD. "A 1 disables the high-drive transistor" (section
/// 15.4.2.9).
#[test]
fn an_open_drain_pin_leaves_a_high_level_to_its_pull() {
    let mut b = pins();
    b.write(DIR, 1 << 8);
    b.write(SET, 1 << 8);
    assert_eq!(b.level("PIO0_8"), Level::High);
    b.write(iocon(0, 8), OD);
    assert_eq!(b.level("PIO0_8"), Level::Floating);
    b.write(iocon(0, 8), OD | PULL_UP);
    assert_eq!(b.level("PIO0_8"), Level::High);
    b.write(iocon(0, 8), OD | PULL_DOWN);
    assert_eq!(b.level("PIO0_8"), Level::Low);
    b.write(iocon(0, 8), OD | PULL_UP);
    b.write(CLR, 1 << 8);
    assert_eq!(b.level("PIO0_8"), Level::Low);
}

/// Table 335: EGP. "0: I2C mode", in which "IO is an open drain cell" and OD
/// "has no effect".
#[test]
fn the_i2c_pins_are_open_drain_in_i2c_mode() {
    for (pin, pad) in [(13, "PIO0_13"), (14, "PIO0_14")] {
        let mut b = pins();
        assert_eq!(b.read(iocon(0, pin)), 0x5000);
        b.write(DIR, 1 << pin);
        b.write(SET, 1 << pin);
        assert_eq!(b.level(pad), Level::High);
        b.write(iocon(0, pin), 0);
        assert_eq!(b.level(pad), Level::Floating);
        b.write(CLR, 1 << pin);
        assert_eq!(b.level(pad), Level::Low);
        for refused in [PULL_UP, 1 << 11, 1 << 13, 1 << 16] {
            assert!(b.refusal(iocon(0, pin), refused).contains("IOCON"), "{refused:#x}");
        }
        b.write(iocon(0, pin), EGP | PULL_UP | 1 << 11 | 1 << 13);
    }
}

/// Tables 333, 334 and 337, and section 15.4.2.1: PIO0_11 and PIO0_12 have "the
/// Serial Wire Debug function by default", without the GPIO.
#[test]
fn what_iocon_cannot_do_is_a_fault() {
    for (value, why) in [
        (2, "a function of a pin other than the GPIO and"),
        (6, "a function of a pin other than the GPIO and"),
        (3 << 4, "the repeater mode"),
        (INVERT, "INVERT of a pin whose digital input is off"),
        (1 << 11, "a reserved bit"),
    ] {
        assert!(pins().refusal(iocon(0, 8), value).contains(why), "{why}");
    }
    let mut b = pins();
    b.write(DIR, 1 << 12);
    b.write(CLR, 1 << 12);
    assert_eq!(b.level("PIO0_12"), Level::High);
    b.write(iocon(0, 12), PULL_UP | DIGIMODE);
    assert_eq!(b.level("PIO0_12"), Level::Low);
    b.write(iocon(0, 12), PULL_UP | DIGIMODE | 6);
    assert_eq!(b.level("PIO0_12"), Level::High);
    // "ASW register field exists but writing in it has no effect on the pin."
    b.write(iocon(0, 8), 1 << 10);
}

/// Table 343: PIO1_0 to PIO1_3 on the HTQFP64. Section 15.1: "Registers for
/// pins that are not available on a specific package are reserved."
#[test]
fn a_pin_that_the_package_does_not_have_is_a_fault() {
    let mut b = Bench::with(config().part("LPC55S69JBD64"));
    b.write(AHBCLKCTRLSET0, IOCON_BIT | GPIO_BITS);
    b.write(DIR + 4, 0xF);
    b.write(iocon(1, 3), DIGIMODE);
    assert!(b.refusal(DIRSET + 4, 1 << 4).contains("the package does not have"));
    assert!(b.refusal(iocon(1, 4), DIGIMODE).contains("the package does not have"));
    assert!(b.0.pad("PIO1_4").is_err());
}

/// Tables 45 and 55: bits 14 and 15 of PRESETCTRL0 and AHBCLKCTRL0 are the two
/// ports'.
#[test]
fn each_port_has_a_clock_and_a_reset() {
    let mut b = Bench::new();
    for port in 0..2 {
        assert!(b.refusal(DIR + 4 * port, 0).contains("while its clock is off (AHBCLKCTRL0)"));
        b.write(AHBCLKCTRLSET0, 1 << (14 + port));
        b.write(DIR + 4 * port, 1 << 8);
        b.write(SET + 4 * port, 1 << 8);
        b.write(MASK + 4 * port, 1);
    }
    b.write(PRESETCTRLSET0, 1 << 14);
    assert_eq!((b.level("PIO0_8"), b.level("PIO1_8")), (Level::Floating, Level::High));
    assert!(b.refusal(DIR, 0).contains("held in reset"));
    b.write(PRESETCTRLCLR0, 1 << 14);
    assert_eq!([DIR, SET, MASK].map(|addr| b.read(addr)), [0; 3]);
    assert_eq!([DIR, SET, MASK].map(|addr| b.read(addr + 4)), [1 << 8, 1 << 8, 1]);
    // The pins keep what they do without the clock.
    b.write(AHBCLKCTRLCLR0, 1 << 15);
    assert_eq!(b.level("PIO1_8"), Level::High);
}

/// Table 45: IOCON_RST. The registers go back to table 333's values.
#[test]
fn a_reset_puts_the_pins_back() {
    let configure = |b: &mut Bench| {
        b.write(iocon(0, 5), PULL_DOWN);
        b.write(DIR, 1 << 8);
        b.write(SET, 1 << 8);
        assert_eq!((b.level("PIO0_5"), b.level("PIO0_8")), (Level::Low, Level::High));
    };
    let mut b = pins();
    configure(&mut b);
    b.write(PRESETCTRLSET0, IOCON_BIT);
    b.write(PRESETCTRLCLR0, IOCON_BIT);
    assert_eq!((b.level("PIO0_5"), b.level("PIO0_8")), (Level::High, Level::High));
    configure(&mut b);
    b.0.reset(Reset::Software).unwrap();
    assert_eq!((b.level("PIO0_5"), b.level("PIO0_8")), (Level::High, Level::Floating));
    b.write(AHBCLKCTRLSET0, IOCON_BIT | GPIO_BITS);
    assert_eq!((b.read(iocon(0, 5)), b.read(DIR), b.read(SET)), (0x0120, 0, 0));
}

/// The resistance in ohms, rounded, between `pad` and the rail that it pulls or
/// drives to, by a resistor of 10 kohm to the other rail.
fn measured(b: &mut Bench, pad: &str, up: bool) -> f64 {
    let (net, rails) = (b.0.pad(pad).unwrap(), b.0.rails);
    let (to, other) = if up { (rails.vcc, rails.gnd) } else { (rails.gnd, rails.vcc) };
    let resistance = Resistance::from_ohms(10_000);
    let mut r1 = b.0.sim.component_build("R1", None).on(rails);
    r1.element_add(Element::Resistor { ends: [net, other], resistance });
    let across = |from, to| b.0.sim.voltage(from, to).unwrap().abs();
    (10_000.0 * across(to, net) / across(net, other)).round()
}

/// Data sheet table 24: Rpu and Rpd are 40, 50 and 62 kohm.
#[test]
fn a_pin_pulls_through_50_kilohm() {
    for (param, ohms) in [(Param::Minimum, 40e3), (Param::Typical, 50e3), (Param::Maximum, 62e3)] {
        for (pull, up) in [(PULL_UP, true), (PULL_DOWN, false)] {
            let mut b = Bench::with(config().params(param));
            b.write(AHBCLKCTRLSET0, IOCON_BIT);
            b.write(iocon(0, 8), pull);
            assert_eq!(measured(&mut b, "PIO0_8", up), ohms);
        }
    }
    let mut b = Bench::with(config().param("Rpu(PIO0_5)", Param::Maximum).unwrap());
    assert_eq!(measured(&mut b, "PIO0_5", true), 62e3);
}

/// Data sheet table 24: 4 mA at 0.4 V, and for a high level at 0.5 V below 2.7
/// V.
#[test]
fn a_pin_drives_4_ma() {
    for (volts, low, high) in [(1.8, 100.0, 125.0), (2.7, 100.0, 100.0), (3.6, 100.0, 100.0)] {
        for (is_high, ohms) in [(false, low), (true, high)] {
            let mut b = pins();
            b.0.volts_set(volts);
            b.write(DIR, 1 << 8);
            b.write(PIN, u32::from(is_high) << 8);
            assert_eq!(measured(&mut b, "PIO0_8", is_high), ohms, "{volts} V");
        }
    }
}

/// A write reaches the pin at the edge that ends it.
#[test]
fn a_program_toggles_a_pin() {
    let mut b = pins();
    b.write(DIR, 1 << 8);
    let mut levels = Vec::new();
    for _ in 0..4 {
        b.write(NOT, 1 << 8);
        b.wait(Time::from_us(1)).unwrap();
        levels.push(b.level("PIO0_8"));
    }
    assert_eq!(levels, [Level::High, Level::Low, Level::High, Level::Low]);
}
