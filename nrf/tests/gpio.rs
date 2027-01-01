//! GPIO, the ports P0 and P1. 4413_417 v1.11 section 6.9.

use microsim_core::peripheral::Reset;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, Element, Level};
use microsim_core::units::Resistance;
use microsim_nrf::nrf52840::{Config, Param, Standalone, device};

use crate::chip::{Bus, bench, chip, idle, level, program, skip, wait};

const P0: u32 = 0x5000_0000;
const P1: u32 = 0x5000_0300;
const OUT: u32 = 0x504;
const OUTSET: u32 = 0x508;
const OUTCLR: u32 = 0x50C;
const IN: u32 = 0x510;
const DIR: u32 = 0x514;
const DIRSET: u32 = 0x518;
const DIRCLR: u32 = 0x51C;
const LATCH: u32 = 0x520;
const DETECTMODE: u32 = 0x524;

/// PIN_CNF[n], section 6.9.2.10.
const fn cnf(n: u32) -> u32 {
    0x700 + 4 * n
}

/// Fields of PIN_CNF.
const OUTPUT: u32 = 1;
const DISCONNECT: u32 = 1 << 1;
const PULLDOWN: u32 = 1 << 2;
const PULLUP: u32 = 3 << 2;
const SENSE_HIGH: u32 = 2 << 16;
const SENSE_LOW: u32 = 3 << 16;

const fn drive(value: u32) -> u32 {
    value << 8
}

/// The registers' reset values, sections 6.9.2.1 to 6.9.2.10, and that every
/// pin floats.
#[test]
fn the_pins_are_disconnected_inputs_after_reset() {
    let mut mcu = idle();
    for port in [P0, P1] {
        let registers = [OUT, DIR, LATCH, DETECTMODE, cnf(0), cnf(15)];
        assert_eq!(registers.map(|register| mcu.get(port + register)), [0, 0, 0, 0, 2, 2]);
    }
    for pad in ["P0.00", "P0.18", "P0.31", "P1.00", "P1.15"] {
        assert_eq!(level(&mcu, pad), Level::Floating, "{pad}");
    }
}

/// Sections 6.9.2.1 to 6.9.2.7: OUTSET and OUTCLR set and clear bits of OUT and
/// read as it does, and DIRSET and DIRCLR do so with DIR, "Same physical
/// register as DIR register" for the bit in PIN_CNF.
#[test]
fn out_and_dir_drive_the_pins() {
    let mut mcu = idle();
    for (port, pads) in [(P0, ["P0.04", "P0.31"]), (P1, ["P1.04", "P1.15"])] {
        let last = if port == P0 { 31 } else { 15 };
        mcu.set(port + DIRSET, 1 << 4 | 1 << last);
        assert_eq!(pads.map(|pad| level(&mcu, pad)), [Level::Low; 2]);
        mcu.set(port + OUTSET, 1 << last);
        assert_eq!(pads.map(|pad| level(&mcu, pad)), [Level::Low, Level::High]);
        mcu.set(port + OUTCLR, 1 << last);
        mcu.set(port + OUT, 1 << 4);
        assert_eq!(pads.map(|pad| level(&mcu, pad)), [Level::High, Level::Low]);
        assert_eq!([OUT, OUTSET, OUTCLR].map(|register| mcu.get(port + register)), [1 << 4; 3]);

        assert_eq!(mcu.get(port + cnf(4)), DISCONNECT | OUTPUT);
        mcu.set(port + DIRCLR, 1 << last);
        mcu.set(port + cnf(4), DISCONNECT);
        assert_eq!(pads.map(|pad| level(&mcu, pad)), [Level::Floating; 2]);
        mcu.set(port + cnf(5), OUTPUT);
        assert_eq!([DIR, DIRSET, DIRCLR].map(|register| mcu.get(port + register)), [1 << 5; 3]);
    }
}

/// Section 6.9.2: "P1.00 to P1.15 implemented".
#[test]
fn p1_has_16_pins() {
    let mut mcu = idle();
    mcu.set(P1 + OUT, !0);
    assert_eq!(mcu.get(P1 + OUT), 0xFFFF);
    let text = mcu.try_get(P1 + cnf(16)).unwrap_err().to_string();
    assert!(text.contains("P1: "), "{text}");
}

/// Section 6.9.1: "Input buffers must be connected to get a valid input value
/// in the IN register".
#[test]
fn in_reads_the_pins_whose_input_buffer_is_connected() {
    let mut mcu = idle();
    let pin = bench(&mut mcu, "P0.13");
    mcu.sim.drive(pin, Drive::High);
    skip(&mut mcu, 2);
    assert_eq!(mcu.get(P0 + IN), 0);
    mcu.set(P0 + cnf(13), 0);
    assert_eq!(mcu.get(P0 + IN), 1 << 13);
    mcu.sim.drive(pin, Drive::Low);
    skip(&mut mcu, 2);
    assert_eq!(mcu.get(P0 + IN), 0);
    // An output reads its own pin.
    mcu.set(P0 + OUTSET, 1 << 14);
    mcu.set(P0 + cnf(14), OUTPUT);
    skip(&mut mcu, 2);
    assert_eq!(mcu.get(P0 + IN), 1 << 14);
}

/// The document gives no time. On an nRF52840-QIAA-D the load right after a
/// store to OUTSET read the old level, and one with a NOP between the new one.
#[test]
fn in_reads_the_level_a_cycle_before() {
    let mut mcu = idle();
    mcu.set(P0 + cnf(13), OUTPUT);
    skip(&mut mcu, 2);
    mcu.set(P0 + OUTSET, 1 << 13);
    for read in [0, 1 << 13] {
        assert_eq!(mcu.get(P0 + IN), read);
        skip(&mut mcu, 1);
    }
}

#[test]
fn reading_a_pin_that_floats_is_a_finding() {
    let mut mcu = idle();
    bench(&mut mcu, "P0.13");
    mcu.set(P0 + cnf(13), 0);
    skip(&mut mcu, 2);
    let text = mcu.try_get(P0 + IN).unwrap_err().to_string();
    assert!(text.contains("P0.13"), "{text}");
    let mut mcu = idle();
    bench(&mut mcu, "P0.13");
    mcu.set(P0 + cnf(13), PULLUP);
    skip(&mut mcu, 2);
    assert_eq!(mcu.get(P0 + IN), 1 << 13);
    mcu.set(P0 + cnf(13), PULLDOWN);
    skip(&mut mcu, 2);
    assert_eq!(mcu.get(P0 + IN), 0);
}

/// The resistance in ohms, rounded, between `pad` and the rail that it pulls or
/// drives to, by a resistor to the other rail.
fn measured(mcu: &mut Standalone, pad: &str, up: bool) -> f64 {
    let (net, rails) = (mcu.pad(pad).unwrap(), mcu.rails);
    let (to, other) = if up { (rails.vcc, rails.gnd) } else { (rails.gnd, rails.vcc) };
    let resistance = Resistance::from_ohms(10_000);
    let mut r1 = mcu.sim.component_build("R1", None).on(rails);
    r1.element_add(Element::Resistor { ends: [net, other], resistance });
    let across = |a, b| mcu.sim.voltage(a, b).unwrap().abs();
    (10_000.0 * across(to, net) / across(net, other)).round()
}

/// Section 6.9.3.1: RPU and RPD are 11 to 16 kΩ, 13 kΩ typical.
#[test]
fn a_pin_pulls_through_13_kilohm() {
    for (param, ohms) in [(Param::Minimum, 11e3), (Param::Typical, 13e3), (Param::Maximum, 16e3)] {
        for (pull, up) in [(PULLUP, true), (PULLDOWN, false)] {
            let config = Config::new(device()).part("nRF52840-QIAA-F").params(param);
            let mut mcu = Standalone::new(config).unwrap();
            mcu.set(P0 + cnf(4), DISCONNECT | pull);
            assert_eq!(measured(&mut mcu, "P0.04", up), ohms);
        }
    }
}

/// Section 6.9.2.10: DRIVE. "Disconnect '0'" and "disconnect '1'" leave the pin
/// to its pull. Section 6.9.3.1: IOL,SD and IOH,SD are at least 1 mA at 0.4 V,
/// and from 2.7 V on IOL,HDH and IOH,HDH 6 mA.
#[test]
fn a_pin_drives_each_level_as_strongly_as_drive_says() {
    const S: Option<f64> = Some(400.0);
    const H: Option<f64> = Some(67.0);
    let drives = [[S, S], [H, S], [S, H], [H, H], [None, S], [None, H], [S, None], [H, None]];
    for (value, drives) in (0..).zip(drives) {
        for (high, ohms) in [false, true].into_iter().zip(drives) {
            let mut mcu = idle();
            mcu.volts_set(3.0);
            mcu.set(P0 + OUT, u32::from(high) << 4);
            mcu.set(P0 + cnf(4), OUTPUT | DISCONNECT | drive(value));
            let ohms = ohms.unwrap_or(f64::INFINITY);
            if ohms.is_finite() {
                assert_eq!(measured(&mut mcu, "P0.04", high), ohms, "{value} {high}");
            } else {
                assert_eq!(level(&mcu, "P0.04"), Level::Floating, "{value} {high}");
                mcu.set(P0 + cnf(4), OUTPUT | DISCONNECT | PULLUP | drive(value));
                assert_eq!(level(&mcu, "P0.04"), Level::High, "{value} {high}");
            }
        }
    }
}

/// Section 6.9.1: "when the PIN0.DETECT signal goes high, bit 0 in the LATCH
/// register is set to 1", and "the LATCH register will not be affected by a
/// PINx.DETECT signal being set low".
#[test]
fn a_pin_that_meets_its_sense_level_is_latched() {
    for (sense, met, idle_level) in
        [(SENSE_HIGH, Drive::High, Drive::Low), (SENSE_LOW, Drive::Low, Drive::High)]
    {
        let mut mcu = idle();
        let pin = bench(&mut mcu, "P1.02");
        mcu.sim.drive(pin, idle_level);
        mcu.set(P1 + cnf(2), sense);
        wait(&mut mcu, Time::from_us(1));
        assert_eq!(mcu.get(P1 + LATCH), 0);
        mcu.sim.drive(pin, met);
        wait(&mut mcu, Time::from_us(1));
        assert_eq!(mcu.get(P1 + LATCH), 1 << 2);
        mcu.sim.drive(pin, idle_level);
        wait(&mut mcu, Time::from_us(1));
        assert_eq!(mcu.get(P1 + LATCH), 1 << 2);
        mcu.set(P1 + LATCH, !(1 << 2));
        assert_eq!(mcu.get(P1 + LATCH), 1 << 2);
        mcu.set(P1 + LATCH, 1 << 2);
        assert_eq!(mcu.get(P1 + LATCH), 0);
    }
}

/// "If the CPU performs a clear operation on a bit in the LATCH register when
/// the associated PINx.DETECT signal is high, the bit in the LATCH register
/// will not be cleared."
#[test]
fn a_pin_at_its_sense_level_stays_latched() {
    let mut mcu = idle();
    let pin = bench(&mut mcu, "P0.13");
    mcu.sim.drive(pin, Drive::High);
    // "If the SENSE condition [...] is met when the sense mechanism is enabled,
    // the DETECT signal will immediately go high."
    mcu.set(P0 + cnf(13), SENSE_HIGH);
    wait(&mut mcu, Time::from_us(1));
    mcu.set(P0 + LATCH, 1 << 13);
    assert_eq!(mcu.get(P0 + LATCH), 1 << 13);
    // Without the sense mechanism there is no DETECT signal.
    mcu.set(P0 + cnf(13), 0);
    mcu.set(P0 + LATCH, 1 << 13);
    assert_eq!(mcu.get(P0 + LATCH), 0);
}

/// A pulse between two edges of the clock, which have 15.6 ns between them.
#[test]
fn a_short_pulse_is_latched() {
    let mut mcu = idle();
    let pin = bench(&mut mcu, "P0.13");
    mcu.sim.drive(pin, Drive::Low);
    mcu.set(P0 + cnf(13), SENSE_HIGH);
    let at = mcu.now() + Time::from_us(1);
    mcu.driver_schedule(pin, Drive::High, at);
    mcu.driver_schedule(pin, Drive::Low, at + Time::from_ns(5));
    wait(&mut mcu, Time::from_us(2));
    assert_eq!(mcu.get(P0 + LATCH), 1 << 13);
}

/// "Input buffers must be connected [...] for the sense mechanism to get access
/// to the pin."
#[test]
fn a_disconnected_pin_is_not_sensed() {
    let mut mcu = idle();
    let pin = bench(&mut mcu, "P0.13");
    mcu.sim.drive(pin, Drive::Low);
    mcu.set(P0 + cnf(13), DISCONNECT | SENSE_LOW);
    wait(&mut mcu, Time::from_us(1));
    assert_eq!(mcu.get(P0 + LATCH), 0);
}

/// PULL and SENSE are fields of the same register, so that a pin is pulled up
/// as its sense mechanism starts.
#[test]
fn a_pin_can_be_pulled_and_sensed_with_one_write() {
    for (cnf13, driven) in [(PULLUP | SENSE_LOW, Drive::Low), (PULLDOWN | SENSE_HIGH, Drive::High)]
    {
        let mut mcu = idle();
        let pin = bench(&mut mcu, "P0.13");
        mcu.set(P0 + cnf(13), cnf13);
        wait(&mut mcu, Time::from_us(1));
        assert_eq!(mcu.get(P0 + LATCH), 0);
        mcu.sim.drive(pin, driven);
        wait(&mut mcu, Time::from_us(1));
        assert_eq!(mcu.get(P0 + LATCH), 1 << 13);
    }
}

#[test]
fn sensing_a_pin_that_floats_is_a_finding() {
    let mut mcu = idle();
    mcu.set(P0 + cnf(13), SENSE_LOW);
    let text = mcu.run(2).unwrap_err().to_string();
    assert!(text.contains("P0.13") && text.contains("sense"), "{text}");
}

/// Sections 6.9.2.9 and 6.9.2.10: the values that the fields have.
#[test]
fn reserved_values_are_faults() {
    for (register, value) in
        [(cnf(3), 2 << 2), (cnf(3), 1 << 16), (cnf(3), 1 << 4), (DETECTMODE, 2)]
    {
        let text = idle().try_set(P0 + register, value).unwrap_err().to_string();
        assert!(text.contains("a reserved value"), "{text}");
    }
}

/// Section 5.3.6.8: every reset but the wake-up from System OFF resets the
/// GPIO.
#[test]
fn a_reset_puts_the_pins_back() {
    for cause in [Reset::Software, Reset::External, Reset::Watchdog, Reset::PowerOn] {
        let mut mcu = idle();
        mcu.set(P0 + OUTSET, 1 << 13);
        mcu.set(P0 + cnf(13), OUTPUT);
        assert_eq!(level(&mcu, "P0.13"), Level::High);
        mcu.reset(cause).unwrap();
        assert_eq!(level(&mcu, "P0.13"), Level::Floating, "{cause:?}");
        assert_eq!([mcu.get(P0 + OUT), mcu.get(P0 + cnf(13))], [0, 2], "{cause:?}");
    }
}

/// Section 6.14.3: with NFCPINS.PROTECT set to NFC, as it is when the UICR is
/// erased (section 4.5.1.65), "The GPIO function on those pins will also be
/// disabled."
#[test]
fn the_nfc_pins_are_no_gpios_unless_the_uicr_says_so() {
    for pin in [9, 10] {
        let text = idle().try_set(P0 + cnf(pin), OUTPUT).unwrap_err().to_string();
        assert!(text.contains("which UICR.NFCPINS gives to the NFC antenna"), "{text}");
        let text = idle().try_set(P0 + DIRSET, 1 << pin).unwrap_err().to_string();
        assert!(text.contains("which UICR.NFCPINS gives to the NFC antenna"), "{text}");
        idle().set(P0 + cnf(pin), DISCONNECT);

        let mut mcu = idle();
        program(&mut mcu, 0x1000_120C, !1);
        // "The content of the NFCPINS register is reloaded at every reset."
        mcu.reset(Reset::Software).unwrap();
        mcu.run(10).unwrap();
        mcu.set(P0 + cnf(pin), OUTPUT);
    }
}

#[test]
fn a_pin_of_another_package_has_registers_but_no_pad() {
    let mut mcu = Standalone::new(Config::new(device()).part("nRF52840-QFAA-F")).unwrap();
    // Table 62 has no P0.06.
    assert!(mcu.pad("P0.06").is_err() && chip().pad("P0.06").is_ok());
    mcu.set(P0 + cnf(6), OUTPUT);
    mcu.set(P0 + OUTSET, 1 << 6);
    assert_eq!([mcu.get(P0 + OUT), mcu.get(P0 + cnf(6))], [1 << 6, OUTPUT]);
}
