//! What the fuses select. Section numbers are DS40002204A's. The fuses that a
//! chip is not built with are in the tests of [`crate::xt::chip`].

use super::*;
use crate::attiny1614;

fn selected(name: &str, value: u8) -> Selected {
    let device = attiny1614::device();
    let mut bytes: Vec<u8> = device.fuses.iter().map(|fuse| fuse.shipped as u8).collect();
    let (index, field) = place(device, name).unwrap();
    bytes[index] = bytes[index] & !(field.mask() as u8) | value << field.bit;
    Selected::of(device, &bytes).unwrap()
}

/// Section 6.10.4: 20 MHz, a start-up time of 64 ms, the UPDI pin, no brown-out
/// detector and no boot section.
#[test]
fn a_shipped_chip_has_the_defaults() {
    let shipped = selected("SUT", 7);
    assert_eq!((shipped.mhz, shipped.start_up), (20, Time::from_ms(64)));
    assert_eq!((shipped.pin_0, shipped.application), (Role::Updi, 0));
    assert_eq!(shipped.detector.active, bod::Active::Disabled);
}

/// Section 6.10.4.8: BOOTEND counts blocks of 256 bytes.
#[test]
fn bootend_counts_blocks_of_256_bytes() {
    assert_eq!(selected("BOOTEND", 3).application, 3 * 128);
}

/// Section 6.10.4.2: LVL, ACTIVE and SLEEP.
#[test]
fn the_bodcfg_fuse_configures_the_detector() {
    let detector = selected("BODCFG", 0xE5).detector;
    assert_eq!((detector.level, detector.active), (7, bod::Active::Enabled));
    assert!(detector.sleep);
    assert_eq!(selected("BODCFG", 0x4C).detector.active, bod::Active::EnabledWithWait);
}

#[test]
fn a_segment_goes_where_avr_gcc_links_its_section() {
    let place = |addr| Place::of(addr, 1).unwrap();
    assert_eq!(place(0x1234), Place::Flash(0x1234));
    assert_eq!(place(0x81_0010), Place::Eeprom(0x10));
    assert_eq!(place(0x82_0005), Place::Fuses(5));
    assert_eq!(place(0x83_0000), Place::Lock(0));
    assert_eq!(place(0x84_0002), Place::Signature(2));
    assert_eq!(place(0x85_0001), Place::UserRow(1));
    assert!(Place::of(0x86_0000, 1).is_err());
}
