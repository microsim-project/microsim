//! What the fuses select. Section numbers are DS40002204A's. The fuses that a
//! chip is not built with are in the tests of [`crate::xt::chip`].

use super::*;
use crate::attiny1614;

fn selected(name: &str, value: u8) -> Selected<'static> {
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

/// Section 6.10.4.8 and table 9-1: BOOTEND and APPEND count blocks of 256
/// bytes. With both at 0, all of flash is the boot section. With APPEND at 0,
/// there is no section for data.
#[test]
fn the_fuses_divide_flash_into_sections() {
    let sections = |bootend, append| {
        let mut bytes: Vec<u8> =
            attiny1614::device().fuses.iter().map(|fuse| fuse.shipped as u8).collect();
        for (name, value) in [("BOOTEND", bootend), ("APPEND", append)] {
            bytes[place(attiny1614::device(), name).unwrap().0] = value;
        }
        Selected::of(attiny1614::device(), &bytes).map(|selected| selected.sections)
    };
    assert_eq!(sections(0, 0), Ok(Sections { boot: 0x4000, code: 0x4000 }));
    assert_eq!(sections(4, 0), Ok(Sections { boot: 0x400, code: 0x4000 }));
    assert_eq!(sections(4, 8), Ok(Sections { boot: 0x400, code: 0x800 }));
    assert_eq!(sections(4, 4), Ok(Sections { boot: 0x400, code: 0x400 }));
    assert_eq!(selected("BOOTEND", 3).application, 3 * 128);
    for (bootend, append) in [(0, 4), (4, 3), (0x41, 0), (4, 0x41)] {
        assert!(sections(bootend, append).is_err(), "{bootend}, {append}");
    }
}

/// DS40002288A table 9-1: with BOOTEND at 0 APPEND does nothing, and with
/// APPEND no greater than BOOTEND there is no section for the application's
/// code. Note 2: what ends past the 8 KB is ignored, and the default of 0 used.
#[test]
fn the_smaller_chips_take_any_setting_of_the_sections() {
    let sections = |bootend, append| sections(0x2000, bootend, append).unwrap();
    assert_eq!(sections(0, 0), Sections { boot: 0x2000, code: 0x2000 });
    assert_eq!(sections(0, 4), Sections { boot: 0x2000, code: 0x2000 });
    assert_eq!(sections(4, 0), Sections { boot: 0x400, code: 0x2000 });
    assert_eq!(sections(4, 8), Sections { boot: 0x400, code: 0x800 });
    assert_eq!(sections(4, 3), Sections { boot: 0x400, code: 0x400 });
    assert_eq!(sections(4, 0x21), Sections { boot: 0x400, code: 0x2000 });
    assert_eq!(sections(0x21, 4), Sections { boot: 0x2000, code: 0x2000 });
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
