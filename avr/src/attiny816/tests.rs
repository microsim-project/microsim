//! The ATtiny816's parts.

use super::*;

/// DS40002288A section 38.1. Table 5-1: it has PB0 to PB5 and PC0 to PC3.
#[test]
fn every_ordering_code_is_a_part() {
    for name in ["ATtiny816-MN", "ATtiny816-MF", "ATtiny816-SN", "ATtiny816-SF"] {
        let device = Box::leak(Box::new(part(name).unwrap()));
        let mcu = Standalone::new(Config::new(device)).unwrap();
        for pin in ["PA7", "PB5", "PC3"] {
            assert!(mcu.pad(pin).is_ok(), "{name} {pin}");
        }
        for pin in ["PB6", "PC4"] {
            assert!(mcu.pad(pin).is_err(), "{name} {pin}");
        }
    }
    assert!(part("ATtiny816-SSN").is_err());
}
