//! The ATtiny1616's parts.

use super::*;

/// DS40002204A section 38.1. Table 5-1: it has PB0 to PB5 and PC0 to PC3.
#[test]
fn every_ordering_code_is_a_part() {
    for name in ["ATtiny1616-MN", "ATtiny1616-MF", "ATtiny1616-SN", "ATtiny1616-SF"] {
        let device = Box::leak(Box::new(part(name).unwrap()));
        let mcu = Standalone::new(Config::new(device)).unwrap();
        for pin in ["PA7", "PB5", "PC3"] {
            assert!(mcu.pad(pin).is_ok(), "{name} {pin}");
        }
        for pin in ["PB6", "PC4", "PC5"] {
            assert!(mcu.pad(pin).is_err(), "{name} {pin}");
        }
    }
    assert!(part("ATtiny1616-SSN").is_err());
}
