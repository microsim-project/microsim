//! The ATtiny814's parts.

use super::*;

/// DS40002288A section 38.1. Table 5-1: it has PB0 to PB3 and no port C.
#[test]
fn every_ordering_code_is_a_part() {
    for name in ["ATtiny814-SSN", "ATtiny814-SSF"] {
        let device = Box::leak(Box::new(part(name).unwrap()));
        let mcu = Standalone::new(Config::new(device)).unwrap();
        for pin in ["PA7", "PB3"] {
            assert!(mcu.pad(pin).is_ok(), "{name} {pin}");
        }
        for pin in ["PB4", "PC0"] {
            assert!(mcu.pad(pin).is_err(), "{name} {pin}");
        }
    }
    assert!(part("ATtiny814-MN").is_err());
}
