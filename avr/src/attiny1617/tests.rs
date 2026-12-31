//! The ATtiny1617's parts.

use super::*;

/// DS40002204A section 38.1. Table 5-1: it has PB0 to PB7 and PC0 to PC5.
#[test]
fn every_ordering_code_is_a_part() {
    for name in ["ATtiny1617-MN", "ATtiny1617-MF"] {
        let device = Box::leak(Box::new(part(name).unwrap()));
        let mcu = Standalone::new(Config::new(device)).unwrap();
        for pin in ["PA7", "PB7", "PC5"] {
            assert!(mcu.pad(pin).is_ok(), "{name} {pin}");
        }
    }
    assert!(part("ATtiny1617-SN").is_err());
}
