//! Tests of the PY32L090 as a chip. "Reference manual" is the PY32L090
//! Reference Manual (Chinese) V0.2 and "datasheet" the PY32L090 Datasheet V1.4.

use super::*;

/// Every part in the description builds into a chip.
#[test]
fn every_part_can_be_built() {
    for listed in f0::py32l090().unwrap().parts {
        let part = part(&listed.name).unwrap_or_else(|error| panic!("{error}"));
        let built = Standalone::new(Config::new(Box::leak(Box::new(part))));
        assert!(built.is_ok(), "{}: {}", listed.name, built.err().unwrap());
    }
}

/// Datasheet table 1-1: the flash and SRAM of the parts. Reference manual
/// section 3.1.1.2: flash is at 0x0800_0000 and SRAM at 0x2000_0000.
#[test]
fn a_part_has_the_memory_of_its_name() {
    let sizes = f0::py32l090().unwrap().parts.into_iter().map(|listed| {
        let part = part(&listed.name).unwrap();
        assert_eq!((part.flash.0, part.ram.0), (0x0800_0000, 0x2000_0000));
        (listed.name, part.flash.1 >> 10, part.ram.1 >> 10)
    });
    let sizes: Vec<_> = sizes.collect();
    let expected = [
        ("PY32L090C2BT7", 128, 16),
        ("PY32L090E1BY7", 128, 32),
        ("PY32L090K1BU7", 128, 32),
        ("PY32L090R2CT7", 256, 32),
    ];
    assert_eq!(sizes, expected.map(|(name, flash, ram)| (name.to_owned(), flash, ram)));
}
