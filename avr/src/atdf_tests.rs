//! The ATDFs that come with the crate, Microchip's descriptions of the
//! ATmega328P, 168P, 32U4, 2560 and 16U2 and of the ATtiny24A, 44A and 84A.
//! They are the witnesses that `tests/atmega48_description.rs`,
//! `tests/atmega16u4_description.rs`, `tests/atmega640_description.rs`,
//! `tests/atmega8u2_description.rs` and `tests/attiny24a_description.rs` check
//! our descriptions against.

use std::path::Path;

/// The ATDFs that come with the crate are the packs', unchanged. Panics,
/// saying how to fetch the packs, if the submodule is missing: a test that
/// skips would pass without checking anything.
#[test]
fn the_copies_are_the_packs() {
    let crate_dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    let packs = crate_dir.join("../resources/microchip");
    for (copy, original) in [
        ("atdf/ATmega328P.atdf", "ATmega_DFP/atdf/ATmega328P.atdf"),
        ("atdf/ATmega168P.atdf", "ATmega_DFP/atdf/ATmega168P.atdf"),
        ("atdf/ATmega32U4.atdf", "ATmega_DFP/atdf/ATmega32U4.atdf"),
        ("atdf/ATmega2560.atdf", "ATmega_DFP/atdf/ATmega2560.atdf"),
        ("atdf/ATmega16U2.atdf", "ATmega_DFP/atdf/ATmega16U2.atdf"),
        ("atdf/ATtiny24A.atdf", "ATtiny_DFP/atdf/ATtiny24A.atdf"),
        ("atdf/ATtiny44A.atdf", "ATtiny_DFP/atdf/ATtiny44A.atdf"),
        ("atdf/ATtiny84A.atdf", "ATtiny_DFP/atdf/ATtiny84A.atdf"),
        ("atdf/LICENSE.txt", "ATmega_DFP/LICENSE.txt"),
        ("atdf/LICENSE.txt", "ATtiny_DFP/LICENSE.txt"),
    ] {
        let original = packs.join(original);
        let theirs = std::fs::read(&original).unwrap_or_else(|error| {
            panic!(
                "cannot read {}: {error}. Fetch it with `git submodule update --init resources`",
                original.display()
            )
        });
        let ours = std::fs::read(crate_dir.join(copy)).unwrap();
        assert!(ours == theirs, "{copy} differs from {}", original.display());
    }
}
