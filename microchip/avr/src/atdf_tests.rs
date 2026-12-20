//! The ATDFs that come with the crate, Microchip's descriptions of the
//! ATmega328P, 168P, 32U4, 2560 and 16U2. They are the witnesses that
//! `tests/atmega48_description.rs`, `tests/atmega16u4_description.rs`,
//! `tests/atmega640_description.rs` and `tests/atmega8u2_description.rs`
//! check our descriptions against.

use std::path::Path;

/// The ATDFs that come with the crate are the pack's, unchanged. Panics,
/// saying how to fetch the pack, if the submodule is missing: a test that
/// skips would pass without checking anything.
#[test]
fn the_copies_are_the_packs() {
    let crate_dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    let pack = crate_dir.join("../../resources/microchip/ATmega_DFP");
    for (copy, original) in [
        ("atdf/ATmega328P.atdf", "atdf/ATmega328P.atdf"),
        ("atdf/ATmega168P.atdf", "atdf/ATmega168P.atdf"),
        ("atdf/ATmega32U4.atdf", "atdf/ATmega32U4.atdf"),
        ("atdf/ATmega2560.atdf", "atdf/ATmega2560.atdf"),
        ("atdf/ATmega16U2.atdf", "atdf/ATmega16U2.atdf"),
        ("atdf/LICENSE.txt", "LICENSE.txt"),
    ] {
        let original = pack.join(original);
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
