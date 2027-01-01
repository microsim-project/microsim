//! The ATDFs that come with the crate, Microchip's descriptions of the
//! ATmega328P, 168P, 32U4, 2560 and 16U2 and of the ATtiny4, 5, 9, 10, 13A,
//! 2313A, 4313, 24A, 44A, 84A, 25, 45, 85, 261A, 461A, 861A, 861, 48, 88, 441,
//! 841, 828, 417, 814, 816, 817, 1614, 1616, 1617, 3216, 3217, 1624, 1626,
//! 1627, 1634, 87, 167 and 43U.
//! They are the witnesses that `tests/atmega48_description.rs`,
//! `tests/atmega16u4_description.rs`, `tests/atmega640_description.rs`,
//! `tests/atmega8u2_description.rs`, `tests/attiny13a_description.rs`,
//! `tests/attiny2313a_description.rs`, `tests/attiny24a_description.rs`,
//! `tests/attiny25_description.rs`, `tests/attiny261a_description.rs`,
//! `tests/attiny441_description.rs`, `tests/attiny48_description.rs`,
//! `tests/attiny828_description.rs`, `tests/attiny1614_description.rs`,
//! `tests/attiny1624_description.rs`,
//! `tests/attiny1634_description.rs`, `tests/attiny4_description.rs`,
//! `tests/attiny87_description.rs` and `tests/attiny43u_description.rs` check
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
        ("atdf/ATtiny4.atdf", "ATtiny_DFP/atdf/ATtiny4.atdf"),
        ("atdf/ATtiny5.atdf", "ATtiny_DFP/atdf/ATtiny5.atdf"),
        ("atdf/ATtiny9.atdf", "ATtiny_DFP/atdf/ATtiny9.atdf"),
        ("atdf/ATtiny10.atdf", "ATtiny_DFP/atdf/ATtiny10.atdf"),
        ("atdf/ATtiny102.atdf", "ATtiny_DFP/atdf/ATtiny102.atdf"),
        ("atdf/ATtiny104.atdf", "ATtiny_DFP/atdf/ATtiny104.atdf"),
        ("atdf/ATtiny20.atdf", "ATtiny_DFP/atdf/ATtiny20.atdf"),
        ("atdf/ATtiny40.atdf", "ATtiny_DFP/atdf/ATtiny40.atdf"),
        ("atdf/ATtiny13A.atdf", "ATtiny_DFP/atdf/ATtiny13A.atdf"),
        ("atdf/ATtiny2313A.atdf", "ATtiny_DFP/atdf/ATtiny2313A.atdf"),
        ("atdf/ATtiny4313.atdf", "ATtiny_DFP/atdf/ATtiny4313.atdf"),
        ("atdf/ATtiny24A.atdf", "ATtiny_DFP/atdf/ATtiny24A.atdf"),
        ("atdf/ATtiny44A.atdf", "ATtiny_DFP/atdf/ATtiny44A.atdf"),
        ("atdf/ATtiny84A.atdf", "ATtiny_DFP/atdf/ATtiny84A.atdf"),
        ("atdf/ATtiny25.atdf", "ATtiny_DFP/atdf/ATtiny25.atdf"),
        ("atdf/ATtiny45.atdf", "ATtiny_DFP/atdf/ATtiny45.atdf"),
        ("atdf/ATtiny85.atdf", "ATtiny_DFP/atdf/ATtiny85.atdf"),
        ("atdf/ATtiny261A.atdf", "ATtiny_DFP/atdf/ATtiny261A.atdf"),
        ("atdf/ATtiny461A.atdf", "ATtiny_DFP/atdf/ATtiny461A.atdf"),
        ("atdf/ATtiny861A.atdf", "ATtiny_DFP/atdf/ATtiny861A.atdf"),
        ("atdf/ATtiny861.atdf", "ATtiny_DFP/atdf/ATtiny861.atdf"),
        ("atdf/ATtiny48.atdf", "ATtiny_DFP/atdf/ATtiny48.atdf"),
        ("atdf/ATtiny88.atdf", "ATtiny_DFP/atdf/ATtiny88.atdf"),
        ("atdf/ATtiny441.atdf", "ATtiny_DFP/atdf/ATtiny441.atdf"),
        ("atdf/ATtiny841.atdf", "ATtiny_DFP/atdf/ATtiny841.atdf"),
        ("atdf/ATtiny828.atdf", "ATtiny_DFP/atdf/ATtiny828.atdf"),
        ("atdf/ATtiny202.atdf", "ATtiny_DFP/atdf/ATtiny202.atdf"),
        ("atdf/ATtiny204.atdf", "ATtiny_DFP/atdf/ATtiny204.atdf"),
        ("atdf/ATtiny402.atdf", "ATtiny_DFP/atdf/ATtiny402.atdf"),
        ("atdf/ATtiny404.atdf", "ATtiny_DFP/atdf/ATtiny404.atdf"),
        ("atdf/ATtiny406.atdf", "ATtiny_DFP/atdf/ATtiny406.atdf"),
        ("atdf/ATtiny804.atdf", "ATtiny_DFP/atdf/ATtiny804.atdf"),
        ("atdf/ATtiny806.atdf", "ATtiny_DFP/atdf/ATtiny806.atdf"),
        ("atdf/ATtiny807.atdf", "ATtiny_DFP/atdf/ATtiny807.atdf"),
        ("atdf/ATtiny1604.atdf", "ATtiny_DFP/atdf/ATtiny1604.atdf"),
        ("atdf/ATtiny1606.atdf", "ATtiny_DFP/atdf/ATtiny1606.atdf"),
        ("atdf/ATtiny1607.atdf", "ATtiny_DFP/atdf/ATtiny1607.atdf"),
        ("atdf/ATtiny212.atdf", "ATtiny_DFP/atdf/ATtiny212.atdf"),
        ("atdf/ATtiny214.atdf", "ATtiny_DFP/atdf/ATtiny214.atdf"),
        ("atdf/ATtiny412.atdf", "ATtiny_DFP/atdf/ATtiny412.atdf"),
        ("atdf/ATtiny414.atdf", "ATtiny_DFP/atdf/ATtiny414.atdf"),
        ("atdf/ATtiny416.atdf", "ATtiny_DFP/atdf/ATtiny416.atdf"),
        ("atdf/ATtiny417.atdf", "ATtiny_DFP/atdf/ATtiny417.atdf"),
        ("atdf/ATtiny814.atdf", "ATtiny_DFP/atdf/ATtiny814.atdf"),
        ("atdf/ATtiny816.atdf", "ATtiny_DFP/atdf/ATtiny816.atdf"),
        ("atdf/ATtiny817.atdf", "ATtiny_DFP/atdf/ATtiny817.atdf"),
        ("atdf/ATtiny1614.atdf", "ATtiny_DFP/atdf/ATtiny1614.atdf"),
        ("atdf/ATtiny1616.atdf", "ATtiny_DFP/atdf/ATtiny1616.atdf"),
        ("atdf/ATtiny1617.atdf", "ATtiny_DFP/atdf/ATtiny1617.atdf"),
        ("atdf/ATtiny3216.atdf", "ATtiny_DFP/atdf/ATtiny3216.atdf"),
        ("atdf/ATtiny3217.atdf", "ATtiny_DFP/atdf/ATtiny3217.atdf"),
        ("atdf/ATtiny1624.atdf", "ATtiny_DFP/atdf/ATtiny1624.atdf"),
        ("atdf/ATtiny1626.atdf", "ATtiny_DFP/atdf/ATtiny1626.atdf"),
        ("atdf/ATtiny1627.atdf", "ATtiny_DFP/atdf/ATtiny1627.atdf"),
        ("atdf/ATtiny1634.atdf", "ATtiny_DFP/atdf/ATtiny1634.atdf"),
        ("atdf/ATtiny87.atdf", "ATtiny_DFP/atdf/ATtiny87.atdf"),
        ("atdf/ATtiny167.atdf", "ATtiny_DFP/atdf/ATtiny167.atdf"),
        ("atdf/ATtiny43U.atdf", "ATtiny_DFP/atdf/ATtiny43U.atdf"),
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
