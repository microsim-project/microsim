//! The ATDFs that come with the crate, in `atdf`, Microchip's descriptions of
//! its chips.
//!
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
    let is_same = |copy: &Path, original: &str| {
        let original = packs.join(original);
        let theirs = std::fs::read(&original).unwrap_or_else(|error| {
            panic!(
                "cannot read {}: {error}. Fetch it with `git submodule update --init resources`",
                original.display()
            )
        });
        let ours = std::fs::read(copy).unwrap();
        assert!(ours == theirs, "{} differs from {}", copy.display(), original.display());
    };
    let copies = crate_dir.join("atdf");
    let mut count = 0;
    for entry in std::fs::read_dir(&copies).unwrap() {
        let copy = entry.unwrap().path();
        if copy.extension().is_none_or(|extension| extension != "atdf") {
            continue;
        }
        let name = copy.file_name().unwrap().to_str().unwrap();
        let pack = if name.starts_with("ATmega") { "ATmega_DFP" } else { "ATtiny_DFP" };
        is_same(&copy, &format!("{pack}/atdf/{name}"));
        count += 1;
    }
    assert!(count > 0);
    for pack in ["ATmega_DFP", "ATtiny_DFP"] {
        is_same(&copies.join("LICENSE.txt"), &format!("{pack}/LICENSE.txt"));
    }
}
