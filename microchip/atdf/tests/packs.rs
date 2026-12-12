//! Every ATDF in the device family packs of the `resources` submodule can
//! be read.

use std::fs;
use std::path::{Path, PathBuf};

/// The `atdf` directories of the Microchip packs. Panics, saying how to
/// fetch them, if the submodule is missing: a test that skips would pass
/// without checking anything.
fn atdf_directories() -> Vec<PathBuf> {
    let microchip = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../resources/microchip");
    let packs = fs::read_dir(&microchip).ok().map(|entries| {
        entries.filter_map(|entry| Some(entry.ok()?.path().join("atdf"))).filter(|dir| dir.is_dir())
    });
    let directories: Vec<_> = packs.into_iter().flatten().collect();
    assert!(
        !directories.is_empty(),
        "no device family packs in {}: fetch them with `git submodule update --init resources`",
        microchip.display()
    );
    directories
}

#[test]
fn every_atdf_in_the_packs_can_be_read() {
    let mut read = 0;
    let mut failures = Vec::new();
    for directory in atdf_directories() {
        for entry in fs::read_dir(&directory).unwrap() {
            let path = entry.unwrap().path();
            if path.extension().is_none_or(|extension| extension != "atdf") {
                continue;
            }
            let xml = fs::read_to_string(&path).unwrap();
            match microsim_atdf::parse(&xml) {
                Ok(device) => {
                    let stem = path.file_stem().unwrap().to_str().unwrap();
                    if device.name != stem {
                        failures.push(format!("{}: describes {}", path.display(), device.name));
                    }
                    read += 1;
                }
                Err(error) => failures.push(format!("{}: {error}", path.display())),
            }
        }
    }
    assert!(
        failures.is_empty(),
        "{} files could not be read:\n{}",
        failures.len(),
        failures.join("\n")
    );
    // 135 in ATmega_DFP 3.6.299 and 78 in ATtiny_DFP 3.4.278.
    assert_eq!(read, 213);
}
