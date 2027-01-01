//! The documents of the parts, and what the families' files say of them.

use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};

use microsim_registry::registry::{Listing, find, parts};

/// The directories of the chip families, such as `stm32/chips/c0`, and that of
/// the W65C02S board.
fn families() -> Vec<PathBuf> {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).parent().unwrap();
    let entries = |path: &Path| {
        std::fs::read_dir(path).into_iter().flatten().map(|entry| entry.unwrap().path())
    };
    let places = entries(root).flat_map(|path| [path.join("chips"), path.join("boards")]);
    let families = places.flat_map(|path| entries(&path).collect::<Vec<_>>());
    let families: Vec<_> = families.filter(|path| path.join("family.toml").is_file()).collect();
    assert!(families.len() > 30, "only {} families in {}", families.len(), root.display());
    families
}

fn read(path: &Path) -> toml::Table {
    std::fs::read_to_string(path).unwrap().parse().unwrap()
}

/// The keys of the table `name`, if `file` has it.
fn keys(file: &toml::Table, name: &str) -> BTreeSet<String> {
    let table = file.get(name).and_then(toml::Value::as_table);
    table.into_iter().flat_map(|table| table.keys().cloned()).collect()
}

/// The loader refuses a symbol or a document that the family file lacks. This
/// is the other way around: what is left over from a chip that changed.
#[test]
fn a_family_describes_only_symbols_and_documents_that_its_chips_have() {
    for directory in families() {
        let family = read(&directory.join("family.toml"));
        let (mut symbols, mut documents) = (BTreeSet::new(), BTreeSet::new());
        for entry in std::fs::read_dir(&directory).unwrap() {
            let chip = read(&entry.unwrap().path());
            symbols.extend(keys(&chip, "parameter"));
            let named = chip.get("documents").and_then(toml::Value::as_array);
            documents.extend(named.into_iter().flatten().map(|id| id.as_str().unwrap().to_owned()));
        }
        assert_eq!(keys(&family, "symbols"), symbols, "{}", directory.display());
        assert_eq!(keys(&family, "document"), documents, "{}", directory.display());
    }
}

/// A chip and a part around it both give their datasheet first.
#[test]
fn a_part_has_its_documents() {
    let first = |name: &str| &find(name).unwrap().documents()[0].id;
    assert_eq!(first("ATmega328P-PU"), "DS40002061");
    assert_eq!(first("SN74HC595N"), "SCLS041");
    assert!(parts().iter().all(|part| !part.documents().is_empty()));
}

/// Each document is in the `datasheets` repository, in the revision and from
/// the address that the part gives.
#[test]
#[ignore = "needs DATASHEETS_INDEX to name index.toml of the datasheets repository"]
fn the_documents_of_the_parts_are_in_the_datasheets_repository() {
    let index = std::env::var_os("DATASHEETS_INDEX")
        .expect("DATASHEETS_INDEX names index.toml of the datasheets repository");
    let index = read(Path::new(&index));
    let mut entries: BTreeMap<&str, Vec<(&str, &str)>> = BTreeMap::new();
    for entry in index["document"].as_array().unwrap() {
        let text = |key: &str| entry.get(key).and_then(toml::Value::as_str).unwrap_or_default();
        let revision = Some(text("revision")).filter(|revision| !revision.is_empty());
        let revision = revision.unwrap_or_else(|| text("date"));
        entries.entry(text("id")).or_default().push((revision, text("source")));
    }
    let mut wrong = BTreeSet::new();
    for document in parts().iter().flat_map(Listing::documents) {
        let known = entries.get(&*document.id).map_or(&[][..], |entries| entries);
        if !known.contains(&(&*document.revision, &*document.url)) {
            wrong.insert(format!("{} {}: {}", document.id, document.revision, document.url));
        }
    }
    assert!(wrong.is_empty(), "not in the index:\n{}", Vec::from_iter(wrong).join("\n"));
}
