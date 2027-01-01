//! The pages in the repository, and the program as mdBook runs it.

use std::collections::BTreeSet;
use std::fs;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};

use mdbook_hardware::subject::subjects;
use mdbook_hardware::{FAMILIES, page};
use serde_json::{Value, json};

fn root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

/// A chip or part that gets a page is to be taken off the list, and a new one
/// is not to be added to it.
#[test]
fn every_chip_and_part_has_a_page_or_is_listed_as_missing() {
    let mut missing = BTreeSet::new();
    let subjects = subjects();
    for &(family, folder, _) in FAMILIES {
        let pages = page::pages(&root(), folder).unwrap();
        let names: Vec<&str> = pages.iter().flat_map(page::Page::names).flatten().collect();
        let of_family = subjects.iter().filter(|subject| subject.family == family);
        let without = of_family.filter(|one| !names.iter().any(|name| one.is_called(name)));
        missing.extend(without.map(|subject| subject.name));
    }
    let list = fs::read_to_string(root().join("tools/mdbook-hardware/missing.txt")).unwrap();
    let list = list.lines().filter(|line| !line.is_empty() && !line.starts_with('#'));
    let list: BTreeSet<&str> = list.collect();
    let new: Vec<_> = missing.difference(&list).collect();
    assert!(new.is_empty(), "these need a page in the folder docs of their crate: {new:#?}");
    let done: Vec<_> = list.difference(&missing).collect();
    assert!(done.is_empty(), "take these off missing.txt: {done:#?}");
}

#[test]
fn every_family_of_the_registry_is_in_the_book() {
    for subject in subjects() {
        let has = FAMILIES.iter().any(|&(family, ..)| family == subject.family);
        assert!(has, "FAMILIES lacks that of {}", subject.name);
    }
}

#[test]
fn mdbook_watches_every_folder_with_pages() {
    let config = fs::read_to_string(root().join("book.toml")).unwrap();
    for (_, folder, _) in FAMILIES {
        let has = !page::pages(&root(), folder).unwrap().is_empty();
        let watched = config.contains(&format!("\"{folder}/docs\""));
        assert_eq!(has, watched, "{folder}/docs in extra-watch-dirs of book.toml");
    }
}

fn run(args: &[&str], input: &Value) -> std::process::Output {
    let mut program = Command::new(env!("CARGO_BIN_EXE_mdbook-hardware"));
    let program = program.args(args).stdin(Stdio::piped()).stdout(Stdio::piped());
    let mut program = program.stderr(Stdio::piped()).spawn().unwrap();
    // It does not read it if it is only asked what it supports.
    let _ = program.stdin.take().unwrap().write_all(input.to_string().as_bytes());
    program.wait_with_output().unwrap()
}

#[test]
fn the_program_supports_every_renderer() {
    let output = run(&["supports", "html"], &Value::Null);
    assert!(output.status.success());
    assert!(output.stdout.is_empty());
}

#[test]
fn the_program_writes_the_book_with_the_pages() {
    let parent = json!({ "Chapter": {
        "name": "Supported hardware", "content": "", "number": [1], "sub_items": [],
        "path": "hardware.md", "source_path": "hardware.md", "parent_names": [],
    }});
    let output = run(&[], &json!([{ "root": root() }, { "items": [parent] }]));
    assert!(output.status.success(), "{}", String::from_utf8_lossy(&output.stderr));
    let book: Value = serde_json::from_slice(&output.stdout).unwrap();
    assert_eq!(book["items"][0]["Chapter"]["sub_items"][0]["Chapter"]["name"], "Microchip AVR");

    let output = run(&[], &json!([{ "root": root() }, { "items": [] }]));
    assert!(!output.status.success());
    let error = String::from_utf8_lossy(&output.stderr);
    assert_eq!(error, "mdbook-hardware: the book has no page hardware.md\n");
}
