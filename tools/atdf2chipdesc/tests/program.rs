//! The program, run as a user runs it.

use std::path::Path;
use std::process::Command;

fn run(directory: &Path) -> std::process::Output {
    let atdf = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../avr/atdf/ATmega328P.atdf");
    Command::new(env!("CARGO_BIN_EXE_atdf2chipdesc"))
        .arg(&atdf)
        .arg("Microchip's ATmega328P.atdf")
        .arg(directory)
        .output()
        .unwrap()
}

#[test]
fn a_draft_never_overwrites_a_file() {
    let directory = Path::new(env!("CARGO_TARGET_TMPDIR")).join("atdf2chipdesc-never-overwrites");
    let _ = std::fs::remove_dir_all(&directory);

    let first = run(&directory);
    assert!(first.status.success(), "{}", String::from_utf8_lossy(&first.stderr));
    let chip = directory.join("atmega328p.toml");
    std::fs::write(&chip, "# checked by hand\n").unwrap();

    let second = run(&directory);
    assert!(!second.status.success());
    assert!(String::from_utf8_lossy(&second.stderr).contains("does not overwrite"));
    assert_eq!(std::fs::read_to_string(&chip).unwrap(), "# checked by hand\n");
}

#[test]
fn the_notes_go_to_standard_error() {
    let directory = Path::new(env!("CARGO_TARGET_TMPDIR")).join("atdf2chipdesc-notes");
    let _ = std::fs::remove_dir_all(&directory);
    let output = run(&directory);
    assert!(String::from_utf8_lossy(&output.stderr).contains("interrupt EE_READY"));
    assert!(output.stdout.is_empty());
}
