//! The program, run as a user runs it.

use std::path::Path;
use std::process::Command;

fn run(directory: &Path) -> std::process::Output {
    let svd =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../../resources/stm/stm32c0/svd/STM32C031.svd");
    assert!(svd.exists(), "Fetch the SVD with `git submodule update --init resources`");
    Command::new(env!("CARGO_BIN_EXE_svd2chipdesc"))
        .arg(&svd)
        .arg("ST's STM32C031.svd")
        .arg(directory)
        .output()
        .unwrap()
}

#[test]
fn a_draft_never_overwrites_a_file() {
    let directory = Path::new(env!("CARGO_TARGET_TMPDIR")).join("svd2chipdesc-never-overwrites");
    let _ = std::fs::remove_dir_all(&directory);

    let first = run(&directory);
    assert!(first.status.success(), "{}", String::from_utf8_lossy(&first.stderr));
    let chip = directory.join("stm32c031.toml");
    std::fs::write(&chip, "# checked by hand\n").unwrap();

    let second = run(&directory);
    assert!(!second.status.success());
    assert!(String::from_utf8_lossy(&second.stderr).contains("does not overwrite"));
    assert_eq!(std::fs::read_to_string(&chip).unwrap(), "# checked by hand\n");
}

#[test]
fn the_notes_go_to_standard_error() {
    let directory = Path::new(env!("CARGO_TARGET_TMPDIR")).join("svd2chipdesc-notes");
    let _ = std::fs::remove_dir_all(&directory);
    let output = run(&directory);
    assert!(String::from_utf8_lossy(&output.stderr).contains("group TIM"));
    assert!(output.stdout.is_empty());
}
