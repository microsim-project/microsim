//! The terminal binary, run as a user would run it.

use std::process::Command;

fn microsim_life(args: &[&str]) -> std::process::Output {
    Command::new(env!("CARGO_BIN_EXE_microsim-life")).args(args).output().unwrap()
}

/// A short run draws every generation, each checked against the reference,
/// and ends well.
#[test]
fn a_short_run_draws_each_generation() {
    let output =
        microsim_life(&["--size", "8", "--seed", "2", "--generations", "3", "--delay", "0"]);
    let stdout = String::from_utf8(output.stdout).unwrap();
    assert!(output.status.success(), "{}", String::from_utf8_lossy(&output.stderr));
    for generation in 0..=3 {
        assert!(stdout.contains(&format!("generation {generation},")), "{stdout}");
    }
    assert!(!stdout.contains("generation 4,"));
    assert!(stdout.contains("┌────────┐"), "an 8-wide frame");
}

#[test]
fn a_bad_option_fails_with_the_usage() {
    let output = microsim_life(&["--size", "0"]);
    let stderr = String::from_utf8(output.stderr).unwrap();
    assert!(!output.status.success());
    assert!(stderr.starts_with("--size must be 1 to 255, not 0"), "{stderr}");
    assert!(stderr.contains("Usage: microsim-life"), "{stderr}");
}
