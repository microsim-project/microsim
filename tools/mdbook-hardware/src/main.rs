//! A preprocessor of mdBook, which adds a page for each chip and part to
//! Microsim's book.
//!
//! `book.toml` names it, and mdBook runs it: first with `supports` and the name
//! of a renderer, to ask whether it works with that, and then with the book on
//! standard input, for the changed book on standard output.

#![expect(clippy::print_stderr, reason = "mdBook shows what goes to standard error")]

use std::error::Error;
use std::io::{stdin, stdout};
use std::path::Path;
use std::process::ExitCode;

use serde_json::Value;

fn main() -> ExitCode {
    // The pages are Markdown, which every renderer takes.
    if std::env::args().nth(1).is_some_and(|arg| arg == "supports") {
        return ExitCode::SUCCESS;
    }
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("mdbook-hardware: {error}");
            ExitCode::FAILURE
        }
    }
}

fn run() -> Result<(), Box<dyn Error>> {
    let (context, mut book): (Value, Value) = serde_json::from_reader(stdin().lock())?;
    let root = context["root"].as_str().ok_or("mdBook does not say where the book is")?;
    mdbook_hardware::pages_add(&mut book, Path::new(root))?;
    serde_json::to_writer(stdout().lock(), &book)?;
    Ok(())
}
