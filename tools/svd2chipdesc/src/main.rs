//! Draft Microsim chip descriptions from a vendor's SVD.
//!
//! ```sh
//! svd2chipdesc [--reset-mask MASK] SVD SOURCE DIRECTORY
//! ```
//!
//! Reads the SVD, and writes the family, kind and chip files into the
//! directory. SOURCE names the SVD in the files' comments, such as "ST's
//! STM32C031.svd, pack 1.2.0". An existing file is never overwritten, so that
//! a draft cannot replace checked work. What the reader of the draft should
//! know goes to standard error.
//!
//! `--reset-mask` gives the reset mask of the registers for which the SVD
//! has none at any level, as in Raspberry Pi's files. Without it such a
//! file is refused, as the specification asks for the mask.

#![expect(
    clippy::print_stderr,
    reason = "what the reader of the draft should know goes to standard error"
)]

use std::path::Path;
use std::process::ExitCode;

use microsim_svd::Defaults;

fn main() -> ExitCode {
    let mut args: Vec<String> = std::env::args().skip(1).collect();
    let usage = || {
        eprintln!("usage: svd2chipdesc [--reset-mask MASK] SVD SOURCE DIRECTORY");
        ExitCode::FAILURE
    };
    let mut defaults = Defaults::default();
    if args.first().is_some_and(|arg| arg == "--reset-mask") {
        let mask = args.get(1).and_then(|mask| mask.strip_prefix("0x"));
        let Some(mask) = mask.and_then(|mask| u32::from_str_radix(mask, 16).ok()) else {
            return usage();
        };
        defaults.reset_mask = Some(mask);
        args.drain(..2);
    }
    let [svd, source, directory] = &args[..] else {
        return usage();
    };
    match run(Path::new(svd), defaults, source, Path::new(directory)) {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("svd2chipdesc: {error}");
            ExitCode::FAILURE
        }
    }
}

fn run(
    svd: &Path,
    defaults: Defaults,
    source: &str,
    directory: &Path,
) -> Result<(), Box<dyn std::error::Error>> {
    let xml = std::fs::read_to_string(svd).map_err(|e| format!("{}: {e}", svd.display()))?;
    let device =
        microsim_svd::parse_with(&xml, defaults).map_err(|e| format!("{}: {e}", svd.display()))?;
    let draft = svd2chipdesc::draft(&device, source)?;
    for (name, _) in &draft.files {
        let path = directory.join(name);
        if path.exists() {
            return Err(format!("{} exists, and a draft does not overwrite", path.display()).into());
        }
    }
    std::fs::create_dir_all(directory)?;
    for (name, text) in &draft.files {
        std::fs::write(directory.join(name), text)?;
    }
    for note in &draft.notes {
        eprintln!("{note}");
    }
    Ok(())
}
