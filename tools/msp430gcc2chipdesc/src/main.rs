//! Draft Microsim chip descriptions of MSP430s from TI's msp430-gcc support
//! files.
//!
//! ```sh
//! msp430gcc2chipdesc FAMILY SUPPORT CHIP SOURCE DIRECTORY
//! ```
//!
//! FAMILY is a family's directory of descriptions, such as
//! `msp430/chips/x2xx`, with its family file, its kind files and the chip
//! file of one described chip, the reference. SUPPORT is the `include`
//! directory of TI's support files, with those of CHIP, such as `msp430g2453`,
//! and of the reference. Writes the chip's draft into DIRECTORY. SOURCE names
//! the support files in the files' comments, such as "TI's
//! msp430-gcc-support-files 1.207". An existing file is never overwritten, so
//! that a draft cannot replace checked work. What the reader of the draft
//! should know goes to standard error.

#![expect(
    clippy::print_stderr,
    reason = "what the reader of the draft should know goes to standard error"
)]

use std::path::Path;
use std::process::ExitCode;

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let [family, support, chip, source, directory] = &args[..] else {
        eprintln!("usage: msp430gcc2chipdesc FAMILY SUPPORT CHIP SOURCE DIRECTORY");
        return ExitCode::FAILURE;
    };
    match run(Path::new(family), Path::new(support), chip, source, Path::new(directory)) {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("msp430gcc2chipdesc: {error}");
            ExitCode::FAILURE
        }
    }
}

fn run(
    family: &Path,
    support: &Path,
    chip: &str,
    source: &str,
    directory: &Path,
) -> Result<(), Box<dyn std::error::Error>> {
    let files = msp430gcc2chipdesc::read(family)?;
    let theirs = microsim_msp430_gcc::load(support, &files.reference_name)?;
    let target = microsim_msp430_gcc::load(support, chip)?;
    let draft =
        msp430gcc2chipdesc::draft(&files.family(), &theirs, &target, &chip.to_uppercase(), source)?;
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
