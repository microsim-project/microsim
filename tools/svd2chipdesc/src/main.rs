//! Draft Microsim chip descriptions from a vendor's SVD.
//!
//! ```sh
//! svd2chipdesc SVD SOURCE DIRECTORY
//! ```
//!
//! Reads the SVD, and writes the family, kind and chip files into the
//! directory. SOURCE names the SVD in the files' comments, such as "ST's
//! STM32C031.svd, pack 1.2.0". An existing file is never overwritten, so that
//! a draft cannot replace checked work. What the reader of the draft should
//! know goes to standard error.

use std::path::Path;
use std::process::ExitCode;

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let [svd, source, directory] = &args[..] else {
        eprintln!("usage: svd2chipdesc SVD SOURCE DIRECTORY");
        return ExitCode::FAILURE;
    };
    match run(Path::new(svd), source, Path::new(directory)) {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("svd2chipdesc: {error}");
            ExitCode::FAILURE
        }
    }
}

fn run(svd: &Path, source: &str, directory: &Path) -> Result<(), Box<dyn std::error::Error>> {
    let xml = std::fs::read_to_string(svd).map_err(|e| format!("{}: {e}", svd.display()))?;
    let device = microsim_svd::parse(&xml).map_err(|e| format!("{}: {e}", svd.display()))?;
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
