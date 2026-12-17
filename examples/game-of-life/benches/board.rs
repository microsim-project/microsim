//! How long a board takes to build and to step, by size.
//!
//! ```text
//! cargo bench -p microsim-life --bench board    # 8, 16, 32 and 64
//! cargo bench -p microsim-life --bench board -- 8 16 --generations 20
//! ```
//!
//! Every generation is checked against the Rust reference, so a fast but
//! wrong simulator does not get a good number. Peak memory is the whole
//! process's so far, read from `/proc/self/status`, so it only means
//! something for the largest board run up to that line. Sizes are run in
//! increasing order for that reason.

#![expect(
    clippy::disallowed_methods,
    clippy::print_stdout,
    clippy::print_stderr,
    reason = "a benchmark measures wall time and prints what it measured"
)]

use std::process::ExitCode;
use std::time::{Duration, Instant};

use microsim_life::{Board, Error, Grid};

const USAGE: &str = "\
Usage: cargo bench -p microsim-life --bench board -- [SIZE...] [--generations N]

Builds a square board of each SIZE (default 8 16 32 64), pulses INIT once,
then times N generations (default 10).
";

/// What one board did.
struct Run {
    build: Duration,
    seed: Duration,
    steps: Duration,
    cycles: u64,
}

fn run(size: u8, generations: u32) -> Result<Run, Error> {
    let start = Instant::now();
    let mut board = Board::new(size, size)?;
    let build = start.elapsed();

    let start = Instant::now();
    board.init()?;
    let seed = start.elapsed();

    let mut expected = Grid::seeded(size, size, 1);
    assert_eq!(board.grid()?, expected, "the seed disagrees with the reference");
    let cycles = board.cycles();
    let start = Instant::now();
    for generation in 1..=generations {
        board.step()?;
        expected = expected.step();
        assert_eq!(board.grid()?, expected, "generation {generation} disagrees with the reference");
    }
    Ok(Run { build, seed, steps: start.elapsed(), cycles: board.cycles() - cycles })
}

/// The process's peak resident memory, if the system says.
fn peak_memory() -> Option<String> {
    let status = std::fs::read_to_string("/proc/self/status").ok()?;
    let line = status.lines().find(|line| line.starts_with("VmHWM:"))?;
    let kib: u64 = line.split_whitespace().nth(1)?.parse().ok()?;
    Some(format!("{} MiB", kib.div_ceil(1024)))
}

fn main() -> ExitCode {
    let mut sizes = Vec::new();
    let mut generations = 10;
    let mut args = std::env::args().skip(1);
    while let Some(arg) = args.next() {
        match &arg[..] {
            // Cargo passes this to every bench target.
            "--bench" => {}
            "--generations" => match args.next().and_then(|n| n.parse().ok()) {
                Some(n) => generations = n,
                None => return usage("--generations needs a number"),
            },
            "--help" | "-h" => return usage(""),
            size => match size.parse() {
                Ok(size @ 1..=255) => sizes.push(size),
                _ => return usage(&format!("not a size from 1 to 255: {size:?}")),
            },
        }
    }
    if sizes.is_empty() {
        sizes = vec![8, 16, 32, 64];
    }
    sizes.sort_unstable();

    println!(
        "{:>7} {:>6} {:>10} {:>10} {:>12} {:>14} {:>10}",
        "size", "cells", "build", "seed", "per step", "MCU cycles/s", "peak"
    );
    for size in sizes {
        let run = match run(size, generations) {
            Ok(run) => run,
            Err(error) => {
                eprintln!("{size} x {size}: {error}");
                return ExitCode::FAILURE;
            }
        };
        let per_step = run.steps / generations.max(1);
        let rate = run.cycles as f64 / run.steps.as_secs_f64();
        println!(
            "{:>7} {:>6} {:>9.2}s {:>9.2}s {:>10.1}ms {:>12.1} M {:>10}",
            format!("{size}x{size}"),
            usize::from(size) * usize::from(size),
            run.build.as_secs_f64(),
            run.seed.as_secs_f64(),
            per_step.as_secs_f64() * 1e3,
            rate / 1e6,
            peak_memory().unwrap_or_else(|| "?".to_owned()),
        );
    }
    ExitCode::SUCCESS
}

fn usage(problem: &str) -> ExitCode {
    if problem.is_empty() {
        print!("{USAGE}");
        ExitCode::SUCCESS
    } else {
        eprint!("{problem}\n\n{USAGE}");
        ExitCode::FAILURE
    }
}
