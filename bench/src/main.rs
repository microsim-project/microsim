//! How fast Microsim runs: its CPU cores on bare machines, and chips with
//! their peripherals.
//!
//! ```text
//! just bench                      # all
//! just bench rp2040 arith         # those with one of these in their names
//! just bench --save               # and keep the results for this commit
//! just bench --against HEAD~3     # and compare with those kept for that one
//! just bench --wall               # without counting instructions
//! ```
//!
//! For each benchmark it reports:
//!
//! - The wall time and what it makes of a rate, such as simulated cycles per
//!   second. The fastest of several runs counts: the others were slowed by
//!   something else on the machine. It still varies by a few percent.
//! - The instructions that the host executed, counted by valgrind's Cachegrind.
//!   The same build gives the same count on any load, up to a few instructions,
//!   so it shows a change of a tenth of a percent. It does not show what the
//!   host's caches and branch predictor make of them.
//!
//! Neither has the time to build the chip, load its firmware or start the
//! process.
//!
//! Results are kept in `bench/results`, one file per commit, which git
//! ignores. Wall times compare only on one machine, and instructions only for
//! one kind of processor and one version of Rust.

#![expect(
    clippy::disallowed_methods,
    clippy::print_stdout,
    clippy::print_stderr,
    reason = "a benchmark measures wall time and prints what it measured"
)]

mod adc;
mod args;
mod attiny1614;
mod benchmark;
mod boards;
mod can;
mod ch32v003;
mod cores;
mod esp32c3;
mod i2c;
mod lpc55s69;
mod measure;
mod memory;
mod results;
mod rp2040;
mod rp2350;
mod spi;
mod stm32c031;
mod stm32f411;
mod table;
mod timer;
mod uart;
mod usb;

use std::io::IsTerminal;
use std::process::ExitCode;

use args::{Args, Command};
use benchmark::Benchmark;
use results::{Measurement, Results};

/// Every benchmark, in the order of the table.
fn benchmarks() -> Vec<Benchmark> {
    [
        &cores::benchmarks()[..],
        stm32c031::BENCHMARKS,
        stm32f411::BENCHMARKS,
        rp2040::BENCHMARKS,
        rp2350::BENCHMARKS,
        ch32v003::BENCHMARKS,
        lpc55s69::BENCHMARKS,
        attiny1614::BENCHMARKS,
        esp32c3::BENCHMARKS,
        spi::BENCHMARKS,
        i2c::BENCHMARKS,
        uart::BENCHMARKS,
        usb::BENCHMARKS,
        can::BENCHMARKS,
        timer::BENCHMARKS,
        adc::BENCHMARKS,
    ]
    .concat()
}

fn main() -> ExitCode {
    let outcome = match Args::parse(std::env::args().skip(1)) {
        Ok(Command::Help) => {
            print!("{}", args::USAGE);
            Ok(())
        }
        Ok(Command::Bench(args)) => bench(&args),
        Ok(Command::Child { name, run }) => measure::child(&benchmarks(), &name, run),
        Err(problem) => Err(format!("{problem}\n\n{}", args::USAGE)),
    };
    match outcome {
        Ok(()) => ExitCode::SUCCESS,
        Err(problem) => {
            eprintln!("{problem}");
            ExitCode::FAILURE
        }
    }
}

fn bench(args: &Args) -> Result<(), String> {
    let benchmarks: Vec<_> =
        benchmarks().into_iter().filter(|benchmark| args.wants(benchmark.name)).collect();
    if benchmarks.is_empty() {
        return Err(format!("no benchmark has {} in its name", args.names.join(" or ")));
    }
    // Before the benchmarks run, so that a wrong name does not cost a run.
    let before = args.against.as_deref().map(Results::of_revision).transpose()?;

    // The instructions first, which take a while but several at once. Each row
    // can then be printed when its wall time is known.
    let counts = if args.wall {
        vec![None; benchmarks.len()]
    } else {
        instructions(&benchmarks)?.into_iter().map(Some).collect()
    };
    println!("{}", table::head(before.is_some()));
    let mut results = Results(Vec::new());
    for (benchmark, instructions) in benchmarks.iter().zip(counts) {
        let (wall, work) = measure::wall_time(benchmark);
        let result = Measurement { name: benchmark.name.to_owned(), wall, work, instructions };
        println!("{}", table::row(&result, before.as_ref()));
        results.0.push(result);
    }
    if args.save {
        println!("\nSaved to {}", results.save()?.display());
    }
    Ok(())
}

/// The host instructions of each of `benchmarks`, with the progress on a
/// terminal's last line.
fn instructions(benchmarks: &[Benchmark]) -> Result<Vec<u64>, String> {
    let is_shown = std::io::stderr().is_terminal();
    let progress = |done| {
        if is_shown {
            eprint!("\rcounting instructions: {done} of {}", benchmarks.len());
        }
    };
    progress(0);
    let counts = measure::instructions(benchmarks, progress);
    if is_shown {
        // Erases the line.
        eprint!("\r\x1b[K");
    }
    counts
}
