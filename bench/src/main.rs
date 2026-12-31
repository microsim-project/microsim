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

mod args;
mod benchmark;
mod boards;
mod cores;
mod measure;
mod results;
mod rp2040;
mod spi;
mod stm32c031;
mod table;
mod uart;
mod usb;

use std::process::ExitCode;

use args::{Args, Command};
use benchmark::Benchmark;
use results::Results;

/// Every benchmark, in the order of the table.
fn benchmarks() -> Vec<Benchmark> {
    [
        &cores::benchmarks()[..],
        stm32c031::BENCHMARKS,
        rp2040::BENCHMARKS,
        spi::BENCHMARKS,
        uart::BENCHMARKS,
        usb::BENCHMARKS,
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

    let results = measure::all(&benchmarks, args.wall)?;
    print!("{}", table::table(&results, before.as_ref()));
    if args.save {
        println!("\nSaved to {}", results.save()?.display());
    }
    Ok(())
}
