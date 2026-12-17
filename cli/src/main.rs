//! The `microsim` command.

#![expect(
    clippy::print_stderr,
    clippy::print_stdout,
    reason = "the command is a frontend, which does the I/O the libraries do not"
)]

use std::process::ExitCode;

use clap::{Parser, Subcommand};

mod run;

/// Run unmodified firmware on a simulated microcontroller.
#[derive(Debug, Parser)]
#[command(name = "microsim", version)]
struct Cli {
    #[command(subcommand)]
    command: Command,
}

#[derive(Debug, Subcommand)]
enum Command {
    Run(run::Args),
}

fn main() -> ExitCode {
    match Cli::parse().command {
        Command::Run(args) => match run::run(&args) {
            Ok(()) => ExitCode::SUCCESS,
            Err(error) => {
                eprintln!("error: {error}");
                ExitCode::FAILURE
            }
        },
    }
}

#[cfg(test)]
mod tests {
    use clap::CommandFactory;

    use super::*;

    #[test]
    fn the_arguments_are_consistent() {
        Cli::command().debug_assert();
    }
}
