//! Watch a board of simulated ATmega328Ps play the Game of Life in the
//! terminal.
//!
//! Every generation is checked against the Rust reference. If the board
//! ever disagrees, the run stops and shows both, so a broken simulator
//! cannot put on a convincing show.

use std::fmt::Write as _;
use std::io::Write as _;
use std::process::ExitCode;
use std::time::{Duration, Instant};

use microsim_core::sim::Time;
use microsim_life::{Board, Grid};

const USAGE: &str = "\
Usage: microsim-life [options]

Runs Conway's Game of Life on a square board of simulated ATmega328Ps, one
per cell, and draws it after every generation.

Options:
  --size N         cells along each side, 1 to 255 (default 16)
  --seed N         pulses on INIT before the first generation (default 1)
  --generations N  stop after N generations (default: run until stopped)
  --delay MS       pause between frames, in milliseconds (default 100)
  --help           show this
";

#[derive(Debug, PartialEq, Eq)]
struct Options {
    size: u8,
    seed: u32,
    generations: Option<u64>,
    delay: Duration,
}

impl Default for Options {
    fn default() -> Self {
        Options { size: 16, seed: 1, generations: None, delay: Duration::from_millis(100) }
    }
}

/// The options, or `None` for `--help`.
fn parse(args: impl IntoIterator<Item = String>) -> Result<Option<Options>, String> {
    let mut options = Options::default();
    let mut args = args.into_iter();
    while let Some(arg) = args.next() {
        if arg == "--help" || arg == "-h" {
            return Ok(None);
        }
        let mut value = || args.next().ok_or_else(|| format!("{arg} needs a value"));
        let number = |value: String| {
            value.parse::<u64>().map_err(|_| format!("{arg} needs a number, not {value:?}"))
        };
        match &arg[..] {
            "--size" => {
                options.size = match number(value()?)? {
                    size @ 1..=255 => size as u8,
                    size => return Err(format!("--size must be 1 to 255, not {size}")),
                }
            }
            "--seed" => {
                options.seed = u32::try_from(number(value()?)?)
                    .map_err(|_| "--seed must fit in 32 bits".to_owned())?;
            }
            "--generations" => options.generations = Some(number(value()?)?),
            "--delay" => options.delay = Duration::from_millis(number(value()?)?),
            _ => return Err(format!("unknown option {arg}")),
        }
    }
    Ok(Some(options))
}

/// The grid, two rows to a line of text, so that cells look square.
fn draw(grid: &Grid) -> String {
    let mut text = String::new();
    for y in (0..grid.height()).step_by(2) {
        for x in 0..grid.width() {
            let lower = y + 1 < grid.height() && grid.alive(x, y + 1);
            text.push(match (grid.alive(x, y), lower) {
                (true, true) => '█',
                (true, false) => '▀',
                (false, true) => '▄',
                (false, false) => ' ',
            });
        }
        text.push('\n');
    }
    text
}

/// A span of simulated time in the unit that suits it.
fn span(time: Time) -> String {
    let ps = time.as_ps() as f64;
    match ps {
        ..1e9 => format!("{:.1} µs", ps / 1e6),
        ..1e12 => format!("{:.1} ms", ps / 1e9),
        _ => format!("{:.2} s", ps / 1e12),
    }
}

fn live_cells(grid: &Grid) -> usize {
    grid.positions().filter(|&(x, y)| grid.alive(x, y)).count()
}

/// One frame: the grid in a frame of its own, and the status line under
/// it. `simulating` is the wall time spent simulating so far, without the
/// pauses between frames or the drawing.
fn frame(grid: &Grid, generation: u64, board: &Board, simulating: Duration) -> String {
    let cycles_per_second = board.cycles() as f64 / simulating.as_secs_f64().max(1e-9);
    let bar = "─".repeat(usize::from(grid.width()));
    let mut text = format!("┌{bar}┐\n");
    for line in draw(grid).lines() {
        let _ = writeln!(text, "│{line}│");
    }
    let _ = writeln!(text, "└{bar}┘");
    let _ = write!(
        text,
        "generation {generation}, {} alive, {} simulated in {:.2} s, {:.1} M MCU cycles/s",
        live_cells(grid),
        span(board.now()),
        simulating.as_secs_f64(),
        cycles_per_second / 1e6,
    );
    text
}

/// Run the board, drawing as it goes. An error ends the run.
fn run(options: &Options) -> Result<(), String> {
    let Options { size, seed, generations, delay } = *options;
    let started = Instant::now();
    let mut board = Board::new(size, size).map_err(|error| error.to_string())?;
    for _ in 0..seed {
        board.init().map_err(|error| error.to_string())?;
    }
    let mut simulating = started.elapsed();
    let mut expected = Grid::seeded(size, size, seed);
    let mut out = std::io::stdout().lock();
    // Clear the screen once. Each frame then starts from the top left.
    let _ = write!(out, "\x1b[2J");

    for generation in 0.. {
        let grid = board.grid().map_err(|error| error.to_string())?;
        if grid != expected {
            return Err(format!(
                "generation {generation} differs from the reference.\n\
                 The board:\n{}\nThe reference:\n{}",
                draw(&grid),
                draw(&expected),
            ));
        }
        let _ = writeln!(out, "\x1b[H{}\x1b[K", frame(&grid, generation, &board, simulating));
        let _ = out.flush();
        if generations.is_some_and(|last| generation >= last) {
            return Ok(());
        }
        std::thread::sleep(delay);
        let started = Instant::now();
        board.step().map_err(|error| error.to_string())?;
        simulating += started.elapsed();
        expected = expected.step();
    }
    Ok(())
}

fn main() -> ExitCode {
    let options = match parse(std::env::args().skip(1)) {
        Ok(Some(options)) => options,
        Ok(None) => {
            print!("{USAGE}");
            return ExitCode::SUCCESS;
        }
        Err(error) => {
            eprint!("{error}\n\n{USAGE}");
            return ExitCode::FAILURE;
        }
    };
    match run(&options) {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("\n{error}");
            ExitCode::FAILURE
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn args(text: &str) -> Vec<String> {
        text.split_whitespace().map(str::to_owned).collect()
    }

    #[test]
    fn options_have_defaults_and_can_be_given() {
        assert_eq!(parse(args("")), Ok(Some(Options::default())));
        let options = parse(args("--size 8 --seed 3 --generations 5 --delay 0")).unwrap().unwrap();
        assert_eq!(
            options,
            Options { size: 8, seed: 3, generations: Some(5), delay: Duration::ZERO }
        );
        assert_eq!(parse(args("--help")), Ok(None));
    }

    #[test]
    fn bad_options_say_what_is_wrong() {
        assert_eq!(parse(args("--size 0")), Err("--size must be 1 to 255, not 0".to_owned()));
        assert_eq!(parse(args("--size 256")), Err("--size must be 1 to 255, not 256".to_owned()));
        assert_eq!(parse(args("--seed")), Err("--seed needs a value".to_owned()));
        assert_eq!(
            parse(args("--delay soon")),
            Err("--delay needs a number, not \"soon\"".to_owned())
        );
        assert_eq!(parse(args("--colour")), Err("unknown option --colour".to_owned()));
    }

    #[test]
    fn simulated_time_is_shown_in_a_unit_that_suits_it() {
        assert_eq!(span(Time::from_ns(172_375)), "172.4 µs");
        assert_eq!(span(Time::from_us(2_500)), "2.5 ms");
        assert_eq!(span(Time::from_ms(61_250)), "61.25 s");
    }

    /// Two rows to a line: the upper cell is the upper half of the
    /// character. An odd last row has nothing below it.
    #[test]
    fn two_rows_make_one_line() {
        let mut grid = Grid::new(4, 3);
        grid.set(0, 0, true); // upper only
        grid.set(1, 1, true); // lower only
        grid.set(2, 0, true); // both
        grid.set(2, 1, true);
        grid.set(3, 2, true); // the odd row
        assert_eq!(draw(&grid), "▀▄█ \n   ▀\n");
    }
}
