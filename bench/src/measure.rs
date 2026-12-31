//! Measuring the benchmarks.

use std::hint::black_box;
use std::process::Command;
use std::sync::Mutex;
use std::time::{Duration, Instant};
use std::{env, thread};

use crate::benchmark::{Benchmark, Work};
use crate::results::{Measurement, Results};

/// How often each benchmark runs for its wall time.
const RUNS: usize = 10;

/// How often it runs at least, however long that takes.
const RUNS_LEAST: usize = 3;

/// The time after which no run but the least is started.
const TIME_LIMIT: Duration = Duration::from_millis(500);

/// Measures `benchmarks`, only their wall times if `wall`.
pub fn all(benchmarks: &[Benchmark], wall: bool) -> Result<Results, String> {
    // The wall times first and one after the other, with nothing beside them.
    let mut results: Vec<_> = benchmarks
        .iter()
        .map(|benchmark| {
            let (wall, work) = wall_time(benchmark);
            Measurement { name: benchmark.name.to_owned(), wall, work, instructions: None }
        })
        .collect();
    if !wall {
        for (result, count) in results.iter_mut().zip(instructions(benchmarks)?) {
            result.instructions = Some(count);
        }
    }
    Ok(Results(results))
}

/// The fastest of the runs, and what each did.
fn wall_time(benchmark: &Benchmark) -> (Duration, Work) {
    let begin = Instant::now();
    (0..RUNS)
        .take_while(|&run| run < RUNS_LEAST || begin.elapsed() < TIME_LIMIT)
        .map(|_| {
            let run = (benchmark.prepare)();
            let start = Instant::now();
            let work = run();
            (start.elapsed(), work)
        })
        .min_by_key(|(wall, _)| *wall)
        .expect("there is more than one run")
}

/// The host instructions that a run of each benchmark takes.
///
/// Several are counted at once, as that changes no count.
fn instructions(benchmarks: &[Benchmark]) -> Result<Vec<u64>, String> {
    let threads = thread::available_parallelism().map_or(1, usize::from).div_ceil(2);
    let counts = Mutex::new(vec![Ok(0); benchmarks.len()]);
    let next = Mutex::new(benchmarks.iter().enumerate());
    thread::scope(|scope| {
        for _ in 0..threads.min(benchmarks.len()) {
            scope.spawn(|| {
                loop {
                    let Some((index, benchmark)) = next.lock().unwrap().next() else { break };
                    let count = run_instructions(benchmark.name);
                    counts.lock().unwrap()[index] = count;
                }
            });
        }
    });
    counts.into_inner().unwrap().into_iter().collect()
}

/// The host instructions of one run of the benchmark `name`: those of a
/// process that prepares and runs it, less those of one that only prepares it.
fn run_instructions(name: &str) -> Result<u64, String> {
    let prepared = process_instructions("--child-prepare", name)?;
    let run = process_instructions("--child-run", name)?;
    run.checked_sub(prepared)
        .ok_or_else(|| format!("{name}: running it took no instructions of its own"))
}

/// The host instructions of this program started with `mode` and `name`.
fn process_instructions(mode: &str, name: &str) -> Result<u64, String> {
    let program = env::current_exe().map_err(|error| format!("this program's path: {error}"))?;
    let output = Command::new("valgrind")
        .args(["--tool=cachegrind", "--cache-sim=no", "--cachegrind-out-file=/dev/null"])
        .arg(program)
        .args([mode, name])
        .output()
        .map_err(|error| format!("valgrind, which --wall does without: {error}"))?;
    let log = String::from_utf8_lossy(&output.stderr);
    if !output.status.success() {
        return Err(format!("{name} failed under valgrind:\n{log}"));
    }
    log_instructions(&log).ok_or_else(|| format!("no count in valgrind's output:\n{log}"))
}

/// The count in Cachegrind's `log`, as in `==42== I refs:  1,234`.
fn log_instructions(log: &str) -> Option<u64> {
    let (_, count) = log.lines().find_map(|line| line.split_once("I refs:"))?;
    count.trim().replace(',', "").parse().ok()
}

/// What the process under valgrind does: prepare the benchmark `name` and, if
/// `run`, run it.
pub fn child(benchmarks: &[Benchmark], name: &str, run: bool) -> Result<(), String> {
    let benchmark = benchmarks
        .iter()
        .find(|benchmark| benchmark.name == name)
        .ok_or_else(|| format!("there is no benchmark {name}"))?;
    let prepared = black_box((benchmark.prepare)());
    if run {
        black_box(prepared());
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::log_instructions;

    #[test]
    fn the_count_is_read_from_cachegrinds_log() {
        let log = "==42== Command: bench\n==42== \n==42== I refs:        1,374,795,376\n";
        assert_eq!(log_instructions(log), Some(1_374_795_376));
    }

    #[test]
    fn a_log_without_a_count_has_none() {
        assert_eq!(log_instructions("==42== Command: bench\n"), None);
    }
}
