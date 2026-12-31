//! What a benchmark is.

use std::fmt;

use microsim_core::sim::{TaskCx, Time};

/// One line of the table.
#[derive(Clone, Copy)]
pub struct Benchmark {
    /// The core or chip and the workload, such as `rp2040/spi`.
    pub name: &'static str,
    /// Does what is not measured, such as building the chip and loading its
    /// firmware.
    pub prepare: fn() -> Run,
}

/// What is measured: a run of the firmware, which checks that it did its work,
/// so that a fast but wrong simulator does not get a good number.
pub type Run = Box<dyn FnOnce() -> Work>;

/// How much a run did, for its rate.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Work {
    pub amount: u64,
    pub unit: Unit,
}

impl Work {
    pub fn cycles(amount: u64) -> Self {
        Work { amount, unit: Unit::Cycles }
    }

    pub fn bytes(amount: u64) -> Self {
        Work { amount, unit: Unit::Bytes }
    }

    pub fn periods(amount: u64) -> Self {
        Work { amount, unit: Unit::Periods }
    }

    pub fn samples(amount: u64) -> Self {
        Work { amount, unit: Unit::Samples }
    }
}

/// What a run's work is counted in.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Unit {
    /// Cycles of the simulated CPU.
    Cycles,
    /// Bytes that a peripheral sent or received.
    Bytes,
    /// Periods of a PWM.
    Periods,
    /// Conversions of an ADC.
    Samples,
}

impl Unit {
    pub const ALL: [Self; 4] = [Self::Cycles, Self::Bytes, Self::Periods, Self::Samples];
}

impl fmt::Display for Unit {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.pad(match self {
            Unit::Cycles => "cycles",
            Unit::Bytes => "bytes",
            Unit::Periods => "periods",
            Unit::Samples => "samples",
        })
    }
}

/// The file at `path`, from the root of the repository.
pub fn firmware(path: &str) -> Vec<u8> {
    let path = format!("{}/../{path}", env!("CARGO_MANIFEST_DIR"));
    std::fs::read(&path).unwrap_or_else(|error| panic!("{path}: {error}"))
}

/// Ends the run in progress, which is the preparation, from a task that goes on
/// in the run that is measured.
pub async fn prepared(cx: &TaskCx) {
    cx.stop();
    // The run ends with this instant.
    cx.delay(Time::from_us(1)).await;
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeSet;

    use crate::benchmarks;

    #[test]
    fn every_benchmark_does_its_work() {
        for benchmark in benchmarks() {
            let work = (benchmark.prepare)()();
            assert!(work.amount > 0, "{} did nothing", benchmark.name);
        }
    }

    #[test]
    fn every_benchmark_has_a_name_of_its_own() {
        let names: BTreeSet<_> = benchmarks().iter().map(|benchmark| benchmark.name).collect();
        assert_eq!(names.len(), benchmarks().len());
    }
}
