//! How fast the Cortex-M0+ core runs, on four kinds of work:
//!
//! - `arith`: the arithmetic program on the bare machine, which touches only
//!   flash and RAM.
//! - `toggle`: an STM32C031 toggling PA5 in a busy loop, a peripheral access
//!   every few instructions.
//! - `blink`: an STM32C031 blinking PA5 from SysTick, asleep in WFI almost all
//!   the time.
//! - `echo`: an STM32C031 echoing a line over USART2, from interrupts.
//!
//! ```text
//! cargo bench -p microsim-stm32 --bench cores            # all
//! cargo bench -p microsim-stm32 --bench cores -- arith   # one
//! ```
//!
//! Each runs several times, and the fastest run counts: the others were
//! slowed by something else on the machine.

#![expect(
    clippy::disallowed_methods,
    clippy::print_stdout,
    reason = "a benchmark measures wall time and prints what it measured"
)]

use std::time::{Duration, Instant};

use microsim_arm::bare;
use microsim_core::sim::{Stop, Time};
use microsim_devices::serial::SerialPort;
use microsim_loader::{EM_ARM, Segment, parse_elf};
use microsim_stm32::stm32c031::{Config, Standalone, StartUp, device};

const RUNS: usize = 5;

/// A workload: it runs the firmware, and returns the cycles it ran.
type Bench = fn(&[Segment]) -> u64;

fn firmware(path: &str) -> Vec<Segment> {
    let path = format!("{}/{path}", env!("CARGO_MANIFEST_DIR"));
    parse_elf(&std::fs::read(&path).unwrap(), EM_ARM).unwrap()
}

/// The chip running `segments` from power-on: what is measured is the
/// firmware, not the wait for tRSTTEMPO.
fn chip(segments: &[Segment]) -> Standalone {
    let mut mcu = Standalone::new(Config::new(device()).start_up(StartUp::Skip)).unwrap();
    mcu.load(segments).unwrap();
    mcu
}

/// The arithmetic program, run to its end. The cycles it took.
fn arith(segments: &[Segment]) -> u64 {
    let mut machine = bare::Machine::new();
    machine.load(segments).unwrap();
    machine.reset().unwrap();
    assert_eq!(machine.run(100_000_000).unwrap(), bare::Stop::Halted);
    machine.cycles()
}

/// Simulated time of toggling.
fn toggle(segments: &[Segment]) -> u64 {
    let mut mcu = chip(segments);
    assert_eq!(mcu.run_until(Time::from_ms(20)).unwrap(), Stop::Deadline);
    mcu.cycles()
}

/// A second of blinking.
fn blink(segments: &[Segment]) -> u64 {
    let mut mcu = chip(segments);
    assert_eq!(mcu.run_until(Time::from_secs(1)).unwrap(), Stop::Deadline);
    mcu.cycles()
}

/// A line sent to the firmware and echoed back.
fn echo(segments: &[Segment]) -> u64 {
    let mut mcu = chip(segments);
    let (pa2, pa3) = (mcu.pin("PA2").unwrap(), mcu.pin("PA3").unwrap());
    let adapter = mcu.sim.add_component("adapter", None);
    mcu.sim.set_rails(adapter, mcu.rails);
    let mut adapter = SerialPort::new(&mut mcu.sim.build(adapter), pa3, pa2, 115_200);
    let mut bench = mcu.sim.build_component("bench", None).on(mcu.rails);
    let cx = bench.cx();
    let session = bench.spawn(|_| async move {
        cx.delay(Time::from_us(100)).await;
        adapter.send(b"Hello, World! 123").await;
        adapter.receive_bytes(17).await
    });
    assert_eq!(mcu.run_until(Time::from_ms(5)), Ok(Stop::Halted));
    assert_eq!(mcu.sim.take_result(&session).as_deref(), Some(&b"HELLO, WORLD! 123"[..]));
    mcu.cycles()
}

fn main() {
    let benches: [(&str, &str, Bench); 4] = [
        ("arith", "../../cores/arm/tests/firmware/arith-O2.elf", arith),
        ("toggle", "tests/firmware/toggle.elf", toggle),
        ("blink", "tests/firmware/blink.elf", blink),
        ("echo", "tests/firmware/echo.elf", echo),
    ];
    // Names to run, as arguments. All of them if none. Cargo passes
    // `--bench`.
    let only: Vec<String> = std::env::args().skip(1).filter(|arg| arg != "--bench").collect();
    println!("{:>8} {:>12} {:>14} {:>14}", "bench", "wall", "cycles", "M cycles/s");
    for (name, path, bench) in benches {
        if !only.is_empty() && !only.iter().any(|wanted| wanted == name) {
            continue;
        }
        let segments = firmware(path);
        let mut best = Duration::MAX;
        let mut cycles = 0;
        for _ in 0..RUNS {
            let start = Instant::now();
            cycles = bench(&segments);
            best = best.min(start.elapsed());
        }
        let rate = cycles as f64 / best.as_secs_f64() / 1e6;
        println!("{name:>8} {:>10.2}ms {cycles:>14} {rate:>14.1}", best.as_secs_f64() * 1e3);
    }
}
