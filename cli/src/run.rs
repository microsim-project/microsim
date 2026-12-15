//! `microsim run`: firmware on a chip standing alone.

use std::io::Write as _;
use std::path::{Path, PathBuf};

use microsim::chip::{BuildError, Core, Standalone};
use microsim::devices::serial::{Frame, SerialPort};
use microsim::loader::{EM_ARM, EM_AVR, Segment, parse_elf, parse_ihex};
use microsim::sim::net::NetId;
use microsim::sim::{Stop, Time};
use microsim::{avr, stm32};

/// Run firmware on a chip with nothing connected to it, until it has
/// nothing more to do or the time is up.
#[derive(Debug, clap::Args)]
pub struct Args {
    /// The chip to run on.
    #[arg(long, value_enum)]
    chip: Chip,

    /// The firmware: an ELF file, or Intel HEX if the name ends in `.hex`.
    firmware: PathBuf,

    /// Simulated time to run for at most, such as `500ms` or `2s`.
    #[arg(long = "for", value_name = "TIME", default_value = "1s", value_parser = parse_time)]
    duration: Time,

    /// Attach a serial port at this baud rate to the chip's serial pins,
    /// and print what the firmware sends.
    #[arg(long, value_name = "BAUD", value_parser = clap::value_parser!(u64).range(1..))]
    uart: Option<u64>,

    /// Write the waveforms of the chip's pins to this VCD file.
    #[arg(long, value_name = "FILE")]
    vcd: Option<PathBuf>,

    /// The pins to put in the VCD file, such as `PB5,PD1`. All of them if
    /// not given.
    #[arg(long, value_name = "PINS", value_delimiter = ',', requires = "vcd")]
    trace: Vec<String>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, clap::ValueEnum)]
enum Chip {
    Atmega328p,
    Atmega168p,
    Stm32c031,
}

/// The frequency of the AVRs' clock source: the 16 MHz crystal of an
/// Arduino Uno.
const AVR_CLOCK_HZ: u64 = 16_000_000;

/// How much simulated time runs between two looks at the serial port. It
/// only sets how often output appears: the run is the same whatever it is.
const SLICE: Time = Time::from_ms(10);

impl Chip {
    /// The ELF machine its firmware is built for.
    fn machine(self) -> u16 {
        match self {
            Chip::Atmega328p | Chip::Atmega168p => EM_AVR,
            Chip::Stm32c031 => EM_ARM,
        }
    }

    /// The pins of the serial port: where the chip receives and where it
    /// sends.
    fn serial_pins(self) -> (&'static str, &'static str) {
        match self {
            // USART0: RXD and TXD.
            Chip::Atmega328p | Chip::Atmega168p => ("PD0", "PD1"),
            // USART2: RX and TX, the pins of the Nucleo's virtual COM port.
            Chip::Stm32c031 => ("PA3", "PA2"),
        }
    }
}

pub fn run(args: &Args) -> Result<(), String> {
    let segments = firmware(&args.firmware, args.chip.machine())?;
    let built = |error: BuildError| error.to_string();
    match args.chip {
        Chip::Atmega328p => {
            simulate(avr_chip(avr::atmega328p::device()).map_err(built)?, &segments, args)
        }
        Chip::Atmega168p => {
            simulate(avr_chip(avr::atmega168p::device()).map_err(built)?, &segments, args)
        }
        Chip::Stm32c031 => {
            let mcu = stm32::Standalone::new(stm32::stm32c031::device()).map_err(built)?;
            simulate(mcu, &segments, args)
        }
    }
}

/// An AVR on its own, on a crystal of [`AVR_CLOCK_HZ`] with an Arduino
/// Uno's low fuse, 0xFF: the low power crystal oscillator for 8 to 16 MHz,
/// undivided. Its other fuses are as shipped.
fn avr_chip(device: &'static avr::device::Device) -> Result<avr::mega::Standalone, BuildError> {
    let config = avr::mega::Config::new(device)
        .crystal(AVR_CLOCK_HZ)
        .fuse("CKSEL", 0b1111)
        .fuse("SUT", 0b11)
        .unprogram("CKDIV8");
    avr::mega::Standalone::new(config)
}

/// Read the firmware at `path`.
fn firmware(path: &Path, machine: u16) -> Result<Vec<Segment>, String> {
    let bytes = std::fs::read(path).map_err(|error| format!("{}: {error}", path.display()))?;
    let segments = if path.extension().is_some_and(|extension| extension == "hex") {
        let text = String::from_utf8(bytes)
            .map_err(|_| format!("{}: Intel HEX must be text", path.display()))?;
        parse_ihex(&text)
    } else {
        parse_elf(&bytes, machine)
    };
    segments.map_err(|error| format!("{}: {error}", path.display()))
}

fn simulate<C: Core>(
    mut mcu: Standalone<C>,
    segments: &[Segment],
    args: &Args,
) -> Result<(), String> {
    mcu.load(segments).map_err(|error| format!("{}: {error}", args.firmware.display()))?;
    let traced = traced_pins(&mcu, &args.trace)?;

    // A task takes every frame that arrives and keeps it until the loop
    // below prints it.
    let received = mcu.sim.state(Vec::<Frame>::new());
    if let Some(baud) = args.uart {
        let (rxd, txd) = args.chip.serial_pins();
        let (rxd, txd) = (pin(&mcu, rxd)?, pin(&mcu, txd)?);
        let mut port = SerialPort::new(&mut mcu.sim, rxd, txd, baud);
        let mut received = received.clone();
        mcu.sim.spawn(|_| async move {
            loop {
                let frame = port.receive().await;
                received.with(|frames| frames.push(frame));
            }
        });
    }

    let end = mcu.now() + args.duration;
    let mut out = std::io::stdout().lock();
    let mut framing_errors = 0;
    // Whether the output so far ends in the middle of a line.
    let mut open_line = false;
    let stopped = loop {
        let until = (mcu.now() + SLICE).min(end);
        let stopped = mcu.run_until(until);
        for frame in mcu.sim.with_state(&received, std::mem::take) {
            framing_errors += usize::from(frame.framing_error);
            let _ = out.write_all(&[frame.byte]);
            open_line = frame.byte != b'\n';
        }
        let _ = out.flush();
        match stopped {
            Ok(Stop::Deadline) if until < end => continue,
            stopped => break stopped,
        }
    };

    drop(out);
    if open_line {
        // Start the messages below on a line of their own.
        println!();
    }

    if let Some(path) = &args.vcd {
        let mut vcd = String::new();
        microsim::vcd::write(&mut vcd, mcu.nets(), &traced, mcu.now())
            .expect("writing to a String does not fail");
        std::fs::write(path, vcd).map_err(|error| format!("{}: {error}", path.display()))?;
    }
    if framing_errors > 0 {
        eprintln!(
            "warning: {framing_errors} frames had framing errors. Is the baud rate {}?",
            args.uart.unwrap_or_default()
        );
    }

    let when = format!("after {} ({} cycles)", span(mcu.now()), mcu.cycles());
    match stopped {
        Ok(Stop::Halted) => eprintln!("halted {when}: nothing more can happen"),
        Ok(Stop::Deadline) => eprintln!("stopped at the time limit, {when}"),
        Ok(Stop::Requested) => eprintln!("stopped {when}"),
        Err(fault) => return Err(format!("{fault}, {when}")),
    }
    Ok(())
}

/// The net of the pin called `name`.
fn pin<C: Core>(mcu: &Standalone<C>, name: &str) -> Result<NetId, String> {
    mcu.pin(name).map_err(|error| error.to_string())
}

/// The nets of the pins to write to the VCD file: those named, or all.
fn traced_pins<C: Core>(mcu: &Standalone<C>, names: &[String]) -> Result<Vec<NetId>, String> {
    if names.is_empty() {
        return Ok(mcu.pins().map(|(_, net)| net).collect());
    }
    names.iter().map(|name| pin(mcu, name)).collect()
}

/// A time such as `250us`: a whole number and a unit, `ps`, `ns`, `us`,
/// `ms` or `s`.
fn parse_time(text: &str) -> Result<Time, String> {
    let digits = text.find(|c: char| !c.is_ascii_digit()).unwrap_or(text.len());
    let (number, unit) = text.split_at(digits);
    let number: u64 = number
        .parse()
        .map_err(|_| format!("{text:?} is not a time such as 500ms: it needs a number first"))?;
    let ps_per_unit: u64 = match unit {
        "ps" => 1,
        "ns" => 1_000,
        "us" | "µs" => 1_000_000,
        "ms" => 1_000_000_000,
        "s" => 1_000_000_000_000,
        "" => return Err(format!("{text:?} needs a unit: ps, ns, us, ms or s")),
        _ => return Err(format!("{unit:?} is not a unit of time: use ps, ns, us, ms or s")),
    };
    number.checked_mul(ps_per_unit).map(Time::from_ps).ok_or_else(|| format!("{text} is too long"))
}

/// A span of simulated time in the unit that suits it.
fn span(time: Time) -> String {
    let ps = time.as_ps() as f64;
    match ps {
        ..1e6 => format!("{:.1} ns", ps / 1e3),
        ..1e9 => format!("{:.1} µs", ps / 1e6),
        ..1e12 => format!("{:.1} ms", ps / 1e9),
        _ => format!("{:.3} s", ps / 1e12),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn times_have_a_number_and_a_unit() {
        assert_eq!(parse_time("250us"), Ok(Time::from_us(250)));
        assert_eq!(parse_time("250µs"), Ok(Time::from_us(250)));
        assert_eq!(parse_time("2s"), Ok(Time::from_secs(2)));
        assert_eq!(parse_time("7ps"), Ok(Time::from_ps(7)));
        assert!(parse_time("ms").unwrap_err().contains("number"));
        assert!(parse_time("10").unwrap_err().contains("needs a unit"));
        assert!(parse_time("10 ms").unwrap_err().contains("not a unit"));
        assert!(parse_time("1.5ms").unwrap_err().contains("not a unit"));
        assert!(parse_time("99999999s").unwrap_err().contains("too long"));
    }

    #[test]
    fn spans_are_in_the_unit_that_suits_them() {
        assert_eq!(span(Time::from_ns(250)), "250.0 ns");
        assert_eq!(span(Time::from_us(1500)), "1.5 ms");
        assert_eq!(span(Time::from_secs(2)), "2.000 s");
    }
}
