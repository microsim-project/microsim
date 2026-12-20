//! `microsim run`: firmware on a chip standing alone.

use std::io::Write as _;
use std::path::{Path, PathBuf};

use microsim::chip::{BuildError, Core, Standalone};
use microsim::devices::serial::{Frame, SerialPort};
use microsim::loader::{EM_ARM, EM_AVR, Segment, parse_elf, parse_ihex};
use microsim::sim::net::NetId;
use microsim::sim::{Stop, Time};
use microsim::{avr, stm32, wdc};

/// Run firmware on a chip with nothing connected to it, until it has
/// nothing more to do or the time is up.
#[derive(Debug, clap::Args)]
pub struct Args {
    /// The chip to run on.
    #[arg(long, value_enum)]
    chip: Chip,

    /// The firmware: an ELF file, or Intel HEX if the name ends in `.hex`.
    /// Intel HEX alone for the W65C02S board.
    firmware: PathBuf,

    /// Simulated time to run for at most, such as `500ms` or `2s`.
    #[arg(long = "for", value_name = "TIME", default_value = "1s")]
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
    Atmega2560,
    Atmega32u4,
    Atmega16u2,
    Stm32c031,
    /// The W65C02S board of `wdc/boards/sbc`, with a W65C22 and a W65C51N.
    W65c02sSbc,
}

/// The frequency of the AVRs' clock source: the 16 MHz crystal of an
/// Arduino Uno, Mega 2560 or Leonardo.
const AVR_CLOCK_HZ: u64 = 16_000_000;

/// The frequency of the W65C02S board's oscillator.
const SBC_CLOCK_HZ: u64 = 1_000_000;

/// How much simulated time runs between two looks at the serial port. It
/// only sets how often output appears: the run is the same whatever it is.
const SLICE: Time = Time::from_ms(10);

impl Chip {
    /// The ELF machine its firmware is built for, if it takes ELF files.
    fn machine(self) -> Option<u16> {
        match self {
            Chip::Atmega328p
            | Chip::Atmega168p
            | Chip::Atmega2560
            | Chip::Atmega32u4
            | Chip::Atmega16u2 => Some(EM_AVR),
            Chip::Stm32c031 => Some(EM_ARM),
            // cc65, the W65C02S's toolchain, writes no ELF files.
            Chip::W65c02sSbc => None,
        }
    }

    /// The pins of the serial port: where the chip receives and where it
    /// sends.
    fn serial_pins(self) -> (&'static str, &'static str) {
        match self {
            // USART0: RXD and TXD.
            Chip::Atmega328p | Chip::Atmega168p => ("PD0", "PD1"),
            // USART0: RXD0 and TXD0, the Arduino Mega's USB serial port.
            Chip::Atmega2560 => ("PE0", "PE1"),
            // USART1, the only one: RXD1 and TXD1.
            Chip::Atmega32u4 | Chip::Atmega16u2 => ("PD2", "PD3"),
            // USART2: RX and TX, the pins of the Nucleo's virtual COM port.
            Chip::Stm32c031 => ("PA3", "PA2"),
            // The W65C51N's RxD and TxD.
            Chip::W65c02sSbc => ("ACIA.RxD", "ACIA.TxD"),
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
        Chip::Atmega2560 => {
            simulate(avr_chip(avr::atmega2560::device()).map_err(built)?, &segments, args)
        }
        Chip::Atmega32u4 => {
            simulate(avr_chip(avr::atmega32u4::device()).map_err(built)?, &segments, args)
        }
        Chip::Atmega16u2 => {
            simulate(avr_chip(avr::atmega16u2::device()).map_err(built)?, &segments, args)
        }
        Chip::Stm32c031 => {
            let mcu = stm32::Standalone::new(stm32::stm32c031::device()).map_err(built)?;
            simulate(mcu, &segments, args)
        }
        Chip::W65c02sSbc => {
            let description = wdc::sbc::sbc().map_err(|error| error.to_string())?;
            let config = wdc::Config::new(description, SBC_CLOCK_HZ);
            let board = Standalone::<wdc::Processor>::new(config).map_err(built)?;
            simulate(board, &segments, args)
        }
    }
}

/// An AVR on its own, on a crystal of [`AVR_CLOCK_HZ`] with an Arduino
/// Uno's low fuse, 0xFF: the low power crystal oscillator for 8 to 16 MHz,
/// undivided.
///
/// JTAGEN and HWBE are unprogrammed where the chip has them, as on the
/// Arduino boards, so that port F's pins are the port's and a reset starts
/// the firmware, not a boot loader. The other fuses are as shipped.
fn avr_chip(device: &'static avr::device::Device) -> Result<avr::mega::Standalone, BuildError> {
    let mut config = avr::mega::Config::new(device)
        .crystal(AVR_CLOCK_HZ)
        .fuse("CKSEL", 0b1111)
        .fuse("SUT", 0b11)
        .unprogram("CKDIV8");
    for fuse in ["JTAGEN", "HWBE"] {
        if device.has_fuse(fuse) {
            config = config.unprogram(fuse);
        }
    }
    avr::mega::Standalone::new(config)
}

/// Read the firmware at `path`, for a chip that takes ELF files for
/// `machine`, or only Intel HEX if `None`.
fn firmware(path: &Path, machine: Option<u16>) -> Result<Vec<Segment>, String> {
    let bytes = std::fs::read(path).map_err(|error| format!("{}: {error}", path.display()))?;
    let segments = if path.extension().is_some_and(|extension| extension == "hex") {
        let text = String::from_utf8(bytes)
            .map_err(|_| format!("{}: Intel HEX must be text", path.display()))?;
        parse_ihex(&text)
    } else if let Some(machine) = machine {
        parse_elf(&bytes, machine)
    } else {
        return Err(format!(
            "{}: the chip takes Intel HEX, in a file ending in .hex",
            path.display()
        ));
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
        let mut adapter = mcu.sim.build_component("adapter", None).on(mcu.rails);
        let mut port = SerialPort::new(&mut adapter, rxd, txd, baud);
        let mut received = received.clone();
        adapter.spawn(|_| async move {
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

    let when = format!("after {:.1} ({} cycles)", mcu.now(), mcu.cycles());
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
