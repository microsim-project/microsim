//! `microsim run`: firmware on a part standing alone.

use std::collections::hash_map::RandomState;
use std::hash::{BuildHasher, Hasher};
use std::io::Write as _;
use std::path::{Path, PathBuf};

use microsim::chip::oscillator::{Pins, crystal_add};
use microsim::desc::Chip;
use microsim::devices::serial::{Frame, SerialPort};
use microsim::devices::swio::Terminal;
use microsim::loader::ihex_parse;
use microsim::registry::{self, Family, Listing};
use microsim::sim::net::{Crystal, NetId, Rails};
use microsim::sim::{Sim, Stop, Time};
use microsim::units::{Capacitance, Frequency};
use microsim::{Part, PartBuilder, PartError};

/// Run firmware on a part with nothing connected to it, until it has
/// nothing more to do or the time is up.
#[derive(Debug, clap::Args)]
pub struct Args {
    /// The part to run on, by its ordering code, such as `ATmega328P-PU`,
    /// `STM32C031C6T`, `nRF52840-QIAA-F` or `LPC55S69JBD100`.
    #[arg(long, value_name = "PART")]
    chip: String,

    /// The firmware: an ELF file, or Intel HEX if the name ends in `.hex`.
    firmware: PathBuf,

    /// Simulated time to run for at most, such as `500ms` or `2s`.
    #[arg(long = "for", value_name = "TIME", default_value = "1s")]
    duration: Time,

    /// Attach a serial port at this baud rate to the part's serial pins,
    /// and print what the firmware sends.
    #[arg(long, value_name = "BAUD", value_parser = clap::value_parser!(u64).range(1..))]
    uart: Option<u64>,

    /// The pins of the serial port, where the part receives and where it
    /// sends, such as `PA3,PA2`. Those of the part's first USART if not
    /// given, where it has them on one pin each.
    #[arg(long, value_name = "RX,TX", value_delimiter = ',', requires = "uart")]
    uart_pins: Vec<String>,

    /// Attach a debug probe to the SWIO pin of a CH32V003, and print what
    /// the firmware prints through the debug module, as ch32fun's does.
    #[arg(long, conflicts_with = "uart")]
    swio: bool,

    /// Write the waveforms of the part's pins to this VCD file.
    #[arg(long, value_name = "FILE")]
    vcd: Option<PathBuf>,

    /// The pins to put in the VCD file, such as `PB5,PD1`. All of them if
    /// not given.
    #[arg(long, value_name = "PINS", value_delimiter = ',', requires = "vcd")]
    trace: Vec<String>,

    /// The seed that every random choice of the run follows from, such as
    /// where a parameter of the part lies between its datasheet's limits.
    /// A new one each run if not given. The run's end shows it, so that the
    /// run can be repeated.
    #[arg(long, value_name = "SEED")]
    seed: Option<u64>,
}

/// The frequency of the AVRs' clock source: the 16 MHz crystal of an
/// Arduino Uno, Mega 2560 or Leonardo.
const AVR_CLOCK_HZ: u64 = 16_000_000;

/// How much simulated time runs between two looks at what the firmware sent.
/// It only sets how often output appears: the run is the same whatever it is.
const SLICE: Time = Time::from_ms(10);

pub fn run(args: &Args) -> Result<(), String> {
    let text = |error: PartError| error.to_string();
    let listing = registry::find(&args.chip).map_err(|error| error.to_string())?;
    let chip = listing.chip().ok_or_else(|| format!("the {} runs no firmware", listing.name()))?;
    let mut builder = microsim::part(&args.chip).map_err(text)?;
    if listing.family == Family::Avr {
        builder = arduino(builder, chip).map_err(text)?;
    }
    builder = firmware(builder, &args.firmware)?;
    let mut sim = Sim::with_seed(args.seed.unwrap_or_else(new_seed));
    // An Arduino's 5 V, or the 3.3 V that every other family runs at.
    let volts = if listing.family == Family::Avr { 5.0 } else { 3.3 };
    let rails = sim.supply_add("VCC", "GND", volts);
    let part = builder.rails(rails).build("U1", &mut sim).map_err(text)?;
    for (reference, [input, output], hz, pf) in crystals(listing.family) {
        let net = |signal| part.pad(pad(chip, signal)).ok();
        // A small package may not have the pins.
        let Some((input, output)) = net(input).zip(net(output)) else { continue };
        let pins = Pins { input, output, ground: rails.gnd };
        let crystal = Crystal::new(Frequency::from_hz(*hz));
        let mut board = sim.component_build(*reference, None);
        crystal_add(&mut board, pins, crystal, Capacitance::from_pf(*pf));
    }
    simulate(sim, rails, &part, (listing, chip), args)
}

/// The crystals on a part of `family`: the reference, the signals of the pins
/// that it is between, its frequency in Hz and its load capacitors in pF.
fn crystals(family: Family) -> &'static [(&'static str, [&'static str; 2], u64, u64)] {
    match family {
        Family::Avr => &[("Y1", ["XTAL1", "XTAL2"], AVR_CLOCK_HZ, 22)],
        // A XIAO nRF52840 has crystals of these frequencies. XL1 and XL2 are on
        // P0.00 and P0.01 (4413_417 v1.11 table 61).
        Family::Nrf => {
            &[("Y1", ["XC1", "XC2"], 32_000_000, 12), ("Y2", ["XL1", "XL2"], 32_768, 12)]
        }
        // The start-up code of NXP's SDK takes the first for one of 16 MHz.
        Family::Lpc => &[
            ("Y1", ["XTAL32M_P", "XTAL32M_N"], 16_000_000, 12),
            ("Y2", ["XTAL32K_P", "XTAL32K_N"], 32_768, 12),
        ],
        _ => &[],
    }
}

/// The name of the pad of `chip` that carries `signal`.
fn pad<'a>(chip: &'a Chip, signal: &'a str) -> &'a str {
    let pad = chip.pads.iter().find(|pad| pad.functions.iter().any(|f| f.signal == signal));
    pad.map_or(signal, |pad| &pad.name)
}

/// An AVR with the fuses it has on an Arduino board: an Arduino Uno's low fuse,
/// 0xFF, selects the low power crystal oscillator for 8 to 16 MHz, undivided.
///
/// JTAGEN and HWBE are unprogrammed where the chip has them, as on the
/// Arduino boards, so that port F's pins are the port's and a reset starts
/// the firmware, not a boot loader. The other fuses are as shipped.
fn arduino(builder: PartBuilder, chip: &Chip) -> Result<PartBuilder, PartError> {
    let mut builder = builder.fuse("CKSEL", 0b1111)?.fuse("SUT", 0b11)?.fuse("CKDIV8", 1)?;
    for fuse in ["JTAGEN", "HWBE"] {
        if chip.fuses.iter().any(|byte| byte.fields.iter().any(|field| field.name == fuse)) {
            builder = builder.fuse(fuse, 1)?;
        }
    }
    Ok(builder)
}

/// Give the part the firmware at `path`: Intel HEX if the name ends in
/// `.hex`, or else an ELF file.
fn firmware(builder: PartBuilder, path: &Path) -> Result<PartBuilder, String> {
    let bytes = std::fs::read(path).map_err(|error| format!("{}: {error}", path.display()))?;
    if path.extension().is_some_and(|extension| extension == "hex") {
        let text = String::from_utf8(bytes)
            .map_err(|_| format!("{}: Intel HEX must be text", path.display()))?;
        let segments = ihex_parse(&text).map_err(|error| format!("{}: {error}", path.display()))?;
        Ok(builder.segments(&segments))
    } else {
        builder.firmware(&bytes).map_err(|error| format!("{}: {error}", path.display()))
    }
}

/// The pads of the serial port: where the part receives and where it
/// sends. Those given, or those of the part's first USART.
fn serial_pads(listing: &Listing, chip: &Chip, args: &Args) -> Result<(String, String), String> {
    match &args.uart_pins[..] {
        [] => {}
        [rx, tx] => return Ok((rx.clone(), tx.clone())),
        _ => return Err("--uart-pins takes two pins: where the part receives and sends".into()),
    }
    let bonded = |name: &String| listing.pinout.pins.iter().any(|(_, pads)| pads.contains(name));
    let pads = || chip.pads.iter().filter(|pad| bonded(&pad.name));
    // The signals of USARTs that the package's pads carry, by peripheral.
    let usarts = pads().flat_map(|pad| &pad.functions).filter_map(|function| {
        function.peripheral.as_deref().filter(|peripheral| peripheral.starts_with("USART"))
    });
    let Some(first) = usarts.min() else {
        return Err(format!(
            "the {} has no pins that are a USART's alone: give the pins with --uart-pins",
            listing.name()
        ));
    };
    let pad_of = |signals: [&str; 2]| {
        let carries = |pad: &&microsim::desc::Pad| {
            pad.functions.iter().any(|function| {
                function.peripheral.as_deref() == Some(first)
                    && signals.contains(&&function.signal[..])
            })
        };
        let mut found = pads().filter(carries);
        match (found.next(), found.next()) {
            (Some(pad), None) => Ok(pad.name.clone()),
            _ => Err(format!(
                "{first}'s {} is not on one pin alone: give the pins with --uart-pins",
                signals[1]
            )),
        }
    };
    Ok((pad_of(["RXD", "RX"])?, pad_of(["TXD", "TX"])?))
}

/// The pad of the debug interface's single wire.
fn swio_pad<'a>(listing: &Listing, chip: &'a Chip) -> Result<&'a str, String> {
    let carries = |pad: &&microsim::desc::Pad| pad.functions.iter().any(|f| f.signal == "SWIO");
    let pad = chip.pads.iter().find(carries);
    let pad = pad.ok_or_else(|| format!("the {} has no SWIO pin", listing.name()))?;
    Ok(&pad.name)
}

fn simulate(
    mut sim: Sim,
    rails: Rails,
    part: &Part,
    (listing, chip): (&Listing, &Chip),
    args: &Args,
) -> Result<(), String> {
    let traced = traced_pins(part, &args.trace)?;
    let cpu = part.cpu().ok_or_else(|| format!("the {} runs no firmware", part.name()))?;

    // A task takes what arrives and keeps it until the loop below prints it.
    let received = sim.state(Vec::<Frame>::new());
    if let Some(baud) = args.uart {
        let (rxd, txd) = serial_pads(listing, chip, args)?;
        let (rxd, txd) = (pin(part, &rxd)?, pin(part, &txd)?);
        let mut adapter = sim.component_build("adapter", None).on(rails);
        let mut port = SerialPort::new(&mut adapter, rxd, txd, baud);
        let mut received = received.clone();
        adapter.spawn(|_| async move {
            loop {
                let frame = port.receive().await;
                received.with(|frames| frames.push(frame));
            }
        });
    }

    let printed = sim.state(Vec::<u8>::new());
    if args.swio {
        let swio = pin(part, swio_pad(listing, chip)?)?;
        let mut probe = sim.component_build("probe", None).on(rails);
        let mut terminal = Terminal::new(&mut probe, swio);
        let mut printed = printed.clone();
        probe.spawn(|_| async move {
            loop {
                let text = terminal.receive().await;
                printed.with(|printed| printed.extend(text));
            }
        });
    }

    // The time the part's core has reached.
    let now = |sim: &Sim| sim.cpu(cpu).local_time();
    let end = now(&sim) + args.duration;
    let mut out = std::io::stdout().lock();
    let mut framing_errors = 0;
    // Whether the output so far ends in the middle of a line.
    let mut open_line = false;
    let stopped = loop {
        let until = (now(&sim) + SLICE).min(end);
        let stopped = sim.run_until(until);
        for frame in sim.with_state(&received, std::mem::take) {
            framing_errors += usize::from(frame.framing_error);
            let _ = out.write_all(&[frame.byte]);
            open_line = frame.byte != b'\n';
        }
        let text = sim.with_state(&printed, std::mem::take);
        let _ = out.write_all(&text);
        open_line = text.last().map_or(open_line, |&last| last != b'\n');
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
        microsim::vcd::write(&mut vcd, sim.nets(), &traced, now(&sim))
            .expect("writing to a String does not fail");
        std::fs::write(path, vcd).map_err(|error| format!("{}: {error}", path.display()))?;
    }
    if framing_errors > 0 {
        eprintln!(
            "warning: {framing_errors} frames had framing errors. Is the baud rate {}?",
            args.uart.unwrap_or_default()
        );
    }

    let (cycles, seed) = (sim.cpu(cpu).cycles(), sim.seed());
    let when = format!("after {:.1} ({cycles} cycles, seed {seed})", now(&sim));
    match stopped {
        Ok(Stop::Halted) => eprintln!("halted {when}: nothing more can happen"),
        Ok(Stop::Deadline) => eprintln!("stopped at the time limit, {when}"),
        Ok(Stop::Requested) => eprintln!("stopped {when}"),
        Err(fault) => return Err(format!("{fault}, {when}")),
    }
    Ok(())
}

/// A seed that differs from run to run. std hashes with a key it chooses at
/// random for each map, so the hash of nothing under a new key will do.
fn new_seed() -> u64 {
    RandomState::new().build_hasher().finish()
}

/// The net of the pin called `name`.
fn pin(part: &Part, name: &str) -> Result<NetId, String> {
    part.pad(name).map_err(|error| error.to_string())
}

/// The nets of the pins to write to the VCD file: those named, or all.
fn traced_pins(part: &Part, names: &[String]) -> Result<Vec<NetId>, String> {
    if names.is_empty() {
        return Ok(part.pads().map(|(_, net)| net).collect());
    }
    names.iter().map(|name| pin(part, name)).collect()
}
