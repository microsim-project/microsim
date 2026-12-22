//! Run the blink test firmware and write the LED pin as a waveform.
//!
//!     cargo run --example blink_vcd -- blink.vcd
//!     gtkwave blink.vcd        (or: surfer blink.vcd)

#![expect(clippy::print_stdout, reason = "an example is a frontend, and tells what it wrote")]

use microsim_avr::atmega328p::{Config, Standalone, device};
use microsim_core::chip::oscillator::{Pins, add_crystal};
use microsim_core::sim::Time;
use microsim_core::sim::net::Crystal;
use microsim_core::units::{Capacitance, Frequency};
use microsim_loader::{EM_AVR, parse_elf};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let output = std::env::args().nth(1).unwrap_or_else(|| "blink.vcd".into());
    let firmware = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/firmware/blink-sleep.elf");

    // A 16 MHz crystal on the full swing oscillator, undivided.
    let config = Config::new(device()).fuse("CKSEL", 0b0111).unprogram("CKDIV8");
    let mut mcu = Standalone::new(config).unwrap();
    let pins = Pins { input: mcu.pin("PB6")?, output: mcu.pin("PB7")?, ground: mcu.rails.gnd };
    let crystal = Crystal::new(Frequency::from_mhz(16));
    let mut y1 = mcu.sim.build_component("Y1", None);
    add_crystal(&mut y1, pins, crystal, Capacitance::from_pf(22));
    mcu.load(&parse_elf(&std::fs::read(firmware)?, EM_AVR)?)?;
    mcu.run_until(Time::from_secs(10))?;

    let led = mcu.pin("PB5").expect("PB5 exists");
    let mut vcd = String::new();
    microsim_core::vcd::write(&mut vcd, mcu.nets(), &[led], mcu.now())?;
    std::fs::write(&output, vcd)?;

    println!("simulated {} ({} CPU cycles)", mcu.now(), mcu.cycles());
    println!(
        "PB5 changed {} times; waveform written to {output}",
        mcu.nets().history(led).len() - 1
    );
    Ok(())
}
