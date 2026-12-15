//! The RP2040 running its real boot ROM.
//!
//! The ROM's image is not part of Microsim, so these tests are ignored by
//! default. They need `RP2040_BOOTROM` to name a 16 kB image of the ROM of
//! a B2 chip, such as Raspberry Pi's `b2.bin`, and then run with
//! `cargo test --workspace --no-fail-fast -- --include-ignored`.

use microsim_arm::mcu::Standalone;
use microsim_core::Fault;
use microsim_core::sim::Sim;
use microsim_core::sim::net::Drive;
use microsim_rp::rp2040::{self, Config};

fn boot_rom() -> Vec<u8> {
    let path = std::env::var_os("RP2040_BOOTROM")
        .expect("RP2040_BOOTROM names an image of the RP2040's boot ROM");
    std::fs::read(&path).unwrap_or_else(|error| panic!("{}: {error}", path.display()))
}

/// How far the boot ROM gets: to the first register that has no model.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.8.1: the boot sequence
/// begins by checking which processor it runs on, from the SIO's CPUID.
/// On core 0 the ROM then enables every clock, clears the NMI masks,
/// looks for the rescue flag in CHIP_RESET, takes the pads out of reset,
/// disables the inputs of the pads that the ADC shares, and finds no
/// magic number in the watchdog's scratch registers. It resets the QSPI
/// pins and the timer, finds that it is not on an FPGA, and reads the
/// flash's chip select pin: "Check if SPI CS pin is tied low (“bootrom
/// button”), and skip flash boot if so." The pad pulls the pin up, so the
/// ROM goes on to the flash, and first gives the pins the XIP function,
/// which connects them to the SSI.
#[test]
#[ignore = "needs the RP2040's boot ROM"]
fn the_boot_rom_finds_the_chip_select_high_and_turns_to_the_flash() {
    let mut chip = rp2040::standalone(Config::new(&boot_rom())).unwrap();
    let what = "the XIP function of a pin";
    assert_eq!(
        chip.run(1_000_000),
        Err(Fault::UnmodelledIn { peripheral: "IO_QSPI".into(), what })
    );
}

/// Section 2.8.1: with the chip select tied low, the ROM skips the flash
/// and turns to USB boot, which begins at the ring oscillator.
#[test]
#[ignore = "needs the RP2040's boot ROM"]
fn the_boot_rom_skips_the_flash_while_the_chip_select_is_held_low() {
    let mut sim = Sim::new();
    let chip_select = sim.add_net("QSPI_SS");
    let button = sim.add_driver(chip_select);
    sim.drive(button, Drive::Low);
    let config = Config::new(&boot_rom()).pin("QSPI_SS", chip_select);
    let id = rp2040::add_to(&mut sim, config).unwrap();
    let mut chip = Standalone { sim, id };
    let register = Some("CTRL".into());
    assert_eq!(
        chip.run(1_000_000),
        Err(Fault::NoModel { peripheral: "ROSC".into(), register, offset: 0 })
    );
}
