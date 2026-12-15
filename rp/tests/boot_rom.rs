//! The RP2040 running its real boot ROM.
//!
//! The ROM's image is not part of Microsim, so these tests are ignored by
//! default. They need `RP2040_BOOTROM` to name a 16 kB image of the ROM of
//! a B2 chip, such as Raspberry Pi's `b2.bin`, and then run with
//! `cargo test --workspace --no-fail-fast -- --include-ignored`.

use microsim_arm::mcu::Standalone;
use microsim_core::peripheral::Size;
use microsim_core::sim::Sim;
use microsim_core::sim::net::Drive;
use microsim_core::{Fault, FindingKind};
use microsim_parts::w25q16jv::{self, Part, Pins, Timing};
use microsim_rp::rp2040::{self, Config};

fn boot_rom() -> Vec<u8> {
    let path = std::env::var_os("RP2040_BOOTROM")
        .expect("RP2040_BOOTROM names an image of the RP2040's boot ROM");
    std::fs::read(&path).unwrap_or_else(|error| panic!("{}: {error}", path.display()))
}

/// A second stage for the ROM to find: the code, filled up to 252 bytes,
/// and its checksum.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.8.1.3.1: "The last four
/// bytes of the image loaded from flash" "are a CRC32 checksum of the
/// first 252 bytes", with the polynomial 0x04c11db7, no reflection, an
/// initial value of 0xffffffff and no final XOR, "as little-endian integer
/// at end of image".
fn second_stage(code: &[u8]) -> Vec<u8> {
    let mut image = code.to_vec();
    image.resize(252, 0);
    let mut crc = 0xFFFF_FFFFu32;
    for &byte in &image {
        crc ^= u32::from(byte) << 24;
        for _ in 0..8 {
            crc = if crc & 1 << 31 != 0 { crc << 1 ^ 0x04C1_1DB7 } else { crc << 1 };
        }
    }
    image.extend(crc.to_le_bytes());
    image
}

/// A second stage that does nothing: `b .`.
const WAITS: [u8; 2] = [0xFE, 0xE7];

/// An RP2040 with the real boot ROM on a board with a W25Q16JV that holds
/// `image`, wired as on a Raspberry Pi Pico.
///
/// The flash's DO, on SD1, floats while the flash is not selected or takes
/// in an instruction. The ROM reads it then all the same, with the chip
/// select and through the SSI, and ignores what it read. The board allows
/// that.
fn pico(image: &[u8]) -> Standalone {
    let mut sim = Sim::new();
    let nets = rp2040::PINS.map(|name| sim.add_net(name));
    let [clk, cs, di, r#do, wp, hold] = nets;
    let pins = Pins { cs, clk, di, r#do, wp, hold };
    w25q16jv::add(&mut sim, pins, Part::Iq, Timing::MAX_3V0, image);
    sim.allow_on(FindingKind::FloatingInput, r#do);
    let mut config = Config::new(&boot_rom());
    for (name, net) in rp2040::PINS.into_iter().zip(nets) {
        config = config.pin(name, net);
    }
    let id = rp2040::add_to(&mut sim, config).unwrap();
    Standalone { sim, id }
}

/// RP2040-datasheet build 4c5ccacb2c2f section 2.8.1: the boot sequence
/// begins by checking which processor it runs on, from the SIO's CPUID.
/// On core 0 the ROM then enables every clock, clears the NMI masks,
/// looks for the rescue flag in CHIP_RESET, takes the pads out of reset,
/// disables the inputs of the pads that the ADC shares, and finds no
/// magic number in the watchdog's scratch registers. It resets the QSPI
/// pins and the timer, finds that it is not on an FPGA, and reads the
/// flash's chip select pin: "Check if SPI CS pin is tied low (“bootrom
/// button”), and skip flash boot if so." The pad pulls the pin up, so the
/// ROM goes on to the flash: "Copy 256 bytes from SPI to internal SRAM
/// (SRAM5) and check for valid CRC32 checksum". With the checksum right it
/// flushes the XIP cache, which has no model yet, before it would run
/// what it loaded.
#[test]
#[ignore = "needs the RP2040's boot ROM"]
fn the_boot_rom_loads_the_second_stage_from_the_flash() {
    let image = second_stage(&WAITS);
    let mut chip = pico(&image);
    let register = Some("FLUSH".into());
    assert_eq!(
        chip.run(200_000),
        Err(Fault::NoModel { peripheral: "XIP_CTRL".into(), register, offset: 4 })
    );
    // The last 256 bytes of the SRAM.
    let loaded: Vec<u8> =
        (0..256).map(|byte| chip.read(0x2004_1F00 + byte, Size::Byte).unwrap() as u8).collect();
    assert_eq!(loaded, image);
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
