//! The RP2040 running its real boot ROM.
//!
//! The ROM's image is not part of Microsim, so these tests are ignored by
//! default. They need `RP2040_BOOTROM` to name a 16 kB image of the ROM of
//! a B2 chip, such as Raspberry Pi's `b2.bin`, and then run with
//! `cargo test --workspace --no-fail-fast -- --include-ignored`.

use microsim_core::Fault;
use microsim_rp::rp2040;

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
/// flash's chip select pin, which a held BOOTSEL button pulls low.
#[test]
#[ignore = "needs the RP2040's boot ROM"]
fn the_boot_rom_runs_until_it_reads_the_chip_select_pin() {
    let mut chip = rp2040::standalone(&boot_rom()).unwrap();
    let register = Some("GPIO_HI_IN".into());
    assert_eq!(
        chip.run(1_000_000),
        Err(Fault::NoModel { peripheral: "SIO".into(), register, offset: 8 })
    );
}
