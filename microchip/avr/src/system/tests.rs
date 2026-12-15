//! MCUSR, DS40002061B section 11.9.1.

use super::*;
use crate::atmega328p;
use crate::mega::{Config, Standalone};

/// A chip as shipped, as after a power-on reset.
fn chip() -> Standalone {
    Standalone::new(Config::new(atmega328p::device())).unwrap()
}

fn mcusr(mcu: &mut Standalone) -> u32 {
    mcu.read(u32::from(MCUSR), Size::Byte).unwrap()
}

fn write_mcusr(mcu: &mut Standalone, value: u32) -> Result<(), Fault> {
    mcu.write(u32::from(MCUSR), Size::Byte, value)
}

/// A chip starts with a power-on reset: PORF "is set if a Power-on Reset
/// occurs".
#[test]
fn a_chip_starts_with_porf_set() {
    assert_eq!(mcusr(&mut chip()), 0b0001);
}

/// EXTRF "is set if an External Reset occurs". The other flags stay: PORF
/// "is reset only by writing a logic zero to the flag".
#[test]
fn an_external_reset_sets_extrf_and_keeps_the_other_flags() {
    let mut mcu = chip();
    assert_eq!(mcu.reset(Reset::External), Ok(()));
    assert_eq!(mcusr(&mut mcu), 0b0011);
    assert_eq!(write_mcusr(&mut mcu, 0), Ok(()));
    assert_eq!(mcu.reset(Reset::External), Ok(()));
    assert_eq!(mcusr(&mut mcu), 0b0010);
}

/// EXTRF, BORF and WDRF are each "reset by a Power-on Reset", and PORF set.
#[test]
fn a_power_on_reset_sets_porf_and_clears_the_other_flags() {
    let mut mcu = chip();
    assert_eq!(mcu.reset(Reset::External), Ok(()));
    assert_eq!(write_mcusr(&mut mcu, 0b0010), Ok(()));
    assert_eq!(mcu.reset(Reset::PowerOn), Ok(()));
    assert_eq!(mcusr(&mut mcu), 0b0001);
}

/// Each flag is cleared by writing a zero to it. Writing a one to a flag
/// that is set keeps it, as clearing one flag by reading, changing and
/// writing MCUSR does.
#[test]
fn a_flag_is_cleared_by_writing_a_zero() {
    let mut mcu = chip();
    assert_eq!(mcu.reset(Reset::External), Ok(()));
    assert_eq!(write_mcusr(&mut mcu, 0b0010), Ok(()));
    assert_eq!(mcusr(&mut mcu), 0b0010);
    assert_eq!(write_mcusr(&mut mcu, 0), Ok(()));
    assert_eq!(mcusr(&mut mcu), 0);
}

/// The datasheet says how a flag is cleared, not what writing a one to a
/// clear flag does.
#[test]
fn writing_a_one_to_a_clear_flag_is_undefined() {
    let mut mcu = chip();
    let fault = Fault::Undefined { what: "writing a one to a clear reset flag in MCUSR" };
    assert_eq!(write_mcusr(&mut mcu, 0b0011), Err(fault));
    assert_eq!(mcusr(&mut mcu), 0b0001);
}

/// "Bit 7:4: Reserved ... will always read as zero."
#[test]
fn the_reserved_bits_read_as_zero() {
    let mut mcu = chip();
    assert_eq!(write_mcusr(&mut mcu, 0xF1), Ok(()));
    assert_eq!(mcusr(&mut mcu), 0b0001);
}
