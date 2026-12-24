//! MCUSR, DS40002061B section 11.9.1.

use microsim_core::Fault;

use super::*;
use crate::mega::{Config, Standalone};
use crate::testing::{Board, in_atmega328p, in_peripheral};
use crate::{atmega16u2, atmega32u4, atmega328p};

mod bods;
mod vectors;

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

/// A chip starts with a power-on reset, so PORF is set.
///
/// DS40002061B section 11.9.1: PORF "is set if a Power-on Reset occurs".
#[test]
fn a_chip_starts_with_porf_set() {
    assert_eq!(mcusr(&mut chip()), 0b0001);
}

/// An external reset sets EXTRF and keeps the other flags.
///
/// DS40002061B section 11.9.1: EXTRF "is set if an External Reset occurs",
/// and PORF "is reset only by writing a logic zero to the flag".
#[test]
fn an_external_reset_sets_extrf_and_keeps_the_other_flags() {
    let mut mcu = chip();
    assert_eq!(mcu.reset(Reset::External), Ok(()));
    assert_eq!(mcusr(&mut mcu), 0b0011);
    assert_eq!(write_mcusr(&mut mcu, 0), Ok(()));
    assert_eq!(mcu.reset(Reset::External), Ok(()));
    assert_eq!(mcusr(&mut mcu), 0b0010);
}

/// A reset by the watchdog sets WDRF and keeps the other flags.
///
/// DS40002061B section 11.9.1: WDRF "is set if a Watchdog System Reset
/// occurs", and EXTRF and PORF are not reset by it.
#[test]
fn a_watchdog_reset_sets_wdrf_and_keeps_the_other_flags() {
    let mut mcu = chip();
    assert_eq!(mcu.reset(Reset::External), Ok(()));
    assert_eq!(mcu.reset(Reset::Watchdog), Ok(()));
    assert_eq!(mcusr(&mut mcu), 0b1011);
    assert_eq!(write_mcusr(&mut mcu, 0b0011), Ok(()));
    assert_eq!(mcusr(&mut mcu), 0b0011);
}

/// A power-on reset sets PORF and clears the other flags.
///
/// DS40002061B section 11.9.1: EXTRF, BORF and WDRF are each "reset by a
/// Power-on Reset".
#[test]
fn a_power_on_reset_sets_porf_and_clears_the_other_flags() {
    let mut mcu = chip();
    assert_eq!(mcu.reset(Reset::External), Ok(()));
    assert_eq!(mcu.reset(Reset::Watchdog), Ok(()));
    assert_eq!(write_mcusr(&mut mcu, 0b1010), Ok(()));
    assert_eq!(mcu.reset(Reset::PowerOn), Ok(()));
    assert_eq!(mcusr(&mut mcu), 0b0001);
}

/// A flag is cleared by writing a zero to it, and kept by writing a one.
///
/// DS40002061B section 11.9.1: each flag is reset "by writing a logic zero
/// to the flag". Writing a one to a flag that is set keeps it, as clearing
/// one flag by reading, changing and writing MCUSR does.
#[test]
fn a_flag_is_cleared_by_writing_a_zero() {
    let mut mcu = chip();
    assert_eq!(mcu.reset(Reset::External), Ok(()));
    assert_eq!(write_mcusr(&mut mcu, 0b0010), Ok(()));
    assert_eq!(mcusr(&mut mcu), 0b0010);
    assert_eq!(write_mcusr(&mut mcu, 0), Ok(()));
    assert_eq!(mcusr(&mut mcu), 0);
}

/// USBRF is a flag on a chip with a USB controller, set by the USB bus's reset
/// and cleared by a power-on reset or a zero: Atmel-7799E section 10.5.1.
#[test]
fn a_reset_by_the_usb_bus_sets_usbrf_and_keeps_the_other_flags() {
    for device in [atmega32u4::device(), atmega16u2::device()] {
        let mut mcu = Board::new(device)
            .crystal(16_000_000)
            .unprogram("HWBE")
            .skip_start_up()
            .build()
            .unwrap();
        assert_eq!(mcu.reset(Reset::Usb), Ok(()));
        assert_eq!(mcusr(&mut mcu), 0b10_0001);
        assert_eq!(write_mcusr(&mut mcu, 0b10_0000), Ok(()));
        assert_eq!(mcusr(&mut mcu), 0b10_0000);
        assert_eq!(write_mcusr(&mut mcu, 0), Ok(()));
        assert_eq!(mcusr(&mut mcu), 0);
        assert!(write_mcusr(&mut mcu, 0b10_0000).is_err());
        assert_eq!(mcu.reset(Reset::Usb), Ok(()));
        assert_eq!(mcu.reset(Reset::PowerOn), Ok(()));
        assert_eq!(mcusr(&mut mcu), 0b0001);
    }
}

/// The ATmega328P has no USB controller.
#[test]
fn a_chip_without_usb_faults_on_a_reset_by_its_bus() {
    let what = "a reset by a cause that the chip does not have";
    let fault = in_atmega328p(in_peripheral("SYSTEM", PeripheralFault::Unmodelled { what }));
    assert_eq!(chip().reset(Reset::Usb), Err(fault));
}

/// Writing a one to a clear flag is undefined.
///
/// DS40002061B section 11.9.1 says how a flag is cleared, not what writing a
/// one to a clear flag does.
#[test]
fn writing_a_one_to_a_clear_flag_is_undefined() {
    let mut mcu = chip();
    let fault = PeripheralFault::Undefined { what: "writing a one to a clear reset flag in MCUSR" };
    let fault = in_atmega328p(in_peripheral("SYSTEM", fault));
    assert_eq!(write_mcusr(&mut mcu, 0b0011), Err(fault));
    assert_eq!(mcusr(&mut mcu), 0b0001);
}

/// The reserved bits read as zero, whatever is written to them.
///
/// DS40002061B section 11.9.1: bits 7:4 "will always read as zero".
#[test]
fn the_reserved_bits_read_as_zero() {
    let mut mcu = chip();
    assert_eq!(write_mcusr(&mut mcu, 0xF1), Ok(()));
    assert_eq!(mcusr(&mut mcu), 0b0001);
}

/// MCUCR's bit 7 is read-only on the ATmega328P, which has no JTAG
/// interface, and reads as zero.
///
/// DS40002061B section 10.11.2: bit 7 is "R", with an initial value of 0.
#[test]
fn mcucr_bit_7_reads_as_zero_on_the_atmega328p() {
    let mut mcu = chip();
    let mcucr = u32::from(MCUCR);
    for _ in 0..2 {
        assert_eq!(mcu.write(mcucr, Size::Byte, u32::from(MCUCR_JTD)), Ok(()));
    }
    assert_eq!(mcu.read(mcucr, Size::Byte), Ok(0));
}

/// A chip of `config`, after a power-on reset.
fn chip_of(config: Config) -> Standalone {
    Standalone::new(config).unwrap()
}

fn osccal(mcu: &mut Standalone) -> Result<u32, Fault> {
    mcu.read(u32::from(OSCCAL), Size::Byte)
}

/// DS40002061B section 9.12.1: "A pre-programmed calibration value is
/// automatically written to this register during chip reset". The value is
/// each chip's own: here the 0x83 of an ATmega2560 on an Elegoo Mega 2560
/// board.
#[test]
fn osccal_resets_to_the_calibration_byte() {
    let mut mcu = chip_of(Config::new(atmega328p::device()).calibration(0x83));
    assert_eq!(osccal(&mut mcu), Ok(0x83));
    assert_eq!(mcu.reset(Reset::External), Ok(()));
    assert_eq!(osccal(&mut mcu), Ok(0x83));
}

/// A chip given no calibration byte cannot say what OSCCAL holds.
#[test]
fn osccal_without_a_calibration_byte_faults() {
    let fault = in_peripheral("SYSTEM", PeripheralFault::Unmodelled { what: NO_CALIBRATION });
    assert_eq!(osccal(&mut chip()), Err(in_atmega328p(fault)));
}

/// Section 9.12.1: "The application software can write this register to
/// change the oscillator frequency", by how much the datasheet does not
/// say. Writing what it holds changes nothing, and any other value faults.
#[test]
fn a_write_that_changes_osccal_is_unmodelled() {
    let mut mcu = chip_of(Config::new(atmega328p::device()).calibration(0x83));
    assert_eq!(mcu.write(u32::from(OSCCAL), Size::Byte, 0x83), Ok(()));
    let what = "a write that changes the RC oscillator's calibration (OSCCAL)";
    let fault = in_peripheral("SYSTEM", PeripheralFault::Unmodelled { what });
    let write = mcu.write(u32::from(OSCCAL), Size::Byte, 0x84);
    assert_eq!(write, Err(in_atmega328p(fault)));
}
