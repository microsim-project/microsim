//! Tests of VREFBUF on the STM32U545, against RM0456 rev 7 chapter 36.

use super::*;
use crate::rcc::u5::tests::{chip, refusal_of};
use crate::stm32u545::Standalone;

const VREFBUF: u32 = 0x4600_7400;
const APB3ENR: u32 = 0x4602_0CA8;
const APB3RSTR: u32 = 0x4602_0C80;
const VREFEN: u32 = 1 << 20;

fn clocked() -> Standalone {
    let mut mcu = chip();
    mcu.write(APB3ENR, Size::Word, VREFEN).unwrap();
    mcu
}

fn csr(mcu: &mut Standalone) -> u32 {
    mcu.read(VREFBUF, Size::Word).unwrap()
}

/// Section 36.5.1: HIZ is set after a reset, and VRS can be written with ENVR
/// clear. VRR is read-only.
#[test]
fn the_buffer_is_off_after_a_reset() {
    let mut mcu = clocked();
    assert_eq!(csr(&mut mcu), 0b10);
    for vrs in 0..4 {
        mcu.write(VREFBUF, Size::Word, vrs << 4 | VRR | HIZ).unwrap();
        assert_eq!(csr(&mut mcu), vrs << 4 | HIZ);
    }
    mcu.write(APB3RSTR, Size::Word, VREFEN).unwrap();
    mcu.write(APB3RSTR, Size::Word, 0).unwrap();
    assert_eq!(csr(&mut mcu), HIZ);
}

/// DS14216 rev 5 section 3.27: "The VREF+ pin is double-bonded with VDDA on
/// some packages. In these packages the internal voltage reference buffer is
/// not available." The LQFP64 is one (figure 11).
#[test]
fn the_buffer_is_not_available_on_the_package() {
    let buffer = "the voltage reference buffer (VREFBUF_CSR ENVR), which the package does not \
                  have, as VREF+ is on the pin of VDDA";
    let ground = "pulling VREF+ to ground (VREFBUF_CSR HIZ clear), which is on the pin of VDDA";
    let reserved = "setting a reserved bit of VREFBUF_CSR";
    let trim = "the trimming of the voltage reference buffer (VREFBUF_CCR)";
    let narrow = "an access to VREFBUF narrower than a word";
    let mut mcu = clocked();
    for (value, what) in [
        (0b01, buffer),
        (0b11, buffer),
        (0b00, ground),
        (1 << 2 | HIZ, reserved),
        (0b100 << 4 | HIZ, reserved),
    ] {
        assert_eq!(mcu.write(VREFBUF, Size::Word, value), refusal_of("VREFBUF", what));
    }
    assert_eq!(mcu.read(VREFBUF + CCR, Size::Word), refusal_of("VREFBUF", trim));
    assert_eq!(mcu.write(VREFBUF + CCR, Size::Word, 0), refusal_of("VREFBUF", trim));
    assert_eq!(mcu.read(VREFBUF, Size::Half), refusal_of("VREFBUF", narrow));
    assert!(mcu.read(VREFBUF + 8, Size::Word).is_err());
    let clock = "VREFBUF with its clock disabled in RCC_APB3ENR";
    mcu.write(APB3ENR, Size::Word, 0).unwrap();
    assert_eq!(mcu.read(VREFBUF, Size::Word), refusal_of("VREFBUF", clock));
}
