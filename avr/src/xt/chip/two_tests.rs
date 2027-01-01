//! What an ATtiny1627 as a whole does that the tinyAVR 1-series does not.
//! Section numbers are DS40002234B's.

use microsim_asm::avr_asm;
use microsim_core::param::Param;
use microsim_core::sim::net::Drive;
use microsim_core::sim::{Stop, Time};

use super::*;
use crate::attiny1627;
use crate::xt::testing::{Bench, SLEEPER, assert_fault, config_two};

/// Figure 7-1: SRAM is from 0x3800 to 0x3FFF, and flash from 0x8000 to 0xBFFF.
/// Table 7-6: the signature. DS80000902F has the revision E, 0x04 by section
/// 8.2.2's numbering.
#[test]
fn the_chip_has_its_memories_and_identity() {
    let mut mcu = Bench::two(avr_asm!(mcu = "attiny1627", "push r1\n in r28, 0x3D\n rjmp .-2"));
    mcu.halt();
    assert_eq!(mcu.r(28), 0xFE);
    assert_eq!([0x1100, 0x1101, 0x1102].map(|addr| mcu.get(addr)), [0x1E, 0x94, 0x28]);
    assert_eq!(mcu.get(0xBFFF), 0xFF);
    mcu.put(0x3800, 0x42).unwrap();
    assert_eq!(mcu.get(0x3800), 0x42);
    assert!(mcu.read(0x37FF, Size::Byte).is_err());
    assert!(mcu.read(0xC000, Size::Byte).is_err());
}

/// Sections 7.9.2.3 to 7.9.2.7: what production measured is different in every
/// chip.
#[test]
fn a_calibration_value_in_the_signature_row_faults() {
    let program = avr_asm!(mcu = "attiny1627", "lds r16, SIGROW_OSCCAL20M0\n rjmp .-2");
    assert_fault(&Bench::two(program).fault(), "SIGROW", "what production measured");
}

/// Section 7.8.2.4 and table 3-1: RSTPINCFG = 3 makes PB4 the RESET pin, which
/// has a pull-up. Section 13.5.1: EXTRF tells of it.
#[test]
fn the_other_reset_pin_resets_the_chip_if_the_fuse_says_so() {
    let program = avr_asm!(mcu = "attiny1627", "lds r18, RSTCTRL_RSTFR\n rjmp .-2");
    let config = Config::new(attiny1627::device()).params(Param::Typical);
    let config = config.fuse("SUT", 0).fuse("RSTPINCFG", 3);
    let mut mcu = Bench::with(config, program);
    mcu.pin_from("PB4", Drive::Low, Time::from_ms(1));
    mcu.pin_from("PB4", Drive::HighZ, Time::from_ms(2));
    assert_eq!(mcu.advance_to(Time::from_us(1500)), Ok(Stop::Deadline));
    assert!(mcu.chip.held_in_reset());
    assert_eq!(mcu.advance_to(Time::from_ms(3)), Ok(Stop::Deadline));
    assert_eq!(mcu.r(18), 0x05);
    // PA0 is still the UPDI pin.
    mcu.pin("PA0", Drive::Low);
    assert_fault(&mcu.fault(), "PORTA", "a low level on the UPDI pin");
}

/// Chapter 30: nothing reads or writes the ADC as if it were memory.
#[test]
fn the_adc_faults_by_name() {
    let mut mcu = Bench::two(SLEEPER);
    for addr in [0x600, 0x610] {
        let fault = mcu.put(addr, 1).unwrap_err();
        assert!(fault.to_string().contains("ADC0"), "{fault}");
    }
}

/// DS80000902F section 2.2.2: OSCLOCK = 1 makes the oscillator run
/// uncalibrated.
#[test]
fn a_chip_with_osclock_is_not_built() {
    let result = Standalone::new(config_two().fuse("OSCLOCK", 1));
    assert!(result.err().unwrap().to_string().contains("uncalibrated"));
}
