//! The ATtiny414's parts, and its alternative pins. The test bench writes the
//! registers, as the program would.

use microsim_asm::avr_asm;
use microsim_core::ComponentFault;
use microsim_core::param::Param;

use super::*;
use crate::xt::testing::{Bench, assert_fault};

const PORTMUX_CTRLB: u32 = 0x201;
const PORTA_DIR: u32 = 0x400;
const SPI0_CTRLA: u32 = 0x820;
const SPI0_CTRLB: u32 = 0x821;

/// `rjmp .-2`.
const IDLE: &[u8] = avr_asm!(mcu = "attiny414", "rjmp .-2");

/// An idle chip after `writes`.
fn bench(writes: &[(u32, u8)]) -> Bench {
    let mut mcu = Bench::with(Config::new(device()).params(Param::Typical).skip_start_up(), IDLE);
    for &(addr, value) in writes {
        mcu.put(addr, value).unwrap();
    }
    mcu.run_for(4);
    mcu
}

/// The fault of writing `value` to `addr`, or soon after it.
fn fault_of(mcu: &mut Bench, addr: u32, value: u8) -> ComponentFault {
    match mcu.put(addr, value) {
        Err(fault) => fault,
        Ok(()) => mcu.fault(),
    }
}

/// DS40002287A section 37.1. Table 5-1: it has PB0 to PB3 and no port C.
#[test]
fn every_ordering_code_is_a_part() {
    for name in ["ATtiny414-SSN", "ATtiny414-SSF"] {
        let device = Box::leak(Box::new(part(name).unwrap()));
        let mcu = Standalone::new(Config::new(device)).unwrap();
        for pin in ["PA7", "PB3"] {
            assert!(mcu.pad(pin).is_ok(), "{name} {pin}");
        }
        for pin in ["PB4", "PC0"] {
            assert!(mcu.pad(pin).is_err(), "{name} {pin}");
        }
    }
    assert!(part("ATtiny414-MN").is_err());
}

/// DS40002287A table 5-1 and its note 4: the alternative pins for MISO and MOSI
/// are PA7 and PA6. There is none for SCK, which a master drives.
#[test]
fn a_master_faults_on_the_alternative_pins_of_the_spi() {
    bench(&[(PORTA_DIR, 0x1A), (SPI0_CTRLB, 0x04), (SPI0_CTRLA, 0x21)]).run_for(100);
    let mut mcu = bench(&[(PORTMUX_CTRLB, 0x04)]);
    let fault = fault_of(&mut mcu, SPI0_CTRLA, 0x21);
    assert_fault(
        &fault,
        "PORTA",
        "an output on an alternative pin that the datasheet does not give",
    );
}
