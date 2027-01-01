//! The ATtiny404's parts and memories, and its alternative pins. The test bench
//! writes the registers, as the program would.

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
const IDLE: &[u8] = avr_asm!(mcu = "attiny404", "rjmp .-2");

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

/// DS40002318A section 35.1. Table 5-1: it has PB0 to PB3 and no port C.
#[test]
fn every_ordering_code_is_a_part() {
    for name in ["ATtiny404-SSN", "ATtiny404-SSF"] {
        let device = Box::leak(Box::new(part(name).unwrap()));
        let mcu = Standalone::new(Config::new(device)).unwrap();
        for pin in ["PA7", "PB3"] {
            assert!(mcu.pad(pin).is_ok(), "{name} {pin}");
        }
        for pin in ["PB4", "PC0"] {
            assert!(mcu.pad(pin).is_err(), "{name} {pin}");
        }
    }
    assert!(part("ATtiny404-MN").is_err());
}

/// DS40002318A tables 6-1 to 6-3: 4 KB of flash, 256 bytes of SRAM from
/// 0x3F00 and 128 of EEPROM.
#[test]
fn the_memories_end_where_the_datasheet_says() {
    let program = avr_asm!(
        mcu = "attiny404",
        "
            ldi r16, 0x12
            sts 0x3F00, r16
            lds r17, 0x3F00
            lds r18, 0x147F
            lds r19, 0x8FFF
            rjmp .-2
        "
    );
    let config = || Config::new(device()).skip_start_up();
    let mut mcu = Bench::with(config(), program);
    mcu.halt();
    assert_eq!([mcu.r(17), mcu.r(18), mcu.r(19)], [0x12, 0xFF, 0xFF]);
    for load in [
        avr_asm!(mcu = "attiny404", "lds r16, 0x3EFF"),
        avr_asm!(mcu = "attiny404", "lds r16, 0x1480"),
        avr_asm!(mcu = "attiny404", "lds r16, 0x9000"),
    ] {
        let fault = Bench::with(config(), load).fault();
        assert!(matches!(fault, ComponentFault::BadDataAddress { .. }));
    }
}

/// DS40002318A table 5-1 and its note 4: the alternative pins for MISO and MOSI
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
