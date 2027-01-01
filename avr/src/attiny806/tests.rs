//! The ATtiny806's parts and memories.

use microsim_asm::avr_asm;
use microsim_core::ComponentFault;

use super::*;
use crate::xt::testing::Bench;

/// DS40002312A section 35.1. Table 5-1: it has PB0 to PB5 and PC0 to PC3.
#[test]
fn every_ordering_code_is_a_part() {
    for name in ["ATtiny806-MN", "ATtiny806-MF", "ATtiny806-SN", "ATtiny806-SF"] {
        let device = Box::leak(Box::new(part(name).unwrap()));
        let mcu = Standalone::new(Config::new(device)).unwrap();
        for pin in ["PA7", "PB5", "PC3"] {
            assert!(mcu.pad(pin).is_ok(), "{name} {pin}");
        }
        for pin in ["PB6", "PC4"] {
            assert!(mcu.pad(pin).is_err(), "{name} {pin}");
        }
    }
    assert!(part("ATtiny806-SSN").is_err());
}

/// DS40002312A tables 6-1 to 6-3: 8 KB of flash, 512 bytes of SRAM from
/// 0x3E00 and 128 of EEPROM.
#[test]
fn the_memories_end_where_the_datasheet_says() {
    let program = avr_asm!(
        mcu = "attiny806",
        "
            ldi r16, 0x12
            sts 0x3E00, r16
            lds r17, 0x3E00
            lds r18, 0x147F
            lds r19, 0x9FFF
            rjmp .-2
        "
    );
    let config = || Config::new(device()).skip_start_up();
    let mut mcu = Bench::with(config(), program);
    mcu.halt();
    assert_eq!([mcu.r(17), mcu.r(18), mcu.r(19)], [0x12, 0xFF, 0xFF]);
    for load in [
        avr_asm!(mcu = "attiny806", "lds r16, 0x3DFF"),
        avr_asm!(mcu = "attiny806", "lds r16, 0x1480"),
        avr_asm!(mcu = "attiny806", "lds r16, 0xA000"),
    ] {
        let fault = Bench::with(config(), load).fault();
        assert!(matches!(fault, ComponentFault::BadDataAddress { .. }));
    }
}
