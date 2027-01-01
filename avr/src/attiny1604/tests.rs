//! The ATtiny1604's parts and memories.

use microsim_asm::avr_asm;
use microsim_core::ComponentFault;

use super::*;
use crate::xt::testing::Bench;

/// DS40002312A section 35.1. Table 5-1: it has PB0 to PB3 and no port C.
#[test]
fn every_ordering_code_is_a_part() {
    for name in ["ATtiny1604-SSN", "ATtiny1604-SSF"] {
        let device = Box::leak(Box::new(part(name).unwrap()));
        let mcu = Standalone::new(Config::new(device)).unwrap();
        for pin in ["PA7", "PB3"] {
            assert!(mcu.pad(pin).is_ok(), "{name} {pin}");
        }
        for pin in ["PB4", "PC0"] {
            assert!(mcu.pad(pin).is_err(), "{name} {pin}");
        }
    }
    assert!(part("ATtiny1604-SN").is_err());
}

/// DS40002312A tables 6-1 to 6-3: 16 KB of flash, 1 KB of SRAM from
/// 0x3C00 and 256 bytes of EEPROM.
#[test]
fn the_memories_end_where_the_datasheet_says() {
    let program = avr_asm!(
        mcu = "attiny1604",
        "
            ldi r16, 0x12
            sts 0x3C00, r16
            lds r17, 0x3C00
            lds r18, 0x14FF
            lds r19, 0xBFFF
            rjmp .-2
        "
    );
    let config = || Config::new(device()).skip_start_up();
    let mut mcu = Bench::with(config(), program);
    mcu.halt();
    assert_eq!([mcu.r(17), mcu.r(18), mcu.r(19)], [0x12, 0xFF, 0xFF]);
    for load in [
        avr_asm!(mcu = "attiny1604", "lds r16, 0x3BFF"),
        avr_asm!(mcu = "attiny1604", "lds r16, 0x1500"),
        avr_asm!(mcu = "attiny1604", "lds r16, 0xC000"),
    ] {
        let fault = Bench::with(config(), load).fault();
        assert!(matches!(fault, ComponentFault::BadDataAddress { .. }));
    }
}
