//! The ATtiny212's parts and memories.

use microsim_asm::avr_asm;
use microsim_core::ComponentFault;

use super::*;
use crate::xt::testing::Bench;

/// DS40002287A section 37.1. Table 5-2: it has PA0 to PA3, PA6 and PA7.
#[test]
fn every_ordering_code_is_a_part() {
    for name in ["ATtiny212-SSN", "ATtiny212-SSF"] {
        let device = Box::leak(Box::new(part(name).unwrap()));
        let mcu = Standalone::new(Config::new(device)).unwrap();
        for pin in ["PA0", "PA3", "PA6", "PA7"] {
            assert!(mcu.pad(pin).is_ok(), "{name} {pin}");
        }
        for pin in ["PA4", "PA5", "PB0", "PC0"] {
            assert!(mcu.pad(pin).is_err(), "{name} {pin}");
        }
    }
    assert!(part("ATtiny212-MN").is_err());
}

/// DS40002287A tables 6-1 to 6-3: 2 KB of flash, 128 bytes of SRAM from
/// 0x3F80 and 64 of EEPROM.
#[test]
fn the_memories_end_where_the_datasheet_says() {
    let program = avr_asm!(
        mcu = "attiny212",
        "
            ldi r16, 0x12
            sts 0x3F80, r16
            lds r17, 0x3F80
            lds r18, 0x143F
            lds r19, 0x87FF
            rjmp .-2
        "
    );
    let config = || Config::new(device()).skip_start_up();
    let mut mcu = Bench::with(config(), program);
    mcu.halt();
    assert_eq!([mcu.r(17), mcu.r(18), mcu.r(19)], [0x12, 0xFF, 0xFF]);
    for load in [
        avr_asm!(mcu = "attiny212", "lds r16, 0x3F7F"),
        avr_asm!(mcu = "attiny212", "lds r16, 0x1440"),
        avr_asm!(mcu = "attiny212", "lds r16, 0x8800"),
    ] {
        let fault = Bench::with(config(), load).fault();
        assert!(matches!(fault, ComponentFault::BadDataAddress { .. }));
    }
}
