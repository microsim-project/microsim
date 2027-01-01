//! The ATtiny1607's parts, memories and vectors.

use microsim_asm::avr_asm;
use microsim_core::ComponentFault;

use super::*;
use crate::xt::testing::Bench;

/// DS40002312A section 35.1. Table 5-1: it has PB0 to PB7 and PC0 to PC5.
#[test]
fn every_ordering_code_is_a_part() {
    for name in ["ATtiny1607-MN", "ATtiny1607-MF"] {
        let device = Box::leak(Box::new(part(name).unwrap()));
        let mcu = Standalone::new(Config::new(device)).unwrap();
        for pin in ["PA7", "PB7", "PC5"] {
            assert!(mcu.pad(pin).is_ok(), "{name} {pin}");
        }
    }
    assert!(part("ATtiny1607-SN").is_err());
}

/// DS40002312A tables 6-1 to 6-3: 16 KB of flash, 1 KB of SRAM from
/// 0x3C00 and 256 bytes of EEPROM.
#[test]
fn the_memories_end_where_the_datasheet_says() {
    let program = avr_asm!(
        mcu = "attiny1607",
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
        avr_asm!(mcu = "attiny1607", "lds r16, 0x3BFF"),
        avr_asm!(mcu = "attiny1607", "lds r16, 0x1500"),
        avr_asm!(mcu = "attiny1607", "lds r16, 0xC000"),
    ] {
        let fault = Bench::with(config(), load).fault();
        assert!(matches!(fault, ComponentFault::BadDataAddress { .. }));
    }
}

/// DS40002312A table 7-2: a vector is two words, and that of NVMCTRL is at
/// 0x3C.
#[test]
fn the_vectors_are_two_words_each() {
    let program = avr_asm!(
        mcu = "attiny1607",
        "
            jmp 1f
        .org 4 * 28
            jmp 2f
        1:
            clr r20
            ldi r16, 0x20
            sts 0x805, r16      ; USART0.CTRLA: DREIE
            sei
            rjmp .-2
        2:
            inc r20
            rjmp .-2
        "
    );
    let mut mcu = Bench::with(Config::new(device()).skip_start_up(), program);
    mcu.run_for(100);
    assert_eq!(mcu.r(20), 1);
}
