//! The ATtiny426's parts, memories and vectors.

use microsim_asm::avr_asm;
use microsim_core::ComponentFault;

use super::*;
use crate::xt::testing::Bench;

/// DS40002311B section 35. Table 3-1: it has PB0 to PB5 and PC0 to PC3.
#[test]
fn every_ordering_code_is_a_part() {
    for name in [
        "ATtiny426-MU",
        "ATtiny426-MF",
        "ATtiny426-SU",
        "ATtiny426-SF",
        "ATtiny426-XU",
        "ATtiny426-XF",
    ] {
        let device = Box::leak(Box::new(part(name).unwrap()));
        let mcu = Standalone::new(Config::new(device)).unwrap();
        for pin in ["PA7", "PB5", "PC3"] {
            assert!(mcu.pad(pin).is_ok(), "{name} {pin}");
        }
    }
    assert!(part("ATtiny426-SSU").is_err());
}

/// DS40002311B tables 7-1 to 7-3: 4 KB of flash, 512 bytes of SRAM from 0x3e00
/// and 128 bytes of EEPROM.
#[test]
fn the_memories_end_where_the_datasheet_says() {
    let program = avr_asm!(
        mcu = "attiny426",
        "
            ldi r16, 0x12
            sts 0x3e00, r16
            lds r17, 0x3e00
            lds r18, 0x147f
            lds r19, 0x8fff
            rjmp .-2
        "
    );
    let config = || Config::new(device()).skip_start_up();
    let mut mcu = Bench::with(config(), program);
    mcu.halt();
    assert_eq!([mcu.r(17), mcu.r(18), mcu.r(19)], [0x12, 0xFF, 0xFF]);
    for load in [
        avr_asm!(mcu = "attiny426", "lds r16, 0x3dff"),
        avr_asm!(mcu = "attiny426", "lds r16, 0x1480"),
        avr_asm!(mcu = "attiny426", "lds r16, 0x9000"),
    ] {
        let fault = Bench::with(config(), load).fault();
        assert!(matches!(fault, ComponentFault::BadDataAddress { .. }));
    }
}

/// DS40002311B table 8-3: a vector is one word, and that of NVMCTRL is at 0x1D.
#[test]
fn the_vectors_are_one_word_each() {
    let program = avr_asm!(
        mcu = "attiny426",
        "
            rjmp 1f
        .org 2 * 29
            rjmp 2f
        1:
            clr r20
            ldi r16, 0x9D
            out 0x34, r16       ; CPU.CCP: SPM
            ldi r16, 0x04
            sts 0x1000, r16     ; NVMCTRL.CTRLA: PBC
            ldi r16, 0x01
            sts 0x1003, r16     ; NVMCTRL.INTCTRL: EEREADY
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
