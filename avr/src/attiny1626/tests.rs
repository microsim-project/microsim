//! The ATtiny1626's parts, memories and vectors.

use microsim_asm::avr_asm;
use microsim_core::ComponentFault;

use super::*;
use crate::xt::testing::Bench;

/// DS40002234B section 35. Table 3-1: it has PB0 to PB5 and PC0 to PC3.
#[test]
fn every_ordering_code_is_a_part() {
    for name in [
        "ATtiny1626-MU",
        "ATtiny1626-MF",
        "ATtiny1626-SU",
        "ATtiny1626-SF",
        "ATtiny1626-XU",
        "ATtiny1626-XF",
    ] {
        let device = Box::leak(Box::new(part(name).unwrap()));
        let mcu = Standalone::new(Config::new(device)).unwrap();
        for pin in ["PA7", "PB5", "PC3"] {
            assert!(mcu.pad(pin).is_ok(), "{name} {pin}");
        }
    }
    assert!(part("ATtiny1626-SSU").is_err());
}

/// DS40002234B tables 7-1 to 7-3: 16 KB of flash, 2 KB of SRAM from
/// 0x3800 and 256 bytes of EEPROM.
#[test]
fn the_memories_end_where_the_datasheet_says() {
    let program = avr_asm!(
        mcu = "attiny1626",
        "
            ldi r16, 0x12
            sts 0x3800, r16
            lds r17, 0x3800
            lds r18, 0x14ff
            lds r19, 0xbfff
            rjmp .-2
        "
    );
    let config = || Config::new(device()).skip_start_up();
    let mut mcu = Bench::with(config(), program);
    mcu.halt();
    assert_eq!([mcu.r(17), mcu.r(18), mcu.r(19)], [0x12, 0xFF, 0xFF]);
    for load in [
        avr_asm!(mcu = "attiny1626", "lds r16, 0x37ff"),
        avr_asm!(mcu = "attiny1626", "lds r16, 0x1500"),
        avr_asm!(mcu = "attiny1626", "lds r16, 0xc000"),
    ] {
        let fault = Bench::with(config(), load).fault();
        assert!(matches!(fault, ComponentFault::BadDataAddress { .. }));
    }
}

/// DS40002234B table 8-3: a vector is two words, and that of NVMCTRL is at
/// 0x3A.
#[test]
fn the_vectors_are_two_words_each() {
    let program = avr_asm!(
        mcu = "attiny1626",
        "
            jmp 1f
        .org 4 * 29
            jmp 2f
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
