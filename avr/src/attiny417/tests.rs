//! The ATtiny417's parts and memories.

use microsim_asm::avr_asm;

use super::*;
use crate::xt::testing::Bench;

/// DS40002288A section 38.1. Table 5-1: it has PB0 to PB7 and PC0 to PC5.
#[test]
fn every_ordering_code_is_a_part() {
    for name in ["ATtiny417-MN", "ATtiny417-MF"] {
        let device = Box::leak(Box::new(part(name).unwrap()));
        let mcu = Standalone::new(Config::new(device)).unwrap();
        for pin in ["PA7", "PB7", "PC5"] {
            assert!(mcu.pad(pin).is_ok(), "{name} {pin}");
        }
    }
    assert!(part("ATtiny417-SN").is_err());
}

/// DS40002288A tables 6-1 and 6-2: 4 KB of flash and 256 bytes of SRAM, from
/// 0x3F00.
#[test]
fn the_memories_end_where_the_datasheet_says() {
    let program = avr_asm!(
        mcu = "attiny417",
        "
            ldi r16, 0x12
            sts 0x3F00, r16
            lds r17, 0x3F00
            lds r18, 0x8FFF
            rjmp .-2
        "
    );
    let config = || Config::new(device()).skip_start_up();
    let mut mcu = Bench::with(config(), program);
    mcu.halt();
    assert_eq!([mcu.r(17), mcu.r(18)], [0x12, 0xFF]);
    for load in [
        avr_asm!(mcu = "attiny417", "lds r16, 0x3EFF"),
        avr_asm!(mcu = "attiny417", "lds r16, 0x9000"),
    ] {
        let fault = Bench::with(config(), load).fault();
        assert!(matches!(fault, microsim_core::ComponentFault::BadDataAddress { .. }));
    }
}
