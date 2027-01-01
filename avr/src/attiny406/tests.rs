//! The ATtiny406's parts, memories and vectors, what it has other than the
//! ATtiny806, and the erratum of its port multiplexer. The test bench writes
//! the registers, as the program would.

use microsim_asm::avr_asm;
use microsim_core::ComponentFault;
use microsim_core::param::Param;

use super::*;
use crate::xt::testing::{Bench, assert_fault};

const PORTMUX_CTRLC: u32 = 0x202;
const PORTA_DIR: u32 = 0x400;
const PORTB_DIR: u32 = 0x420;
const PORTC_DIR: u32 = 0x440;
const TCA0_CTRLB: u32 = 0xA01;
const TCA0_CTRLC: u32 = 0xA02;
const TCA0_CTRLD: u32 = 0xA03;

/// `rjmp .-2`.
const IDLE: &[u8] = avr_asm!(mcu = "attiny406", "rjmp .-2");

/// An idle chip after `writes`.
fn bench(writes: &[(u32, u8)]) -> Bench {
    let mut mcu = Bench::with(Config::new(device()).params(Param::Typical).skip_start_up(), IDLE);
    for &(addr, value) in writes {
        mcu.put(addr, value).unwrap();
    }
    mcu.run_for(4);
    mcu
}

/// The levels of `pins`, whether high.
fn levels<const N: usize>(mcu: &Bench, pins: [&str; N]) -> [bool; N] {
    pins.map(|pin| mcu.level(pin).bit().unwrap())
}

/// The fault of writing `value` to `addr`, or soon after it.
fn fault_of(mcu: &mut Bench, addr: u32, value: u8) -> ComponentFault {
    match mcu.put(addr, value) {
        Err(fault) => fault,
        Ok(()) => mcu.fault(),
    }
}

/// DS40002318A section 35.1. Table 5-1: it has PB0 to PB5 and PC0 to PC3.
#[test]
fn every_ordering_code_is_a_part() {
    for name in ["ATtiny406-MN", "ATtiny406-MF", "ATtiny406-SN", "ATtiny406-SF"] {
        let device = Box::leak(Box::new(part(name).unwrap()));
        let mcu = Standalone::new(Config::new(device)).unwrap();
        for pin in ["PA7", "PB5", "PC3"] {
            assert!(mcu.pad(pin).is_ok(), "{name} {pin}");
        }
        for pin in ["PB6", "PC4"] {
            assert!(mcu.pad(pin).is_err(), "{name} {pin}");
        }
    }
    assert!(part("ATtiny406-SSN").is_err());
}

/// DS40002318A tables 6-1 to 6-3: 4 KB of flash, 256 bytes of SRAM from
/// 0x3F00 and 128 of EEPROM.
#[test]
fn the_memories_end_where_the_datasheet_says() {
    let program = avr_asm!(
        mcu = "attiny406",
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
        avr_asm!(mcu = "attiny406", "lds r16, 0x3EFF"),
        avr_asm!(mcu = "attiny406", "lds r16, 0x1480"),
        avr_asm!(mcu = "attiny406", "lds r16, 0x9000"),
    ] {
        let fault = Bench::with(config(), load).fault();
        assert!(matches!(fault, ComponentFault::BadDataAddress { .. }));
    }
}

/// TCA0 stands still in split mode with `outputs`, which are all high, on pins
/// that are outputs.
fn split(multiplexer: u8, outputs: u8) -> Bench {
    bench(&[
        (PORTA_DIR, 0xFF),
        (PORTB_DIR, 0xFF),
        (PORTC_DIR, 0xFF),
        (PORTMUX_CTRLC, multiplexer),
        (TCA0_CTRLD, 1),
        (TCA0_CTRLB, outputs),
        (TCA0_CTRLC, outputs),
    ])
}

/// DS40002318A section 15.3.3.
#[test]
fn portmux_has_a_bit_for_each_of_wo0_to_wo3() {
    let mut mcu = bench(&[(PORTMUX_CTRLC, 0xFF)]);
    assert_eq!(mcu.get(PORTMUX_CTRLC), 0x0F);
}

/// DS80000956C section 2.6.1: bit 0 "will shift the pin position for both WO0
/// and WO3", which are PB3 and PC3, and CTRLC\[5:3\] "are non-functional".
#[test]
fn the_bit_of_wo0_moves_wo3_too() {
    const PINS: [&str; 4] = ["PB0", "PA3", "PB3", "PC3"];
    assert_eq!(levels(&split(0, 0x11), PINS), [true, true, false, false]);
    assert_eq!(levels(&split(0b1000, 0x11), PINS), [true, true, false, false]);
    assert_eq!(levels(&split(0b0001, 0x11), PINS), [false, false, true, true]);
}

/// DS80000956C section 2.6.1: bit 1 moves WO4 with WO1, and bit 2 WO5 with WO2.
/// DS40002318A table 5-1 has no alternative pins for WO4 and WO5.
#[test]
fn the_bits_of_wo1_and_wo2_move_wo4_and_wo5_to_no_known_pin() {
    assert_eq!(levels(&split(0b010, 0x02), ["PB1", "PB4"]), [false, true]);
    assert_eq!(levels(&split(0b100, 0x04), ["PB2", "PB5"]), [false, true]);
    for (multiplexer, output) in [(0b010, 0x20), (0b100, 0x40)] {
        let mut mcu = split(multiplexer, 0);
        let fault = fault_of(&mut mcu, TCA0_CTRLB, output);
        assert_fault(
            &fault,
            "PORTA",
            "an output on an alternative pin that the datasheet does not give",
        );
    }
}

/// DS40002318A table 7-2: the program address of USART0_DRE is 0x17. The table
/// gives it the number 28. The ATDF and Microchip's simulator have the vector
/// at the address.
#[test]
fn the_vectors_go_by_their_addresses() {
    let program = avr_asm!(
        mcu = "attiny406",
        "
            rjmp 1f
        .org 2 * 0x17
            rjmp 2f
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

/// DS80000956C chapter 1: the revisions B and C. DS40002318A section 7.3.2.1:
/// they read as 0x01 and 0x02.
#[test]
fn the_silicon_is_revision_b_or_c() {
    for (revision, read) in [("B", 1), ("C", 2)] {
        let config = Config::new(device()).revision(revision).unwrap().skip_start_up();
        assert_eq!(Bench::with(config, IDLE).get(0xF01), read);
    }
}

/// DS40002318A table 7-1 and section 23.4: AC0 is at 0x0670, not where the
/// ATtiny806 has it, and USART0 has no CTRLD. There is no DAC, TCD or crystal.
#[test]
fn a_register_that_only_other_chips_have_faults() {
    for addr in [0x7C, 0x184, 0x185, 0x18B, 0x680, 0x80A, 0xA80] {
        let fault = bench(&[]).put(addr, 0).unwrap_err();
        assert_eq!(fault, ComponentFault::BadDataAddress { addr });
    }
    assert_eq!(bench(&[(0x670, 0x06)]).get(0x670), 0x06);
}

/// DS40002318A section 15.3.2: CTRLB has a bit for the SPI and one for the
/// USART.
#[test]
fn portmux_has_no_bit_for_the_twi() {
    assert_eq!(bench(&[(0x201, 0xFF)]).get(0x201), 0x05);
}
