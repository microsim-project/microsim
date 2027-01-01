//! Tests of AFIO against the CH32V003 Reference Manual V1.9 ("RM").

use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::Time;
use microsim_core::sim::net::Level;

use crate::testing::*;

const APB2PRSTR: u32 = 0x4002_100C;

/// RM section 7.3.2.1: the remap fields can be read and written.
#[test]
fn the_remap_fields_read_back() {
    let mut mcu = chip();
    assert_eq!(read(&mut mcu, AFIO_PCFR1), 0);
    let remaps = [0, 1, 2, 6, 7, 8, 9, 17, 18, 21, 22, 23];
    for bit in remaps {
        set(&mut mcu, AFIO_PCFR1, 1 << bit);
        assert_eq!(read(&mut mcu, AFIO_PCFR1), 1 << bit);
    }
}

/// RM section 7.3.2.1: SWCFG has 0xx for the debug interface and 100 for none,
/// and "Others: Invalid". Bits 3 to 5, 10 to 14, 16, 19, 20 and 27 to 31 are
/// reserved.
#[test]
fn invalid_and_reserved_values_of_pcfr1_are_refused() {
    let mut mcu = chip();
    for swcfg in 0..=0b100 {
        set(&mut mcu, AFIO_PCFR1, swcfg << 24);
    }
    for swcfg in 0b101..=0b111 {
        refused(&mut mcu, AFIO_PCFR1, swcfg << 24, "invalid SWCFG");
    }
    for bit in [3, 4, 5, 10, 11, 12, 13, 14, 16, 19, 20, 27, 28, 29, 30, 31] {
        refused(&mut mcu, AFIO_PCFR1, 1 << bit, "reserved bit in AFIO_PCFR1");
    }
}

/// RM section 7.3.2.2: two bits for each of eight lines, 00 for port A, 10 for
/// port C and 11 for port D.
#[test]
fn exticr_takes_the_ports_that_the_chip_has() {
    let mut mcu = chip();
    set(&mut mcu, AFIO_EXTICR, 0b11_10_00_11_10_00_11_10);
    assert_eq!(read(&mut mcu, AFIO_EXTICR), 0b11_10_00_11_10_00_11_10);
    refused(&mut mcu, AFIO_EXTICR, 0b01 << 14, "port B");
    refused(&mut mcu, AFIO_EXTICR, 1 << 16, "reserved bit in AFIO_EXTICR");
}

/// RM section 7.3.2: the registers "must be operated as words", and there is
/// none at 0x00.
#[test]
fn other_accesses_to_afio_are_refused() {
    let mut mcu = chip();
    assert!(mcu.read(AFIO_PCFR1, Size::Half).is_err());
    refused(&mut mcu, 0x4001_0000, 0, "AFIO");
}

/// RM section 3.4.4: AFIORST resets AFIO, which gives PD1 back to the debug
/// interface. So does a reset of the chip.
#[test]
fn a_reset_of_afio_gives_pd1_back_to_the_debug_interface() {
    for of_chip in [false, true] {
        let mut mcu = chip();
        set(&mut mcu, AFIO_PCFR1, 0b100 << 24);
        pins_set_up(&mut mcu, GPIOD, &[1], 0b0001);
        assert_eq!(level(&mcu, "PD1"), Level::Low);
        if of_chip {
            mcu.reset(Reset::Software).unwrap();
            wait(&mut mcu, Time::from_ms(20));
            ports_enable(&mut mcu);
        } else {
            set(&mut mcu, APB2PRSTR, 1);
            set(&mut mcu, APB2PRSTR, 0);
            wait(&mut mcu, Time::from_us(1));
        }
        assert_eq!(read(&mut mcu, AFIO_PCFR1), 0);
        // The port still has it as an output if it was not reset too.
        let expected = if of_chip { Level::Floating } else { Level::Unknown };
        assert_eq!(level(&mcu, "PD1"), expected);
    }
}
