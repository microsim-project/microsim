//! The power of parts of the radio, by ESP-IDF v5.5.2's `bb_reg.h`, `nrx_reg.h`
//! and `fe_reg.h`.

use microsim_core::peripheral::Size;

use crate::chip::{Bus, assert_refuses, idle};

const BBPD_CTRL: u32 = 0x6001_D054;
const NRXPD_CTRL: u32 = 0x6001_CCD4;
const GEN_CTRL: u32 = 0x6000_6090;
const TX_INTERP_CTRL: u32 = 0x6000_50F0;

#[test]
fn the_bits_that_force_parts_of_the_radio_on_or_off_read_back() {
    let mut mcu = idle();
    for (register, bits) in
        [(BBPD_CTRL, 0xF), (NRXPD_CTRL, 0xFF), (GEN_CTRL, 0x30), (TX_INTERP_CTRL, 0x600)]
    {
        for value in [bits, 0] {
            mcu.set(register, value);
            assert_eq!(mcu.get(register), value);
        }
        assert_refuses(mcu.try_set(register, bits + 0x1000), "the radio");
    }
}

/// esp-hal 1.2.2 does so with two of them.
#[test]
fn a_byte_of_their_registers_can_be_written() {
    let mut mcu = idle();
    mcu.set(TX_INTERP_CTRL, 0x600);
    mcu.write(TX_INTERP_CTRL + 1, Size::Byte, 2).unwrap();
    assert_eq!(mcu.get(TX_INTERP_CTRL), 0x200);
    mcu.write(NRXPD_CTRL, Size::Byte, 0xAA).unwrap();
    assert_eq!(mcu.get(NRXPD_CTRL), 0xAA);
}

#[test]
fn the_rest_of_the_radio_is_a_fault() {
    assert_refuses(idle().try_get(BBPD_CTRL + 4), "BB");
    assert_refuses(idle().try_get(0x6000_6000), "FE");
}
