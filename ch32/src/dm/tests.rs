//! Tests of the debug module's data registers against the
//! QingKeV2_Processor_Manual V1.3 ("PM"), on a whole chip whose core runs a
//! loop. `tests/third_party.rs` has ch32fun print through them.

use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::Time;

use crate::ch32v003::{Config, device};
use crate::testing::*;

/// PM table 6-6, hartinfo: two registers at 0xE000_0000 + 0x0F4.
const DATA0: u32 = 0xE000_00F4;
const DATA1: u32 = 0xE000_00F8;

/// PM tables 6-2 and 6-3.
#[test]
fn the_data_registers_reset_to_zero() {
    let mut mcu = bare(Config::new(device()));
    assert_eq!([DATA0, DATA1].map(|register| read(&mut mcu, register)), [0, 0]);
}

/// PM table 6-1: "can be used for temporary storage of data".
#[test]
fn the_data_registers_keep_what_is_written() {
    let mut mcu = chip();
    set(&mut mcu, DATA0, 0x6C65_4885);
    set(&mut mcu, DATA1, 0xFFFF_FFFF);
    wait(&mut mcu, Time::from_ms(1));
    assert_eq!([DATA0, DATA1].map(|register| read(&mut mcu, register)), [0x6C65_4885, u32::MAX]);
}

/// No document says so, but ch32fun's handle_debug_input() gets a pointer to
/// the bytes.
#[test]
fn a_data_register_reads_by_byte_and_half_word() {
    let mut mcu = chip();
    set(&mut mcu, DATA0, 0x4433_2211);
    set(&mut mcu, DATA1, 0x8877_6655);
    let bytes: Vec<_> = (0..8).map(|n| mcu.read(DATA0 + n, Size::Byte).unwrap()).collect();
    assert_eq!(bytes, [0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88]);
    assert_eq!(mcu.read(DATA0 + 2, Size::Half), Ok(0x4433));
}

/// No document says what one does.
#[test]
fn a_write_narrower_than_a_word_is_refused() {
    let mut mcu = chip();
    for size in [Size::Byte, Size::Half] {
        let fault = mcu.write(DATA0, size, 0x80).unwrap_err().to_string();
        assert!(fault.contains("narrower than a word"), "{fault}");
    }
    assert_eq!(read(&mut mcu, DATA0), 0);
}

/// No document says which resets clear them.
#[test]
fn a_data_register_is_undefined_after_a_reset_until_it_is_written() {
    let mut mcu = chip();
    set(&mut mcu, DATA0, 1);
    mcu.reset(Reset::Software).unwrap();
    for (register, name) in [(DATA0, "DATA0"), (DATA1, "DATA1")] {
        let fault = mcu.read(register, Size::Word).unwrap_err().to_string();
        assert!(fault.contains(name) && fault.contains("undefined"), "{fault}");
        set(&mut mcu, register, 2);
        assert_eq!(read(&mut mcu, register), 2);
    }
}

/// ch32fun's DMSTATUS_SENTINEL, which it has read 0 with a debugger attached.
/// The manual does not have it.
#[test]
fn whether_a_debugger_is_attached_is_refused_by_name() {
    let fault = chip().read(0xE000_00FC, Size::Word).unwrap_err().to_string();
    assert!(fault.contains("whether a debugger is attached"), "{fault}");
}
