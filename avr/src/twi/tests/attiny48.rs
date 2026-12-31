//! The TWI of the ATtiny88 where it differs from the ATmega328P's: chapter 15
//! of doc8008H. It has SCL and SDA on the same pins.

use microsim_core::peripheral::Size;

use super::super::TWHSR;
use super::*;
use crate::attiny88::{PART, device};
use crate::testing::{Board, elf_load_for, in_u1};

const CLKPR: u32 = 0x61;

/// An ATtiny88 with [`WRITE`], whose clock of 8 MHz is divided by two to the
/// `clkps`, with TWHS as `twhs`, writing 0x42 to `address` with `twbr`.
fn chip(clkps: u8, twhs: u8, twbr: u8, address: u8) -> Standalone {
    let board = Board::new(device()).unprogram("CKDIV8").skip_start_up();
    let mut mcu = elf_load_for(board, WRITE);
    mcu.write(CLKPR, Size::Byte, 0x80).unwrap();
    mcu.write(CLKPR, Size::Byte, clkps.into()).unwrap();
    mcu.write(TWHSR.into(), Size::Byte, twhs.into()).unwrap();
    mcu.cpu.r[24..=28].copy_from_slice(&[address << 1, 0x42, twbr, 0, 0x30]);
    mcu
}

fn undefined(what: &'static str) -> Result<Stop, Fault> {
    let fault = in_peripheral("TWI", PeripheralFault::Undefined { what });
    Err(in_u1(PART, fault))
}

/// SCL's periods in SLA+W and its acknowledge, and how long it is high in them.
fn clocks(mcu: &Standalone) -> (Vec<Time>, Vec<Time>) {
    let scl = bus(mcu).scl;
    let (rises, falls) = (times(mcu, scl, Level::High), times(mcu, scl, Level::Low));
    let periods = rises[1..10].windows(2).map(|pair| pair[1] - pair[0]).collect();
    let high = |&rise: &Time| *falls.iter().find(|&&fall| fall > rise).unwrap() - rise;
    (periods, rises[1..9].iter().map(high).collect())
}

/// Section 15.6.2: in normal mode SCL's period is 16 + 2 × TWBR cycles of the
/// I/O clock, and in high-speed mode as many of the undivided clock. Section
/// 15.11.7 has that clock run "exactly two times higher than the I/O clock".
/// Here it is 8 MHz in both.
#[test]
fn twhs_counts_scls_period_in_the_undivided_clock() {
    let of_8_mhz = |cycles: u64| Time::from_ns(125 * cycles);
    for (twbr, period) in [(72, 160), (12, 40), (10, 36)] {
        let mut normal = chip(1, 0, twbr, 0x23);
        assert_eq!(normal.run(100_000), Ok(Stop::Halted));
        assert_eq!(clocks(&normal), (vec![of_8_mhz(2 * period); 8], vec![of_8_mhz(period); 8]));
        let mut fast = chip(1, 1, twbr, 0x23);
        assert_eq!(fast.run(100_000), Ok(Stop::Halted));
        // The model has SCL's edges at whole cycles of the I/O clock, two of
        // the 8 MHz, and so rounds its high half down to them.
        let high = period / 4 * 2;
        assert_eq!(clocks(&fast), (vec![of_8_mhz(period); 8], vec![of_8_mhz(high); 8]));
    }
}

/// A write in high-speed mode reaches a target on the bus, at 50 kHz.
#[test]
fn a_master_transmitter_writes_a_byte_in_high_speed_mode() {
    let mut mcu = chip(1, 1, 72, ADDRESS);
    let log = target(&mut mcu, &[]);
    assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
    assert!(mcu.sim.findings().is_empty(), "{:?}", mcu.sim.findings());
    assert_eq!(*log.lock().unwrap(), [Event::Address(0xA0), Event::Took(0x42)]);
}

/// Section 15.11.7: "The TWI High Speed mode requires that the high-speed
/// clock, clkTWIHS, is exactly two times higher than the I/O clock frequency".
#[test]
fn twhs_needs_a_clock_divided_by_two() {
    let what = "the TWI's high-speed mode with a system clock that is not divided by two \
                (TWHSR TWHS, CLKPR)";
    for clkps in [0, 2] {
        assert_eq!(chip(clkps, 1, 72, 0x23).run(100_000), undefined(what), "CLKPS {clkps}");
        assert_eq!(chip(clkps, 0, 72, 0x23).run(100_000), Ok(Stop::Halted), "CLKPS {clkps}");
    }
}

/// Section 15.6.2: "In TWI Master mode TWBR must be 10, or higher."
#[test]
fn a_master_with_twbr_below_10_faults() {
    let what = "the TWI as a master with TWBR below 10";
    assert_eq!(chip(0, 0, 9, 0x23).run(100_000), undefined(what));
    assert_eq!(chip(0, 0, 10, 0x23).run(100_000), Ok(Stop::Halted));
}

/// Section 15.11.7: TWHS is bit 0 of TWHSR, and the others read as zero.
#[test]
fn twhsr_has_one_bit() {
    let mut mcu = chip(0, 0, 72, 0x23);
    assert_eq!(mcu.read(TWHSR.into(), Size::Byte), Ok(0));
    mcu.write(TWHSR.into(), Size::Byte, 0xFF).unwrap();
    assert_eq!(mcu.read(TWHSR.into(), Size::Byte), Ok(1));
}
