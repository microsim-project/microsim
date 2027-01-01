//! What the USARTs of an ATtiny1627 do that those of the tinyAVR 1-series do
//! not. The test bench writes their registers, as the program would, and drives
//! the pins. Section numbers are DS40002234B's.

use microsim_core::sim::net::Drive::{self, High};
use microsim_core::sim::net::Level;

use crate::xt::errata::Erratum;
use crate::xt::testing::{Bench, SLEEPER, config_two};

const TXDATAL: u32 = 0x802;
const CTRLA: u32 = 0x805;
const CTRLB: u32 = 0x806;
const BAUD: u32 = 0x808;
const PORTB_DIR: u32 = 0x420;

const TXEN: u8 = 1 << 6;
const ODME: u8 = 1 << 3;
const RS485: u8 = 1 << 0;

/// Table 3-1.
const XDIR: &str = "PB0";
const TXD: &str = "PB2";
const RXD: &str = "PB3";

/// An idle chip whose USART0 sends at 16 cycles a bit, with the pins of `dir`
/// as outputs.
fn bench(dir: u8, ctrlb: u8) -> Bench {
    set_up(Bench::two(SLEEPER), dir, ctrlb)
}

fn set_up(mut mcu: Bench, dir: u8, ctrlb: u8) -> Bench {
    mcu.pin(RXD, High);
    mcu.run_for(10);
    mcu.put(PORTB_DIR, dir).unwrap();
    mcu.put_word(BAUD, 64);
    mcu.put(CTRLB, ctrlb).unwrap();
    mcu.run_for(10);
    mcu
}

/// Section 24.5.6: RS485 is one bit. Section 24.3.3.2.6: with it XDIR is high
/// from a bit before the start bit to the end of the stop bit.
#[test]
fn rs_485_mode_raises_xdir_for_the_frames() {
    let mut mcu = bench(0b101, TXEN);
    mcu.put(CTRLA, 0xDF).unwrap();
    assert_eq!(mcu.get(CTRLA), 0xDD);
    mcu.put(CTRLA, RS485).unwrap();
    mcu.run_for(5);
    assert_eq!((mcu.level(XDIR), mcu.level(TXD)), (Level::Low, Level::High));
    let from = mcu.cycles();
    mcu.set(&[(TXDATAL, 0x55), (TXDATAL, 0x55)]);
    mcu.run_for(500);
    let edges = mcu.edges_after(XDIR, from);
    assert_eq!(edges.iter().map(|at| at - edges[0]).collect::<Vec<_>>(), [0, 336]);
    // The first start bit is a bit later. The line stays high after the last.
    assert_eq!(mcu.edges_after(TXD, from)[0], edges[0] + 16);
    assert_eq!(mcu.level(TXD), Level::High);
}

/// DS80000902F section 2.8.1: in open-drain mode TXD as an output drives high.
/// As an input it does not.
#[test]
fn open_drain_mode_drives_an_output_high() {
    let mut mcu = bench(0b100, TXEN | ODME);
    mcu.pin(TXD, Drive::PullDown);
    mcu.run_for(5);
    assert_eq!(mcu.level(TXD), Level::High);
    mcu.put(PORTB_DIR, 0).unwrap();
    mcu.run_for(5);
    assert_eq!(mcu.level(TXD), Level::Low);
}

/// DS80000955D and DS40002342C do not have that erratum. Section 24.5.7: in
/// open-drain mode TXD is not driven high.
#[test]
fn without_the_erratum_open_drain_mode_only_pulls_low() {
    let config = config_two().without(Erratum::UsartOpenDrain);
    let mut mcu = set_up(Bench::with(config, SLEEPER), 0b100, TXEN | ODME);
    mcu.pin(TXD, Drive::PullUp);
    mcu.run_for(5);
    assert_eq!(mcu.level(TXD), Level::High);
    let start = mcu.cycles();
    mcu.put(TXDATAL, 0x55).unwrap();
    mcu.run_for(200);
    assert_eq!(mcu.edges_after(TXD, start).len(), 10);
    mcu.pin(TXD, Drive::PullDown);
    mcu.run_for(5);
    assert_eq!(mcu.level(TXD), Level::Low);
}

/// DS80000902F has no erratum of a transmitter that keeps its pin as it is
/// disabled with the receiver off, which DS80000886C section 2.11.1 has of the
/// 1-series.
#[test]
fn a_disabled_transmitter_lets_go_of_its_pin() {
    let mut mcu = bench(0b100, TXEN);
    assert_eq!(mcu.level(TXD), Level::High);
    mcu.put(CTRLB, 0).unwrap();
    mcu.run_for(5);
    assert_eq!(mcu.level(TXD), Level::Floating);
}
