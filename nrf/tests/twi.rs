//! The TWIs, the two-wire masters without DMA. 4413_417 v1.11 section 6.29.

use microsim_core::sim::net::Level;
use microsim_nrf::nrf52840::Standalone;

use crate::chip::{Bus, level, skip, trace};
use crate::two_wire::{
    ADDRESS, ANACK, EEPROM, ERROR, ERRORSRC, K100, K250, RESUME, SCL, SDA, SHORTS, STARTRX,
    STARTTX, STOP, STOPPED, SUSPEND, SUSPENDED, TWIM0 as TWI0, TWIM1 as TWI1, eeprom_place,
    enabled, event_cycle,
};

const RXDREADY: u32 = 0x108;
const TXDSENT: u32 = 0x11C;
const BB: u32 = 0x138;
const RXD: u32 = 0x518;
const TXD: u32 = 0x51C;

const TWI: u32 = 5;
const K400: u32 = 0x0668_0000;

/// SHORTS.
const BB_SUSPEND: u32 = 1;
const BB_STOP: u32 = 2;

/// A chip whose TWI at `base` is enabled at 250 kbps, with an EEPROM.
fn with_eeprom(base: u32) -> Standalone {
    let mut mcu = enabled(base, TWI, K250);
    eeprom_place(&mut mcu, [SCL, SDA]);
    mcu.set(base + ADDRESS, EEPROM);
    mcu
}

/// Write `byte` to TXD, and wait until it has been sent.
fn send(mcu: &mut Standalone, base: u32, byte: u8) {
    mcu.set(base + TXD, byte.into());
    event_cycle(mcu, base + TXDSENT);
    mcu.set(base + TXDSENT, 0);
}

/// Wait for a byte, which is left in RXD.
fn ready(mcu: &mut Standalone, base: u32) {
    event_cycle(mcu, base + RXDREADY);
    mcu.set(base + RXDREADY, 0);
}

/// Section 6.29.6: a write followed by a read "without performing a stop
/// in-between", as Nordic's driver does it: with the shortcut from BB to
/// SUSPEND for all bytes but the last, and with that to STOP for the last one.
#[test]
fn a_write_and_a_read_make_a_random_read_of_an_eeprom() {
    for (base, irq) in [(TWI0, 3), (TWI1, 4)] {
        let mut mcu = with_eeprom(base);
        mcu.set(base + 0x304, 1 << 1);
        mcu.set(base + STARTTX, 1);
        send(&mut mcu, base, 0x01);
        send(&mut mcu, base, 0x02);
        mcu.set(base + SHORTS, BB_SUSPEND);
        mcu.set(base + STARTRX, 1);
        ready(&mut mcu, base);
        assert_eq!(mcu.get(base + RXD), 0x03);
        mcu.set(base + SHORTS, BB_STOP);
        mcu.set(base + RESUME, 1);
        ready(&mut mcu, base);
        assert_eq!(mcu.get(base + RXD), 0x04);
        assert_eq!(mcu.get(base + STOPPED), 0);
        event_cycle(&mut mcu, base + STOPPED);
        assert!(mcu.requested(irq));
        assert_eq!(mcu.get(base + ERRORSRC), 0);
    }
}

/// Section 6.29.8.21: 0x06680000 gives an "actual rate" of 410.256 kbps.
#[test]
fn the_rate_is_a_fraction_of_16_mhz() {
    for (frequency, bit) in [(K100, 640), (K250, 256), (K400, 156)] {
        let mut mcu = enabled(TWI0, TWI, frequency);
        mcu.set(TWI0 + STARTTX, 1);
        let [scl] = trace(&mut mcu, [SCL], 6000);
        let falls: Vec<_> = scl.match_indices("10").map(|(at, _)| at).collect();
        assert!(falls.windows(2).all(|pair| pair[1] - pair[0] == bit), "{falls:?}");
    }
}

/// Section 6.29.4: "the TWI master will stretch the clock until the CPU has
/// written a byte to the TXD register", and BB comes "before each byte".
#[test]
fn the_clock_is_stretched_until_txd_is_written() {
    let mut mcu = with_eeprom(TWI0);
    mcu.set(TWI0 + STARTTX, 1);
    skip(&mut mcu, 5000);
    assert_eq!((level(&mcu, SCL), mcu.get(TWI0 + BB)), (Level::Low, 0));
    mcu.set(TWI0 + TXD, 0);
    skip(&mut mcu, 1);
    assert_eq!(mcu.get(TWI0 + BB), 1);
    let sent = event_cycle(&mut mcu, TWI0 + TXDSENT);
    mcu.set(TWI0 + TXDSENT, 0);
    skip(&mut mcu, 5000);
    assert_eq!((level(&mcu, SCL), mcu.cycles()), (Level::Low, sent + 5000));
    send(&mut mcu, TWI0, 0);
    mcu.set(TWI0 + STOP, 1);
    event_cycle(&mut mcu, TWI0 + STOPPED);
    assert_eq!(level(&mcu, SCL), Level::High);
}

/// Section 6.29.5: "the TWI master will delay sending the ACK/NACK bit by
/// stretching the clock until the CPU has extracted the received byte".
#[test]
fn the_clock_is_stretched_until_rxd_is_read() {
    let mut mcu = with_eeprom(TWI0);
    mcu.set(TWI0 + STARTTX, 1);
    send(&mut mcu, TWI0, 0);
    send(&mut mcu, TWI0, 7);
    mcu.set(TWI0 + STARTRX, 1);
    ready(&mut mcu, TWI0);
    let [scl] = trace(&mut mcu, [SCL], 3000);
    assert_eq!(scl.matches('1').count(), 0);
    // "This task must be triggered before the last byte is extracted from RXD".
    mcu.set(TWI0 + STOP, 1);
    assert_eq!(mcu.get(TWI0 + RXD), 7);
    event_cycle(&mut mcu, TWI0 + STOPPED);
    assert_eq!(mcu.get(TWI0 + RXDREADY), 0);
}

/// Figure 174: with the shortcut from BB to SUSPEND, SUSPENDED follows
/// RXDREADY, before the byte is read.
#[test]
fn a_byte_boundary_can_suspend_the_interface() {
    let mut mcu = with_eeprom(TWI0);
    mcu.set(TWI0 + STARTTX, 1);
    send(&mut mcu, TWI0, 0);
    send(&mut mcu, TWI0, 9);
    mcu.set(TWI0 + SHORTS, BB_SUSPEND);
    mcu.set(TWI0 + STARTRX, 1);
    ready(&mut mcu, TWI0);
    event_cycle(&mut mcu, TWI0 + SUSPENDED);
    assert_eq!(mcu.get(TWI0 + RXD), 9);
    let [scl] = trace(&mut mcu, [SCL], 3000);
    assert_eq!(scl.matches('1').count(), 0);
    mcu.set(TWI0 + STOP, 1);
    mcu.set(TWI0 + RESUME, 1);
    event_cycle(&mut mcu, TWI0 + STOPPED);
}

/// A NACK of the address is an error, also with a byte in TXD, which is not
/// sent then.
#[test]
fn a_nack_of_the_address_is_an_error() {
    let mut mcu = with_eeprom(TWI0);
    mcu.set(TWI0 + ADDRESS, 0x51);
    mcu.set(TWI0 + STARTTX, 1);
    mcu.set(TWI0 + TXD, 0x55);
    event_cycle(&mut mcu, TWI0 + ERROR);
    assert_eq!(mcu.get(TWI0 + ERRORSRC), ANACK);
    mcu.set(TWI0 + STOP, 1);
    event_cycle(&mut mcu, TWI0 + STOPPED);
    assert_eq!((mcu.get(TWI0 + TXDSENT), mcu.get(TWI0 + BB)), (0, 0));
    mcu.set(TWI0 + ERRORSRC, ANACK);
    assert_eq!(mcu.get(TWI0 + ERRORSRC), 0);
}

/// Section 6.29.4: "A second byte can only be written to the TXD register after
/// the previous byte has been clocked out". The rest is not defined.
#[test]
fn what_the_document_leaves_open_is_a_fault() {
    let refused = |writes: &[(u32, u32)]| {
        let mut mcu = with_eeprom(TWI0);
        let mut writes = writes.iter();
        assert!(writes.any(|&(register, value)| mcu.try_set(TWI0 + register, value).is_err()));
        assert_eq!(writes.count(), 0);
    };
    refused(&[(STARTTX, 1), (TXD, 0), (TXD, 0)]);
    refused(&[(STARTTX, 1), (TXD, 0), (STOP, 1)]);
    refused(&[(STARTTX, 1), (TXD, 0), (STARTRX, 1)]);
    // PREPARERX of the TWIS.
    refused(&[(0x030, 1)]);
    refused(&[(0x524, 0x0640_0000), (STARTTX, 1)]);
    let mut mcu = with_eeprom(TWI0);
    assert!(mcu.try_get(TWI0 + RXD).is_err());
    mcu.set(TWI0 + SUSPEND, 1);
}
