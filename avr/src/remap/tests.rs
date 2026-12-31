//! REMAP on the ATtiny841, against doc8495H.

use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level};
use microsim_core::{Fault, PeripheralFault};

use crate::attiny841;
use crate::chip::{Standalone, Stop};
use crate::testing::{Board, build_for, in_peripheral, in_u1};

const ACSR0A: u16 = 0x2A;
const DDRB: u16 = 0x37;
const DDRA: u16 = 0x3A;
const REMAP: u16 = 0x65;
const UDR0: u16 = 0x80;
const UBRR0L: u16 = 0x81;
const UCSR0B: u16 = 0x85;
const UCSR0A: u16 = 0x86;
const SPDR: u16 = 0xB0;
const SPSR: u16 = 0xB1;
const SPCR: u16 = 0xB2;

const SPIMAP: u8 = 1 << 1;
const U0MAP: u8 = 1;

const SPE: u8 = 1 << 6;
const MSTR: u8 = 1 << 4;
const CPOL: u8 = 1 << 3;
const SPIF: u8 = 1 << 7;

const RXC: u8 = 1 << 7;
const RXEN: u8 = 1 << 4;
const TXEN: u8 = 1 << 3;
/// The cycles of a bit with UBRR0 = 1 (table 18-1).
const BIT: u64 = 32;

/// SS, MOSI, MISO and SCK for each value of SPIMAP, section 17.5.4.
const SPI: [[&str; 4]; 2] = [["PA7", "PA6", "PA5", "PA4"], ["PA2", "PA1", "PA0", "PA3"]];
/// RXD0 and TXD0 for each value of U0MAP, section 18.12.7.
const USART0: [[&str; 2]; 2] = [["PA2", "PA1"], ["PB2", "PA7"]];

/// A chip that runs NOPs at 8 MHz, with REMAP written with `remap`. The
/// comparator on PA1 and PA2 is off.
fn idle(remap: u8) -> Standalone {
    let mut mcu =
        build_for(Board::new(attiny841::device()).unprogram("CKDIV8").skip_start_up(), |a| {
            a.nop().rjmp(0);
        });
    set(&mut mcu, ACSR0A, 1 << 7);
    set(&mut mcu, REMAP, remap);
    mcu
}

fn set(mcu: &mut Standalone, addr: u16, value: u8) {
    write(mcu, addr, value).unwrap();
}

fn write(mcu: &mut Standalone, addr: u16, value: u8) -> Result<(), Fault> {
    mcu.write(u32::from(addr), Size::Byte, u32::from(value))
}

fn get(mcu: &mut Standalone, addr: u16) -> u8 {
    mcu.read(u32::from(addr), Size::Byte).unwrap() as u8
}

fn run_for(mcu: &mut Standalone, cycles: u64) {
    let end = mcu.time_of_cycle(mcu.cycles() + cycles);
    assert_eq!(mcu.advance_to(end), Ok(Stop::Deadline));
}

/// A driver on `pin`, at `drive`.
fn driver(mcu: &mut Standalone, pin: &str, drive: Drive) -> DriverId {
    let net = mcu.pad(pin).unwrap();
    let mut part = mcu.sim.component_build("SW1", None).on(mcu.rails);
    let driver = part.driver_add(net, Electrical::PLACEHOLDER);
    mcu.drive(driver, drive);
    driver
}

fn level(mcu: &Standalone, name: &str) -> Level {
    mcu.nets().level(mcu.pad(name).unwrap())
}

/// The bits that `data` has as `clock` rises.
fn bits(mcu: &Standalone, clock: &str, data: &str) -> Vec<bool> {
    let data = mcu.pad(data).unwrap();
    let at = |time: Time| {
        let history = mcu.nets().history(data);
        history.iter().take_while(|&&(from, _)| from <= time).last().unwrap().1
    };
    let clock = mcu.nets().history(mcu.pad(clock).unwrap());
    let rises = clock.windows(2).filter(|pair| pair[1].1 == Level::High && pair[0].1 == Level::Low);
    rises.map(|pair| at(pair[1].0) == Level::High).collect()
}

/// Sections 17.5.4 and 18.12.7: SPIMAP is bit 1 and U0MAP bit 0, and the others
/// "are reserved and will always read zero".
#[test]
fn remap_has_two_bits() {
    let mut mcu = idle(0);
    for value in [0, 1, 2, 3, 0] {
        set(&mut mcu, REMAP, 0xFC | value);
        assert_eq!(get(&mut mcu, REMAP), value);
    }
}

/// Section 17.5.4: the pins of the SPI by SPIMAP, here of a master that sends
/// 0xA5 and receives ones. The other pins are the port's.
#[test]
fn spimap_selects_the_pins_of_a_master() {
    for (spimap, [ss, mosi, miso, sck]) in SPI.into_iter().enumerate() {
        let mut mcu = idle([0, SPIMAP][spimap]);
        driver(&mut mcu, ss, Drive::High);
        driver(&mut mcu, miso, Drive::High);
        let port = |pin: &str| 1 << (pin.as_bytes()[2] - b'0');
        set(&mut mcu, DDRA, port(mosi) | port(sck));
        set(&mut mcu, SPCR, SPE | MSTR);
        run_for(&mut mcu, 2);
        set(&mut mcu, SPDR, 0xA5);
        run_for(&mut mcu, 50);
        assert_eq!(get(&mut mcu, SPSR) & SPIF, SPIF);
        assert_eq!(get(&mut mcu, SPDR), 0xFF);
        let sent = [true, false, true, false, false, true, false, true];
        assert_eq!(bits(&mcu, sck, mosi), sent, "SPIMAP {spimap}");
        for pin in SPI[1 - spimap] {
            assert_eq!(level(&mcu, pin), Level::Floating, "{pin} with SPIMAP {spimap}");
        }
    }
}

/// Section 17.5.4: the pins of the SPI by SPIMAP, here of a slave.
#[test]
fn spimap_selects_the_pins_of_a_slave() {
    for (spimap, [ss, mosi, miso, sck]) in SPI.into_iter().enumerate() {
        let mut mcu = idle([0, SPIMAP][spimap]);
        let port = |pin: &str| 1 << (pin.as_bytes()[2] - b'0');
        set(&mut mcu, DDRA, port(miso));
        driver(&mut mcu, ss, Drive::Low);
        let [mosi, sck] = [mosi, sck].map(|pin| driver(&mut mcu, pin, Drive::Low));
        set(&mut mcu, SPCR, SPE);
        set(&mut mcu, SPDR, 0x3C);
        run_for(&mut mcu, 10);
        for bit in (0..8).rev() {
            mcu.drive(mosi, if 0x96 & 1 << bit != 0 { Drive::High } else { Drive::Low });
            run_for(&mut mcu, 8);
            mcu.drive(sck, Drive::High);
            run_for(&mut mcu, 8);
            mcu.drive(sck, Drive::Low);
        }
        run_for(&mut mcu, 8);
        assert_eq!(get(&mut mcu, SPSR) & SPIF, SPIF);
        assert_eq!(get(&mut mcu, SPDR), 0x96, "SPIMAP {spimap}");
        let sent = [false, false, true, true, true, true, false, false];
        assert_eq!(bits(&mcu, SPI[spimap][3], miso), sent, "SPIMAP {spimap}");
    }
}

/// Section 18.12.7: the pin of TXD0 by U0MAP.
#[test]
fn u0map_selects_the_pin_of_txd0() {
    for (u0map, [_, txd]) in USART0.into_iter().enumerate() {
        let mut mcu = idle(u0map as u8);
        set(&mut mcu, UBRR0L, 1);
        set(&mut mcu, UCSR0B, TXEN);
        run_for(&mut mcu, 100);
        assert_eq!(level(&mcu, txd), Level::High);
        set(&mut mcu, UDR0, 0x55);
        run_for(&mut mcu, 12 * BIT);
        // The start bit, 0x55 from its LSB, and the stop bit: a change with
        // each.
        let history = mcu.nets().history(mcu.pad(txd).unwrap());
        let frame = &history[history.len() - 10..];
        let bit = mcu.time_of_cycle(BIT) - mcu.time_of_cycle(0);
        assert!(frame.windows(2).all(|pair| pair[1].0 - pair[0].0 == bit), "U0MAP {u0map}");
        assert_eq!((frame[0].1, frame[9].1), (Level::Low, Level::High));
        assert_eq!(level(&mcu, USART0[1 - u0map][1]), Level::Floating);
    }
}

/// Section 18.12.7: the pin of RXD0 by U0MAP. The other one is low all the
/// while, which would be a frame.
#[test]
fn u0map_selects_the_pin_of_rxd0() {
    for (u0map, [rxd, _]) in USART0.into_iter().enumerate() {
        let mut mcu = idle(u0map as u8);
        driver(&mut mcu, USART0[1 - u0map][0], Drive::Low);
        let rxd = driver(&mut mcu, rxd, Drive::High);
        set(&mut mcu, UBRR0L, 1);
        set(&mut mcu, UCSR0B, RXEN);
        run_for(&mut mcu, 100);
        assert_eq!(get(&mut mcu, UCSR0A) & RXC, 0);
        let frame = 0xA6 << 1 | 1 << 9;
        for bit in 0..10 {
            mcu.drive(rxd, if frame & 1 << bit != 0 { Drive::High } else { Drive::Low });
            run_for(&mut mcu, BIT);
        }
        assert_eq!(get(&mut mcu, UCSR0A) & RXC, RXC);
        assert_eq!(get(&mut mcu, UDR0), 0xA6, "U0MAP {u0map}");
    }
}

/// The datasheet does not say what moving the pins of an enabled peripheral
/// does. A write that leaves them where they are moves nothing.
#[test]
fn moving_the_pins_of_an_enabled_peripheral_faults() {
    let fault = |peripheral, what| {
        Err(in_u1(attiny841::PART, in_peripheral(peripheral, PeripheralFault::Undefined { what })))
    };
    let moved = |mcu: &mut Standalone| {
        write(mcu, REMAP, SPIMAP | U0MAP)?;
        mcu.step()
    };
    for enabled in [RXEN, TXEN] {
        let mut mcu = idle(0);
        driver(&mut mcu, "PA2", Drive::High);
        set(&mut mcu, UCSR0B, enabled);
        set(&mut mcu, REMAP, SPIMAP);
        let what = "moving the pins of an enabled USART (REMAP U0MAP)";
        assert_eq!(moved(&mut mcu), fault("USART0", what));
    }
    let mut mcu = idle(0);
    driver(&mut mcu, "PA7", Drive::High);
    set(&mut mcu, SPCR, SPE | MSTR);
    set(&mut mcu, REMAP, U0MAP);
    let what = "moving the pins of the enabled SPI (REMAP SPIMAP)";
    assert_eq!(moved(&mut mcu), fault("SPI", what));
}

/// Section 17.5.4: "Initial Value 0", so that a reset takes the SPI and USART0
/// back to their first pins.
#[test]
fn a_reset_moves_the_pins_back() {
    let mut mcu = idle(SPIMAP | U0MAP);
    let reset = driver(&mut mcu, "PB3", Drive::High);
    let enable = |mcu: &mut Standalone| {
        set(mcu, ACSR0A, 1 << 7);
        // SS of both sets are outputs, which leave the master one.
        set(mcu, DDRA, 0b1001_1100);
        set(mcu, DDRB, 0);
        set(mcu, SPCR, SPE | MSTR | CPOL);
        set(mcu, UCSR0B, TXEN);
        run_for(mcu, 10);
        // SCK of both sets.
        ["PA4", "PA3"].map(|pin| level(mcu, pin) == Level::High)
    };
    assert_eq!(enable(&mut mcu), [false, true]);
    assert_eq!(level(&mcu, "PA7"), Level::High);
    mcu.drive(reset, Drive::Low);
    let at = mcu.now();
    mcu.advance_to(at + Time::from_us(10)).unwrap();
    mcu.drive(reset, Drive::High);
    mcu.advance_to(at + Time::from_ms(100)).unwrap();
    assert_eq!(get(&mut mcu, REMAP), 0);
    assert_eq!(enable(&mut mcu), [true, false]);
    assert_eq!((level(&mcu, "PA1"), level(&mcu, "PA7")), (Level::High, Level::Low));
}
