//! The SPI and the TWI slave on the ATtiny20's pins, chapters 16 and 17.

use microsim_proto::i2c;
use microsim_proto::i2c::testing::Controller;

use super::*;

/// SPE and MSTR of SPCR, section 16.5.1.
const SPE: u8 = 1 << 6;
const MSTR: u8 = 1 << 4;

const TWSAM: u16 = 0x29;
const TWSA: u16 = 0x2A;
const TWSSRA: u16 = 0x2B;
const TWSD: u16 = 0x28;

// TWSCRA's, section 17.5.1.
const TWDIE: u8 = 1 << 5;
const TWASIE: u8 = 1 << 4;
const TWEN: u8 = 1 << 3;

// TWSSRA's, section 17.5.3.
const TWDIF: u8 = 1 << 7;
const TWASIF: u8 = 1 << 6;
const TWCH: u8 = 1 << 5;

/// Tables 10-3 and 10-7: as a master the SPI sends on PB1 with its clock on
/// PA7, and receives on PB2. Table 9-1: it takes vector 16.
#[test]
fn the_spi_sends_on_pb1_and_receives_on_pb2() {
    let mut mcu = interrupted(board(), |a| {
        a.sei();
        forever(a);
    });
    // SS, PA6, is an output so that its level does not matter.
    set(&mut mcu, DDRA, 1 << 7 | 1 << 6);
    set(&mut mcu, DDRB, 1 << 1);
    wire(&mut mcu, ["PB1", "PB2"]);
    set(&mut mcu, SPCR, 1 << 7 | SPE | MSTR);
    set(&mut mcu, SPDR, 0xA7);
    step_to(&mut mcu, 15);
    assert_eq!(get(&mut mcu, SPDR), 0xA7);
    let net = mcu.pad("PA7").unwrap();
    let rises = mcu.nets().history(net).iter().filter(|(_, level)| *level == Level::High);
    assert_eq!(rises.count(), 8);
}

/// Table 10-8: the SPI's slave output has PB2 before the timers' outputs.
#[test]
fn a_slaves_miso_has_pb2_before_the_timers() {
    let mut mcu = idle(board());
    for (pin, drive) in [("PA6", Drive::Low), ("PA7", Drive::Low), ("PB1", Drive::Low)] {
        driver(&mut mcu, pin, drive);
    }
    set(&mut mcu, DDRB, 1 << 2);
    set(&mut mcu, TCCR1A, 0b10 << 4);
    set(&mut mcu, SPCR, SPE);
    set(&mut mcu, SPDR, 0x80);
    mcu.run(10).unwrap();
    assert_eq!(level(&mcu, "PB2"), Level::High);
    set(&mut mcu, SPCR, 0);
    mcu.run(10).unwrap();
    assert_eq!(level(&mcu, "PB2"), Level::Low);
}

/// Section 26.1, an erratum of revision A: "When SPI is configured as a slave
/// and the MISO pin is configured as an output the pin output driver is
/// constantly enabled, even when the SS pin is high." Its workaround: "use the
/// DDRB2 bit of DDRB to control the MISO pin driver."
#[test]
fn a_deselected_slave_drives_miso_as_long_as_ddrb_has_it_an_output() {
    let mut mcu = idle(board());
    for pin in ["PA6", "PA7", "PB1"] {
        driver(&mut mcu, pin, Drive::High);
    }
    set(&mut mcu, SPCR, SPE);
    set(&mut mcu, DDRB, 1 << 2);
    mcu.run(10).unwrap();
    // Nothing says which level it has.
    assert_eq!(level(&mcu, "PB2"), Level::Unknown);
    set(&mut mcu, DDRB, 0);
    mcu.run(10).unwrap();
    assert_eq!(level(&mcu, "PB2"), Level::Floating);
}

/// A chip that answers as the slave 0x42, by its registers, and a controller
/// that writes `byte` to it over SCL on PA7 and SDA on PB1 (tables 10-3 and
/// 10-7). Returns what was acknowledged, what TWSSRA had as the slave held SCL,
/// and the bytes received.
fn written_to(byte: u8) -> ([bool; 2], Vec<u8>, Vec<u8>) {
    // The TWI takes a clock of at least 16 times the bus's, for 100 kHz.
    let mut mcu = idle(board());
    unlock_set(&mut mcu, CLKPSR, 0).unwrap();
    set(&mut mcu, TWSA, 0x42 << 1);
    set(&mut mcu, TWSAM, 0);
    set(&mut mcu, TWSCRA, TWDIE | TWASIE | TWEN);
    let pins = i2c::Pins { scl: mcu.pad("PA7").unwrap(), sda: mcu.pad("PB1").unwrap() };
    let master = mcu.sim.component_add("M", Some("I2C controller"));
    mcu.sim.rails_set(master, mcu.rails);
    let mut sim = mcu.sim.build(master);
    let controller = Controller::on(&mut sim, pins);
    let task = sim.spawn(move |cx| async move {
        cx.delay(US * 10).await;
        controller.start().await;
        let acknowledged = [controller.send(0x42 << 1).await, controller.send(byte).await];
        controller.stop().await;
        cx.stop();
        acknowledged
    });
    let (mut statuses, mut received) = (Vec::new(), Vec::new());
    while mcu.run(1).unwrap() != Stop::Requested {
        let status = get(&mut mcu, TWSSRA);
        if status & TWCH != 0 {
            statuses.push(status & (TWDIF | TWASIF));
            if status & TWDIF != 0 {
                received.push(get(&mut mcu, TWSD));
            }
            // TWCMD of 11 acknowledges and goes on, table 17-3.
            set(&mut mcu, TWSCRB, 0b11);
        }
    }
    (mcu.sim.result_take(&task).unwrap(), statuses, received)
}

/// Sections 17.4.1 and 17.4.2: an address that matches sets TWASIF, and a byte
/// from the master TWDIF.
#[test]
fn the_twi_slave_receives_on_pa7_and_pb1() {
    assert_eq!(written_to(0x5A), ([true; 2], vec![TWASIF, TWDIF], vec![0x5A]));
}

/// Section 17.5.2: TWSCRB's bit 3 is reserved. The ATtiny841 has TWHNM there.
#[test]
fn a_write_of_another_chips_twhnm_faults() {
    let mut mcu = idle(board());
    let what = "a write of the reserved bit 3 of TWSCRB, which other chips have as TWHNM";
    assert_eq!(write(&mut mcu, TWSCRB, 1 << 3), Err(undefined("TWI", what)));
}
