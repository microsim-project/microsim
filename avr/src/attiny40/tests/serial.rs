//! The SPI and the TWI slave on the ATtiny40's pins, chapters 16 and 17.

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

/// Table 10-10: as a master the SPI sends on PC4 with its clock on PC1, and
/// receives on PC2. Table 9-1: it takes vector 17.
#[test]
fn the_spi_sends_on_pc4_and_receives_on_pc2() {
    let mut mcu = interrupted(board(), |a| {
        a.sei();
        forever(a);
    });
    // SS, PC0, is an output so that its level does not matter.
    set(&mut mcu, DDRC, 1 << 4 | 1 << 1 | 1 << 0);
    wire(&mut mcu, ["PC4", "PC2"]);
    set(&mut mcu, SPCR, 1 << 7 | SPE | MSTR);
    set(&mut mcu, SPDR, 0xA7);
    step_to(&mut mcu, 16);
    assert_eq!(get(&mut mcu, SPDR), 0xA7);
    let net = mcu.pad("PC1").unwrap();
    let rises = mcu.nets().history(net).iter().filter(|(_, level)| *level == Level::High);
    assert_eq!(rises.count(), 8);
}

/// Section 26.1, an erratum of revision B: "When SPI is configured as a slave
/// and the MISO pin is configured as an output the pin output driver is
/// constantly enabled, even when the SS pin is high." Its workaround: "use the
/// DDRC2 bit of DDRC to control the MISO pin driver."
#[test]
fn a_deselected_slave_drives_miso_as_long_as_ddrc_has_it_an_output() {
    let mut mcu = idle(board());
    for pin in ["PC0", "PC1", "PC4"] {
        driver(&mut mcu, pin, Drive::High);
    }
    set(&mut mcu, SPCR, SPE);
    set(&mut mcu, DDRC, 1 << 2);
    mcu.run(10).unwrap();
    // Nothing says which level it has.
    assert_eq!(level(&mcu, "PC2"), Level::Unknown);
    set(&mut mcu, DDRC, 0);
    mcu.run(10).unwrap();
    assert_eq!(level(&mcu, "PC2"), Level::Floating);
}

/// A chip that answers as the slave 0x42, by its registers, and a controller
/// that writes `byte` to it over SCL on PC1 and SDA on PC4 (table 10-10).
/// Returns what was acknowledged, what TWSSRA had as the slave held SCL, and
/// the bytes received.
fn written_to(byte: u8) -> ([bool; 2], Vec<u8>, Vec<u8>) {
    // The TWI takes a clock of at least 16 times the bus's, for 100 kHz.
    let mut mcu = idle(board());
    unlock_set(&mut mcu, CLKPSR, 0).unwrap();
    set(&mut mcu, TWSA, 0x42 << 1);
    set(&mut mcu, TWSAM, 0);
    set(&mut mcu, TWSCRA, TWDIE | TWASIE | TWEN);
    let pins = i2c::Pins { scl: mcu.pad("PC1").unwrap(), sda: mcu.pad("PC4").unwrap() };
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
fn the_twi_slave_receives_on_pc1_and_pc4() {
    assert_eq!(written_to(0x5A), ([true; 2], vec![TWASIF, TWDIF], vec![0x5A]));
}

/// Section 17.5.2: TWSCRB's bit 3 is reserved. The ATtiny841 has TWHNM there.
#[test]
fn a_write_of_another_chips_twhnm_faults() {
    let mut mcu = idle(board());
    let what = "a write of the reserved bit 3 of TWSCRB, which other chips have as TWHNM";
    assert_eq!(write(&mut mcu, TWSCRB, 1 << 3), Err(undefined("TWI", what)));
}
