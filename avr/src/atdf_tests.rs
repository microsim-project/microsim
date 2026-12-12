//! Our ATmega328P against Microchip's description of it, the ATDF in the
//! `resources` submodule. A disagreement is a mistake in one of the two:
//! the datasheet decides which.

use std::collections::{BTreeMap, BTreeSet};
use std::path::Path;

use microsim_atdf::Device;

use super::atmega328p::{FLASH_WORDS, RAM_END, RAM_START, RXD_BIT, Standalone, TXD_BIT};
use super::{registers, timer0, usart};

/// The ATmega328P's ATDF. Panics, saying how to fetch it, if the submodule
/// is missing: a test that skips would pass without checking anything.
fn atdf() -> Device {
    let path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../resources/microchip/ATmega_DFP/atdf/ATmega328P.atdf");
    let xml = std::fs::read_to_string(&path).unwrap_or_else(|error| {
        panic!(
            "cannot read {}: {error}. Fetch it with `git submodule update --init resources`",
            path.display()
        )
    });
    microsim_atdf::parse(&xml).unwrap()
}

#[test]
fn memories_match() {
    let device = atdf();
    let prog = device.address_space("prog").unwrap();
    assert_eq!(prog.size, 2 * FLASH_WORDS as u32, "flash, in bytes");
    let data = device.address_space("data").unwrap();
    let ram = data.segment("IRAM").unwrap();
    assert_eq!((ram.start, ram.start + ram.size - 1), (RAM_START.into(), RAM_END.into()));
    let io = data.segment("MAPPED_IO").unwrap();
    assert_eq!(
        (io.start, io.start + io.size),
        (0x20, RAM_START.into()),
        "I/O ends where RAM starts"
    );
}

/// Every I/O register's name and address. The ATDF lists a register of two
/// bytes once, such as `TCNT1`, where the datasheet's register summary, and
/// our table, name its bytes `TCNT1L` and `TCNT1H`.
#[test]
fn io_register_names_match() {
    let mut theirs = BTreeMap::new();
    for placed in atdf().registers("data") {
        let name = &placed.register.name;
        match placed.register.size {
            1 => {
                theirs.insert(placed.address, name.clone());
            }
            2 => {
                theirs.insert(placed.address, format!("{name}L"));
                theirs.insert(placed.address + 1, format!("{name}H"));
            }
            size => panic!("{name} has {size} bytes"),
        }
    }
    let mut disagreements = Vec::new();
    for addr in 0x20..u32::from(RAM_START) {
        let ours = registers::name(addr as u16);
        let atdf = theirs.get(&addr).map(String::as_str);
        if ours != atdf {
            disagreements.push(format!("{addr:#04x}: ours {ours:?}, ATDF {atdf:?}"));
        }
    }
    assert!(disagreements.is_empty(), "{}", disagreements.join("\n"));
    assert!(
        theirs.keys().all(|&addr| (0x20..u32::from(RAM_START)).contains(&addr)),
        "every register the ATDF places in data memory is an I/O register"
    );
}

#[test]
fn interrupt_vectors_match() {
    let device = atdf();
    let vector = |name| device.interrupt(name).unwrap().index;
    assert_eq!(vector("TIMER0_COMPA"), timer0::VECTOR_COMPA);
    assert_eq!(vector("TIMER0_COMPB"), timer0::VECTOR_COMPB);
    assert_eq!(vector("TIMER0_OVF"), timer0::VECTOR_OVF);
    assert_eq!(vector("USART_RX"), usart::VECTOR_RX);
    assert_eq!(vector("USART_UDRE"), usart::VECTOR_UDRE);
    assert_eq!(vector("USART_TX"), usart::VECTOR_TX);
}

#[test]
fn the_usart_uses_the_same_pins() {
    let device = atdf();
    let usart = device.peripheral("USART0").unwrap();
    let pad = |group| &usart.signals.iter().find(|signal| signal.group == group).unwrap().pad;
    assert_eq!(pad("TXD"), &format!("PD{TXD_BIT}"));
    assert_eq!(pad("RXD"), &format!("PD{RXD_BIT}"));
}

/// The pins of the three ports, and no others.
#[test]
fn the_chip_has_the_ports_pins() {
    let device = atdf();
    let theirs: BTreeSet<String> = ["PORTB", "PORTC", "PORTD"]
        .into_iter()
        .flat_map(|port| &device.peripheral(port).unwrap().signals)
        .filter(|signal| signal.group == "P")
        .map(|signal| signal.pad.clone())
        .collect();
    let mcu = Standalone::new(16_000_000);
    let ours: BTreeSet<String> = mcu.pins().map(|(name, _)| name.to_owned()).collect();
    assert_eq!(ours, theirs);
}
