//! What we know of the ATmega328P from its datasheet against Microchip's
//! description of it, the ATDF the chip is built from. A disagreement is a
//! mistake in one of the two: the datasheet decides which.

use std::collections::BTreeSet;
use std::path::Path;

use microsim_atdf::Device;

use super::atmega328p::{FLASH_WORDS, RAM_END, RAM_START, Standalone};
use super::{timer0, usart};

/// The ATmega328P's ATDF, the copy that comes with the crate.
fn atdf() -> Device {
    microsim_atdf::parse(include_str!("../atdf/ATmega328P.atdf")).unwrap()
}

/// The ATDFs that come with the crate are the pack's, unchanged. Panics,
/// saying how to fetch the pack, if the submodule is missing: a test that
/// skips would pass without checking anything.
#[test]
fn the_copies_are_the_packs() {
    let crate_dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    let pack = crate_dir.join("../../resources/microchip/ATmega_DFP");
    for (copy, original) in [
        ("atdf/ATmega328P.atdf", "atdf/ATmega328P.atdf"),
        ("atdf/ATmega168P.atdf", "atdf/ATmega168P.atdf"),
        ("atdf/LICENSE.txt", "LICENSE.txt"),
    ] {
        let original = pack.join(original);
        let theirs = std::fs::read(&original).unwrap_or_else(|error| {
            panic!(
                "cannot read {}: {error}. Fetch it with `git submodule update --init resources`",
                original.display()
            )
        });
        let ours = std::fs::read(crate_dir.join(copy)).unwrap();
        assert!(ours == theirs, "{copy} differs from {}", original.display());
    }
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
