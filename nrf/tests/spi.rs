//! The SPIs without DMA. 4413_417 v1.11 section 6.24.

use microsim_core::sim::net::Level;
use microsim_nrf::nrf52840::Standalone;

use crate::chip::{Bus, idle, level, skip, trace, until, wire};

const SPI0: u32 = 0x4000_3000;
const SPI1: u32 = 0x4000_4000;
const SPI2: u32 = 0x4002_3000;

const READY: u32 = 0x108;
const INTENSET: u32 = 0x304;
const ENABLE: u32 = 0x500;
const PSEL_SCK: u32 = 0x508;
const PSEL_MOSI: u32 = 0x50C;
const PSEL_MISO: u32 = 0x510;
const RXD: u32 = 0x518;
const TXD: u32 = 0x51C;
const FREQUENCY: u32 = 0x524;
const CONFIG: u32 = 0x554;

const M8: u32 = 0x8000_0000;
/// The cycles of a byte at 8 MHz.
const BYTE: u64 = 64;
/// tSPI,START, 1 µs.
const DELAY: u64 = 64;

const P0: u32 = 0x5000_0000;

/// A chip whose SPI at `base` is enabled at 8 MHz, with SCK on P0.13, and MOSI
/// on P0.14 wired to MISO on P0.15.
fn enabled(base: u32) -> Standalone {
    let mut mcu = idle();
    // An output whose input buffer is connected, and an input.
    mcu.set(P0 + 0x700 + 4 * 13, 1);
    mcu.set(P0 + 0x700 + 4 * 15, 0);
    for (register, value) in
        [(PSEL_SCK, 13), (PSEL_MOSI, 14), (PSEL_MISO, 15), (FREQUENCY, M8), (ENABLE, 1)]
    {
        mcu.set(base + register, value);
    }
    wire(&mut mcu, "P0.14", "P0.15");
    until(&mut mcu, 1000);
    mcu
}

/// Whether READY has come, which is cleared.
fn ready(mcu: &mut Standalone, base: u32) -> bool {
    let came = mcu.get(base + READY) == 1;
    mcu.set(base + READY, 0);
    came
}

/// Section 6.24.3.1: the "time from writing TXD register to transmission
/// started" is 1 µs. Section 6.24.1.3: a READY event is generated "every time a
/// new byte is moved to the RXD register".
#[test]
fn a_byte_written_to_txd_is_sent_and_another_received() {
    for (base, irq) in [(SPI0, 3), (SPI1, 4), (SPI2, 35)] {
        let mut mcu = enabled(base);
        mcu.set(base + INTENSET, 1 << 2);
        let start = mcu.cycles() + DELAY;
        mcu.set(base + TXD, 0xA6);
        until(&mut mcu, start);
        let [sck, mosi] = trace(&mut mcu, ["P0.13", "P0.14"], BYTE);
        assert_eq!(sck, "00001111".repeat(8));
        assert_eq!(mosi.chars().step_by(8).collect::<String>(), "10100110");
        assert_eq!(mcu.get(base + READY), 0);
        until(&mut mcu, start + BYTE);
        assert_eq!(mcu.get(base + READY), 1);
        assert_eq!(mcu.get(base + RXD), 0xA6);
        assert_eq!(level(&mcu, "P0.13"), Level::Low);
        assert!(mcu.requested(irq));
    }
}

/// Section 6.24.1.3: "the second byte can be written to the TXD register
/// immediately after the first one." Figure 160: the READY event of a byte that
/// comes while RXD is unread "is delayed" until that is read.
#[test]
fn both_registers_are_double_buffered() {
    let mut mcu = enabled(SPI0);
    let start = mcu.cycles() + DELAY;
    mcu.set(SPI0 + TXD, 0x11);
    mcu.set(SPI0 + TXD, 0x22);
    until(&mut mcu, start + BYTE);
    assert!(ready(&mut mcu, SPI0));
    mcu.set(SPI0 + TXD, 0x33);
    until(&mut mcu, start + 2 * BYTE);
    assert!(!ready(&mut mcu, SPI0));
    assert_eq!(mcu.get(SPI0 + RXD), 0x11);
    assert!(ready(&mut mcu, SPI0));
    assert_eq!(mcu.get(SPI0 + RXD), 0x22);
    assert!(!ready(&mut mcu, SPI0));
    until(&mut mcu, start + 3 * BYTE);
    assert!(ready(&mut mcu, SPI0));
    assert_eq!(mcu.get(SPI0 + RXD), 0x33);
}

/// Section 6.24.1.1: "The SCK must always be connected to a pin, and that pin's
/// input buffer must always be connected for the SPI to work."
#[test]
fn sck_needs_its_input_buffer() {
    let mut mcu = enabled(SPI0);
    mcu.set(P0 + 0x700 + 4 * 13, 3);
    assert!(mcu.try_set(SPI0 + TXD, 0).is_err());
}

/// Section 6.24.1.2: "Disabling a peripheral that has the same ID as the SPI
/// will not reset any of the registers that are shared with the SPI."
#[test]
fn the_shared_registers_survive_a_change_of_the_interface() {
    let mut mcu = enabled(SPI0);
    mcu.set(SPI0 + CONFIG, 6);
    mcu.set(SPI0 + ENABLE, 0);
    mcu.set(SPI0 + ENABLE, 7);
    let shared = [PSEL_SCK, PSEL_MOSI, PSEL_MISO, FREQUENCY, CONFIG];
    assert_eq!(shared.map(|register| mcu.get(SPI0 + register)), [13, 14, 15, M8, 6]);
}

/// What the document does not define.
#[test]
fn what_the_document_leaves_open_is_a_fault() {
    let mut mcu = enabled(SPI0);
    assert!(mcu.try_get(SPI0 + RXD).is_err());
    let mut mcu = enabled(SPI0);
    // START of the SPIM.
    assert!(mcu.try_set(SPI0 + 0x010, 1).is_err());
    let mut mcu = enabled(SPI0);
    mcu.set(SPI0 + TXD, 1);
    mcu.set(SPI0 + TXD, 2);
    assert!(mcu.try_set(SPI0 + TXD, 3).is_err());
    let mut mcu = enabled(SPI0);
    mcu.set(SPI0 + TXD, 1);
    assert!(mcu.try_set(SPI0 + ENABLE, 0).is_err());
    let mut mcu = enabled(SPI0);
    for byte in 0..3 {
        mcu.set(SPI0 + TXD, byte);
        skip(&mut mcu, DELAY + BYTE - 1);
        let ends = mcu.time_of_cycle(mcu.cycles() + 3);
        assert_eq!(mcu.advance_to(ends).is_err(), byte == 2);
    }
}
