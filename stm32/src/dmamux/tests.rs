//! DMAMUX tests, on a whole STM32C031, with the registers read and written as
//! a debugger would.

use microsim_arm::mcu::Standalone;
use microsim_core::{ComponentFault, Fault};

use super::*;
use crate::stm32c031::{Config, device};
use crate::testing::in_u1;

const DMAMUX: u32 = 0x4002_0800;
const RCC_AHBENR: u32 = 0x4002_1038;
/// RCC_AHBENR's DMA1EN, which clocks DMA1 and the DMAMUX, and FLASHEN, on
/// after reset. RM0490 rev 6 section 6.4.13.
const DMA1EN: u32 = 1 << 0;
const FLASHEN: u32 = 1 << 8;

/// The DMAMUX refusing something it does not model.
fn refused<T>(what: &'static str) -> Result<T, Fault> {
    Err(in_u1(ComponentFault::Peripheral {
        peripheral: "DMAMUX".into(),
        fault: PeripheralFault::Unmodelled { what },
    }))
}

/// A C031 with the DMAMUX clocked.
fn bench() -> Standalone {
    let config = Config::new(device()).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.write(RCC_AHBENR, Size::Word, DMA1EN | FLASHEN).unwrap();
    mcu
}

fn read(mcu: &mut Standalone, offset: u32) -> u32 {
    mcu.read(DMAMUX + offset, Size::Word).unwrap()
}

fn write(mcu: &mut Standalone, offset: u32, value: u32) -> Result<(), Fault> {
    mcu.write(DMAMUX + offset, Size::Word, value)
}

/// The offsets of the registers of a C031's DMAMUX.
const OFFSETS: [u32; 11] = [0x00, 0x04, 0x08, 0x80, 0x84, 0x100, 0x104, 0x108, 0x10C, 0x140, 0x144];

/// Every register resets to 0.
///
/// RM0490 rev 6 section 12.6: "Reset value: 0x0000 0000" for each.
#[test]
fn the_registers_reset_to_zero() {
    let mut mcu = bench();
    for offset in OFFSETS {
        assert_eq!(read(&mut mcu, offset), 0, "{offset:#x}");
    }
}

/// DMAMUX_CxCR keeps a request line and the fields of synchronisation that
/// take effect only with SE or EGE, and each channel has its own.
///
/// RM0490 rev 6 section 12.6.1, and table 49: line 50 is usart1_rx_dma.
#[test]
fn a_channel_keeps_its_request_line() {
    let mut mcu = bench();
    let value = 0x1F << 24 | 0x1F << 19 | 0b11 << 17 | SOIE | 50;
    write(&mut mcu, 0x04, value).unwrap();
    assert_eq!(read(&mut mcu, 0x04), value);
    assert_eq!((read(&mut mcu, 0x00), read(&mut mcu, 0x08)), (0, 0));
}

/// The registers take byte, halfword and word accesses, and a narrower write
/// keeps the rest of the register.
///
/// RM0490 rev 6 section 12.6: "DMAMUX registers may be accessed per byte
/// (8-bit), half-word (16-bit), or word (32-bit)."
#[test]
fn the_registers_take_bytes_halfwords_and_words() {
    let mut mcu = bench();
    mcu.write(DMAMUX + 0x08, Size::Byte, 51).unwrap();
    mcu.write(DMAMUX + 0x0B, Size::Byte, 0x1F).unwrap();
    mcu.write(DMAMUX + 0x09, Size::Byte, 1).unwrap();
    assert_eq!(read(&mut mcu, 0x08), 0x1F00_0000 | SOIE | 51);
    mcu.write(DMAMUX + 0x0A, Size::Half, 0x0006).unwrap();
    assert_eq!(read(&mut mcu, 0x08), 0x0006_0000 | SOIE | 51);
    assert_eq!(mcu.read(DMAMUX + 0x0A, Size::Half), Ok(0x0006));
    assert_eq!(mcu.read(DMAMUX + 0x08, Size::Byte), Ok(51));
}

/// No request line, the request generator's lines, and the lines of
/// peripherals that the chip has may be chosen. A reserved line, or one whose
/// peripheral the chip does not have, is a fault.
///
/// RM0490 rev 6 section 12.4.4: "The null value in the field DMAREQ_ID
/// corresponds to no DMA request line selected." Table 49: lines 1 to 4 are
/// dmamux_gen0_dma to dmamux_gen3_dma, 6 to 9, 14, 15, 38 and 39 are reserved,
/// and 12 and 13 are I2C2's, which the C031 does not have (DS13867 rev 4 table
/// 2).
#[test]
fn a_request_line_has_to_exist() {
    let mut mcu = bench();
    let have = [0, 1, 4, 5, 10, 11, 16, 17, 20, 25, 32, 37, 44, 46, 47, 49, 50, 53];
    for line in have {
        assert_eq!(write(&mut mcu, 0x00, line), Ok(()), "line {line}");
    }
    let refusal = "a DMA request line that RM0490 rev 6 table 49 reserves, or whose peripheral \
                   the chip does not have";
    let lack = [6, 9, 12, 13, 14, 15, 18, 19, 26, 31, 38, 39, 40, 43, 54, 57, 58, 63];
    for line in lack {
        assert_eq!(write(&mut mcu, 0x00, line), refused(refusal), "line {line}");
    }
}

/// Synchronisation, event generation and the request generator are faults.
///
/// RM0490 rev 6 sections 12.6.1 and 12.6.4.
#[test]
fn synchronisation_and_generation_are_refused() {
    let mut mcu = bench();
    assert_eq!(
        write(&mut mcu, 0x00, SE),
        refused("the synchronisation of DMA requests (DMAMUX_CxCR SE)")
    );
    assert_eq!(
        write(&mut mcu, 0x00, EGE),
        refused("the DMAMUX's event generation (DMAMUX_CxCR EGE)")
    );
    assert_eq!(
        write(&mut mcu, 0x100, GE),
        refused("the DMAMUX request generator (DMAMUX_RGxCR GE)")
    );
}

/// DMAMUX_RGxCR keeps its fields, and each generator channel has its own.
///
/// RM0490 rev 6 section 12.6.4.
#[test]
fn a_generator_channel_keeps_its_fields() {
    let mut mcu = bench();
    let value = 0x1F << 19 | 0b11 << 17 | OIE | 0x1F;
    write(&mut mcu, 0x10C, value).unwrap();
    assert_eq!(read(&mut mcu, 0x10C), value);
    assert_eq!(read(&mut mcu, 0x100), 0);
}

/// The status registers are read-only and read 0, as no overrun flag rises,
/// and the clear registers are write-only.
///
/// RM0490 rev 6 sections 12.6.2, 12.6.3, 12.6.5 and 12.6.6: SOF and OF are "r",
/// CSOF and COF "w".
#[test]
fn the_flags_stay_clear() {
    let mut mcu = bench();
    for offset in [0x80, 0x140] {
        write(&mut mcu, offset, 0xFFFF_FFFF).unwrap();
        assert_eq!(read(&mut mcu, offset), 0);
    }
    write(&mut mcu, 0x84, 0b111).unwrap();
    write(&mut mcu, 0x144, 0b1111).unwrap();
    assert_eq!((read(&mut mcu, 0x84), read(&mut mcu, 0x144)), (0, 0));
}

/// Reserved bits are faults.
///
/// RM0490 rev 6 section 12.6: each register's other bits are "Reserved, must
/// be kept at reset value". Table 48 gives the C031 three channels, so
/// DMAMUX_CFR's CSOF3 and CSOF4 are not there.
#[test]
fn reserved_bits_are_refused() {
    let mut mcu = bench();
    for (offset, bit, register) in [
        (0x00, 1 << 6, "a reserved bit of DMAMUX_CxCR"),
        (0x00, 1 << 29, "a reserved bit of DMAMUX_CxCR"),
        (0x100, 1 << 5, "a reserved bit of DMAMUX_RGxCR"),
        (0x100, 1 << 24, "a reserved bit of DMAMUX_RGxCR"),
        (0x84, 1 << 3, "a reserved bit of DMAMUX_CFR"),
        (0x144, 1 << 4, "a reserved bit of DMAMUX_RGCFR"),
    ] {
        assert_eq!(write(&mut mcu, offset, bit), refused(register), "{offset:#x} {bit:#x}");
    }
}

/// The other offsets have no model, and neither do the channels the C031 does
/// not have.
#[test]
fn other_offsets_have_no_model() {
    let mut mcu = bench();
    for offset in [0x0C, 0x7C, 0x88, 0x110, 0x148] {
        let no_model = Err(in_u1(ComponentFault::Peripheral {
            peripheral: "DMAMUX".into(),
            fault: PeripheralFault::NoModel { register: None, offset },
        }));
        assert_eq!(mcu.read(DMAMUX + offset, Size::Word), no_model, "{offset:#x}");
    }
}

/// An access with the clock off is a fault.
///
/// RM0490 rev 6 section 6.4.13: DMA1EN is the "DMA1 and DMAMUX clock enable".
#[test]
fn accesses_need_the_clock() {
    let mut mcu = bench();
    mcu.write(RCC_AHBENR, Size::Word, FLASHEN).unwrap();
    let refusal = refused("a DMAMUX with its clock disabled in RCC");
    assert_eq!(mcu.read(DMAMUX, Size::Word), refusal);
}

/// A reset puts the registers back to 0.
///
/// RM0490 rev 6 section 12.6.
#[test]
fn a_reset_clears_the_registers() {
    let mut mcu = bench();
    write(&mut mcu, 0x00, 50).unwrap();
    write(&mut mcu, 0x100, 3).unwrap();
    mcu.reset(Reset::External).unwrap();
    mcu.write(RCC_AHBENR, Size::Word, DMA1EN | FLASHEN).unwrap();
    assert_eq!((read(&mut mcu, 0x00), read(&mut mcu, 0x100)), (0, 0));
}

/// A peripheral's requests have the lines that table 49 gives them.
///
/// RM0490 rev 6 table 49: line 16 is SPI1_RX, and 17 SPI1_TX.
#[test]
fn table_49_gives_a_request_its_line() {
    assert_eq!(request_line("SPI1", "RX"), Some(16));
    assert_eq!(request_line("SPI1", "TX"), Some(17));
    assert_eq!(request_line("SPI1", "CH1"), None);
    assert_eq!(request_signal(17).as_deref(), Some("SPI1_TX_DMA"));
}
