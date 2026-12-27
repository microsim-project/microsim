//! Tests of the CRC, RM0490 rev 6 section 27.5.14.

use super::target::{levels, pair};
use super::*;

/// The bytes of the check of the CRC catalogues.
const CHECK: &[u8] = b"123456789";

/// The bench as a controller of frames of 8 bits with CRCEN and the reset
/// polynomial, MOSI looped back to MISO.
fn with_crc8() -> Bench {
    let mut b = bench();
    b.set(reg::CR2, BYTES).set(reg::CR1, CONTROLLER | CRCEN | SPE);
    b
}

/// Send `bytes` a frame at a time, reading each back.
fn exchange(b: &mut Bench, bytes: &[u8]) -> Vec<u8> {
    let mut received = Vec::new();
    for &byte in bytes {
        b.send(byte);
        b.until(RXNE, true);
        received.push(b.receive());
    }
    b.until(BSY, false);
    received
}

/// Each frame goes into SPIx_TXCRCR as it goes out and into SPIx_RXCRCR as it
/// comes in. With the reset polynomial, 0x07, that is the CRC-8 whose check
/// over "123456789" is 0xF4.
///
/// RM0490 rev 6 section 27.5.14: "Two separate CRC calculators are implemented
/// in order to check the reliability of transmitted and received data." Section
/// 27.9.5: "The CRC polynomial (0x0007) is the reset value of this register."
/// Sections 27.9.6 and 27.9.7: "CRC calculation is done based on any CRC8
/// standard."
#[test]
fn the_crcs_take_each_frame_that_goes_out_and_comes_in() {
    let mut b = with_crc8();
    assert_eq!(b.read(reg::CRCPR), 0x0007);
    assert_eq!(exchange(&mut b, CHECK), CHECK);
    assert_eq!(b.read(reg::TXCRCR), 0xF4);
    assert_eq!(b.read(reg::RXCRCR), 0xF4);
    assert!(b.mcu.sim.findings().is_empty(), "{:?}", b.mcu.sim.findings());
}

/// With CRCL and frames of 16 bits, the CRC has 16 bits. With the polynomial
/// 0x8005 that is CRC-16/UMTS, 0x95FD over "12345678".
///
/// RM0490 rev 6 sections 27.9.6 and 27.9.7: "The entire 16-bits of this
/// register are considered when a 16-bit CRC frame format is selected".
#[test]
fn with_crcl_the_crc_has_16_bits() {
    let mut b = bench();
    b.set(reg::CR2, SIXTEEN).set(reg::CRCPR, 0x8005);
    b.set(reg::CR1, CONTROLLER | CRCEN | CRCL | SPE);
    for pair in b"12345678".chunks(2) {
        b.set(reg::DR, u32::from(u16::from_be_bytes([pair[0], pair[1]])));
        b.until(RXNE, true);
        b.read(reg::DR);
    }
    b.until(BSY, false);
    assert_eq!(b.read(reg::TXCRCR), 0x95FD);
    assert_eq!(b.read(reg::RXCRCR), 0x95FD);
}

/// CRCNEXT sends SPIx_TXCRCR in a frame after the last of TXFIFO, MSB first,
/// and clears. The frame that comes in meanwhile goes to RXFIFO, and is checked
/// against SPIx_RXCRCR, which it is not part of.
///
/// RM0490 rev 6 section 27.5.14: "CRCNEXT bit has to be set in the SPIx_CR1
/// register to indicate that the CRC frame transaction follows after the
/// transaction of the currently processed data frame." "CRC calculation is
/// frozen during CRC transaction." "After the CRC reception, the CRC value is
/// stored in the RXFIFO".
#[test]
fn crcnext_sends_the_crc_after_the_last_frame() {
    let mut b = with_crc8();
    let written = b.now();
    b.send(0x31).set(reg::CR1, CONTROLLER | CRCEN | CRCNEXT | SPE);
    b.until(RXNE, true);
    assert_eq!(b.receive(), 0x31);
    b.until(RXNE, true);
    assert_eq!(b.receive(), 0x97);
    b.until(BSY, false);
    let crc_start = written + 1 + 16 * HALF;
    let captures = (0..8).map(|bit| crc_start + (2 * bit + 1) * HALF);
    assert_eq!(b.mosi_at(captures), bits(0x97));
    assert_eq!(b.read(reg::CR1) & CRCNEXT, 0);
    assert_eq!(b.read(reg::RXCRCR), 0x97);
    assert_eq!(b.read(reg::SR) & CRCERR, 0);
    assert!(b.mcu.sim.findings().is_empty(), "{:?}", b.mcu.sim.findings());
}

/// A CRC frame that is not SPIx_RXCRCR sets CRCERR, which requests the
/// interrupt with ERRIE. Writing 0 clears it, and writing 1 does not.
///
/// RM0490 rev 6 section 27.5.11: "The CRCERR flag in the SPIx_SR register is
/// set if the value received in the shift register does not match the receiver
/// SPIx_RXCRCR value." Section 27.9.2, ERRIE: "an interrupt when an error
/// condition occurs (CRCERR, OVR, MODF in SPI mode". Section 27.9.3: "cleared
/// by software writing 0".
#[test]
fn a_crc_that_does_not_match_sets_crcerr() {
    let mut b = board(on_c031(), SLEEP);
    b.set_up();
    b.set(reg::CR2, BYTES | ERRIE).set(reg::CR1, CONTROLLER | CRCEN | SPE);
    let start = b.now() + 1;
    b.answer(b.miso, start, &[0x31, 0x96]);
    b.send(0x31).set(reg::CR1, CONTROLLER | CRCEN | CRCNEXT | SPE);
    b.until(RXNE, true);
    assert_eq!(b.receive(), 0x31);
    assert_eq!(b.read(reg::SR) & CRCERR, 0);
    let crc = b.until(RXNE, true);
    assert_eq!(b.receive(), 0x96);
    assert_ne!(b.read(reg::SR) & CRCERR, 0);
    assert!(b.requested(crc + 1));
    b.set(reg::SR, CRCERR);
    assert_ne!(b.read(reg::SR) & CRCERR, 0);
    b.set(reg::SR, 0);
    assert_eq!(b.read(reg::SR) & CRCERR, 0);
}

/// The first data frame after the CRC's starts both CRCs again from 0.
///
/// RM0490 rev 6 section 27.5.14: "The SPIx_TXCRC and SPIx_RXCRC values are
/// cleared automatically when new data is sampled after a CRC phase."
#[test]
fn a_frame_after_the_crc_starts_the_crcs_again() {
    let mut b = with_crc8();
    b.send(0x31).set(reg::CR1, CONTROLLER | CRCEN | CRCNEXT | SPE);
    b.until(RXNE, true);
    b.receive();
    b.until(RXNE, true);
    b.receive();
    assert_eq!(exchange(&mut b, &[0xA5]), [0xA5]);
    assert_eq!(b.read(reg::TXCRCR), 0x72);
    assert_eq!(b.read(reg::RXCRCR), 0x72);
}

/// Setting CRCEN clears the CRCs.
///
/// RM0490 rev 6 section 27.9.6: "This register is reset when the CRCEN bit in
/// SPIx_CR1 register is written to 1."
#[test]
fn setting_crcen_clears_the_crcs() {
    let mut b = with_crc8();
    exchange(&mut b, &[0xA5]);
    b.set(reg::CR1, CONTROLLER | CRCEN).set(reg::CR1, CONTROLLER);
    b.set(reg::CR1, CONTROLLER | CRCEN);
    assert_eq!(b.read(reg::TXCRCR), 0);
    assert_eq!(b.read(reg::RXCRCR), 0);
}

/// A read of the CRCs with BSY set is a finding.
///
/// RM0490 rev 6 sections 27.9.6 and 27.9.7: "A read to this register when the
/// BSY Flag is set could return an incorrect value."
#[test]
fn reading_a_crc_while_busy_is_a_finding() {
    let mut b = with_crc8();
    b.mcu.sim.allow(FindingKind::UndefinedRegister);
    b.send(0xA5);
    let next = b.now() + 2;
    b.at(next).read(reg::TXCRCR);
    let findings = b.mcu.sim.findings();
    assert_eq!(findings.len(), 1, "{findings:?}");
    assert!(matches!(findings[0].kind, FindingKind::UndefinedRegister), "{findings:?}");
}

/// A target takes the CRC in as a controller does, and sends SPIx_TXCRCR with
/// CRCNEXT once TXFIFO is empty.
///
/// RM0490 rev 6 section 27.5.14: "The calculation is processed on the sampling
/// clock edge defined by the CPHA and CPOL bits".
#[test]
fn a_target_sends_and_checks_the_crc() {
    let mut p = pair(CRCEN, BYTES);
    p.b.send(0xA5).set(reg::CR1, CRCEN | CRCNEXT | SPE);
    let start = p.select() + 8;
    let captures = p.clock(start, &[bits(0x3C), bits(0xB4)].concat());
    p.b.until(RXNE, true);
    assert_eq!(p.b.receive(), 0x3C);
    p.b.until(RXNE, true);
    assert_eq!(p.b.receive(), 0xB4);
    assert_eq!(p.miso(&captures), levels(&[bits(0xA5), bits(0x72)].concat()));
    assert_eq!(p.b.read(reg::SR) & CRCERR, 0);
    assert_eq!(p.b.read(reg::CR1) & CRCNEXT, 0);
    p.clean();
}

/// What section 27.5.14 leaves open, or the model does not have, is a fault:
/// frames other than of 8 or 16 bits, a CRC of another length than its frames,
/// an even polynomial, LSBFIRST, TI mode, the receive-only modes and the DMA.
/// So are CRCNEXT without CRCEN or once the last frame has ended, and changing
/// CRCEN, CRCL or the polynomial while SPE is set.
///
/// RM0490 rev 6 section 27.5.14: "For all the other data frame lengths, no CRC
/// is available." "The polynomial value should only be odd. No even values are
/// supported." Section 27.9.1 has CRCEN and CRCL "written only when SPI is
/// disabled (SPE = ‘0’)".
#[test]
fn crc_settings_the_model_does_not_have_are_faults() {
    let cases: &[(u32, u32, u32, &str)] = &[
        (0, 6 << 8, 7, "an SPI's CRC (CRCEN) with frames other than of 8 or 16 bits"),
        (CRCL, BYTES, 7, "an SPI's CRC (CRCEN) with a length (CRCL) other than that of the frames"),
        (0, SIXTEEN, 7, "an SPI's CRC (CRCEN) with a length (CRCL) other than that of the frames"),
        (0, BYTES, 6, "an SPI's CRC (CRCEN) with an even SPIx_CRCPR"),
        (LSBFIRST, BYTES, 7, "an SPI's CRC (CRCEN) with LSBFIRST set"),
        (0, BYTES | FRF, 7, "an SPI's CRC (CRCEN) in TI mode (FRF)"),
        (
            RXONLY,
            BYTES,
            7,
            "an SPI's CRC (CRCEN) in a receive-only mode (RXONLY, BIDIMODE without BIDIOE)",
        ),
        (0, BYTES | TXDMAEN, 7, "an SPI's CRC (CRCEN) with the DMA (TXDMAEN, RXDMAEN)"),
    ];
    for &(cr1, cr2, polynomial, what) in cases {
        let mut b = bench();
        b.set(reg::CR2, cr2).set(reg::CRCPR, polynomial);
        assert_eq!(b.write(reg::CR1, CONTROLLER | CRCEN | cr1 | SPE), refused(what), "{what}");
    }
    let mut b = bench();
    b.set(reg::CR2, BYTES);
    assert_eq!(b.write(reg::CR1, CONTROLLER | CRCNEXT), refused("CRCNEXT without CRCEN"));
    let mut b = with_crc8();
    assert_eq!(
        b.write(reg::CR1, CONTROLLER | CRCEN | CRCNEXT | SPE),
        refused("setting CRCNEXT once the last frame has ended")
    );
    assert_eq!(
        b.write(reg::CR1, CONTROLLER | CRCEN | CRCL | SPE),
        refused("changing CRCEN or CRCL while SPE is set")
    );
    assert_eq!(
        b.write(reg::CRCPR, 0x31),
        refused("changing SPIx_CRCPR while SPE and CRCEN are set")
    );
    assert_eq!(
        b.write(reg::CR2, BYTES | RXDMAEN),
        refused("an SPI's CRC (CRCEN) with the DMA (TXDMAEN, RXDMAEN)")
    );
}
