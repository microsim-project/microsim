//! Tests of the MDF's interleaved-transfer mode: RM0456 rev 7 section 39.4.13.

use super::motor::{ONE, SINC1, mdf};
use super::*;
use crate::dma::u5::DINC;
use crate::dma::u5::tests::{FIXED_WORDS, GPDMA, channel};

const TOGETHER: u32 = 1 << 4;
const SYNCHRONOUS: u32 = 2 << 4;

/// Two microphones on SDI0, one for each edge of CCK0, whose samples are 4 and
/// -2, with a filter for each.
fn stereo(cr: [u32; 2]) -> Bench {
    let mut b = mdf();
    b.sender(["PB8", "PB1"], |n| [n % 10 < 7, n % 10 < 4]);
    b.start(HALF, LF).set(ONE + reg::BSMXCR, 1);
    b.set(reg::GCR, TOGETHER);
    for (path, cr) in [(0, cr[0]), (ONE, cr[1])] {
        b.set(path + reg::DFLTCICR, SINC1).set(path + reg::DFLTRSFR, BARE);
        b.set(path + reg::DFLTCR, cr | SYNCHRONOUS | 1);
    }
    b.pass(3);
    b
}

fn flags(b: &mut Bench) -> [u32; 2] {
    [b.get(reg::DFLTISR), b.get(ONE + reg::DFLTISR)]
}

/// "The samples provided by DFLT0 and DFLT1 are read from MDF_DFLT0DR", and
/// FTHF "is released when the first data is read".
#[test]
fn the_samples_of_both_filters_are_read_in_turn() {
    let mut b = stereo([0, 0]);
    let (one, ready) = (filter::RXNEF, filter::RXNEF | filter::FTHF);
    assert_eq!(flags(&mut b), [0, 0]);
    b.set(reg::GCR, TOGETHER | 1).pass(8);
    for expected in [4, -2, 4, -2] {
        if expected == 4 {
            assert_eq!(flags(&mut b), [ready, one]);
        } else {
            assert_eq!(flags(&mut b)[1], one);
            assert_eq!(flags(&mut b)[0] & filter::FTHF, 0);
        }
        assert_eq!(b.get(reg::DFLTDR) as i32 >> 8, expected);
        if expected == -2 {
            b.pass(5);
        }
    }
    let fault = b.mcu.read(b.base + ONE + reg::DFLTDR, Size::Word).unwrap_err();
    assert_eq!(what(fault), "a read of the data register of an interleaved filter of an MDF");
}

/// "When both RXFIFOs are no longer empty, the MDF generates two DMA requests":
/// those of DFLT0, 92 in RM0456 rev 7 table 137, with its DMAEN alone. Without
/// the mode, DFLT1 has 93.
#[test]
fn one_dma_channel_takes_the_samples_of_both_filters() {
    const SRAM: u32 = 0x2000_1000;
    let mut b = stereo([filter::DMAEN, 0]);
    let source = b.base + reg::DFLTDR;
    channel(&mut b.mcu, GPDMA, 0, [FIXED_WORDS | DINC, 92, 32, source, SRAM]).unwrap();
    b.set(reg::GCR, TOGETHER | 1).pass(40);
    let samples: Vec<_> = (0..8).map(|n| b.peek(SRAM + 4 * n) as i32 >> 8).collect();
    assert_eq!(samples, [4, -2, 4, -2, 4, -2, 4, -2]);

    let mut b = stereo([0, filter::DMAEN]);
    b.set(ONE + reg::DFLTCR, 0).set(reg::DFLTCR, 0).pass(3).set(reg::GCR, 0);
    let source = b.base + ONE + reg::DFLTDR;
    channel(&mut b.mcu, GPDMA, 0, [FIXED_WORDS | DINC, 93, 16, source, SRAM]).unwrap();
    b.set(ONE + reg::DFLTCR, filter::DMAEN | SYNCHRONOUS | 1).pass(3);
    b.set(reg::GCR, 1).pass(40);
    let samples: Vec<_> = (0..4).map(|n| b.peek(SRAM + 4 * n) as i32 >> 8).collect();
    assert_eq!(samples, [-2; 4]);
}

/// "When one of the filter working in interleaved-transfer mode is disabled,
/// the data transfer [...] is stopped immediately".
#[test]
fn a_disabled_filter_stops_both() {
    let mut b = stereo([0, 0]);
    b.set(reg::GCR, TOGETHER | 1).pass(8);
    b.get(reg::DFLTDR);
    b.set(ONE + reg::DFLTCR, 0).pass(20);
    assert_eq!(flags(&mut b)[0] & filter::FTHF, 0);
    assert_eq!(flags(&mut b)[1], 0);
}

/// "all filters must select the same ACQMOD[2:0] (must be equal to 010 or
/// 011), the same trigger source and the same trigger sensitivity", and "must
/// have the same configuration".
#[test]
fn the_filters_need_the_same_configuration() {
    let fault = "an interleaved filter of an MDF without a synchronous mode (MDF_GCR ILVNB)";
    for acqmod in [0, 1, 4, 5] {
        let mut b = mdf();
        b.start(HALF, LF).set(reg::GCR, TOGETHER);
        assert_eq!(b.refused(reg::DFLTCR, acqmod << 4 | 1), fault);
    }
    let fault = "interleaved filters of an MDF with other configurations (MDF_GCR ILVNB)";
    for (register, value, cr) in [
        (reg::DFLTCICR, SINC1 + (1 << 8), 2 << 4),
        (reg::DFLTRSFR, 0, 2 << 4),
        (reg::DFLTINTR, 1 << 4, 2 << 4),
        (reg::DFLTIER, 0, 3 << 4),
        (reg::DFLTIER, 0, 2 << 4 | 1 << 20),
        (reg::DFLTIER, 0, 2 << 4 | 2 << 12),
    ] {
        let mut b = stereo([0, 0]);
        b.set(ONE + reg::DFLTCR, 0).pass(3).set(ONE + register, value);
        assert_eq!(b.refused(ONE + reg::DFLTCR, cr | 1), fault, "{register:#x} {cr:#x}");
    }
    // The gain may be another, and so may what is for the transfer.
    let mut b = stereo([0, 0]);
    b.set(ONE + reg::DFLTCR, 0).pass(3).set(ONE + reg::DFLTCICR, SINC1 | 2 << 20);
    b.set(ONE + reg::DFLTCR, 2 << 4 | filter::FTH | 1);
}

/// A filter that starts anew has the samples start with those of DFLT0.
#[test]
fn a_restart_begins_with_the_first_filter() {
    let mut b = stereo([0, 0]);
    b.set(reg::GCR, TOGETHER | 1).pass(8);
    assert_eq!(b.get(reg::DFLTDR) as i32 >> 8, 4);
    for path in [0, ONE] {
        b.set(path + reg::DFLTCR, 0).pass(3).set(path + reg::DFLTCR, SYNCHRONOUS | 1);
    }
    b.pass(3).set(reg::GCR, TOGETHER | 1).pass(8);
    assert_eq!([b.get(reg::DFLTDR), b.get(reg::DFLTDR)].map(|sample| sample as i32 >> 8), [4, -2]);
}
