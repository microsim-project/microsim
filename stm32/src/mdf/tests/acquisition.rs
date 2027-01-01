//! Tests of the acquisition modes, the FIFO, its flags and the DMA requests.

use super::*;
use crate::dma::u5::DINC;
use crate::dma::u5::tests::{FIXED_WORDS, GPDMA, channel};

const fn mode(acqmod: u32) -> u32 {
    acqmod << 4
}

/// RM0456 rev 7 figure 372: "the acquisition sequence starts immediately", and
/// ends with DFLTEN.
#[test]
fn the_continuous_mode_runs_until_dflten_is_cleared() {
    let mut b = listening(HALF, LF);
    b.filter(SINC5, BARE, mode(0) | 4 << 20);
    assert_eq!(b.samples(5), [FULL; 5]);
    assert!(b.is_running());
    b.pass(10);
    assert_eq!(b.flags(), filter::RXNEF | filter::FTHF);
    b.set(reg::DFLTCR, 0);
    assert_eq!((b.flags(), b.is_running()), (0, false));
    b.pass(100);
    assert_eq!((b.flags(), b.get(reg::DFLTCR)), (0, 4 << 20));
}

/// RM0456 rev 7 figure 373: one sample for each time that DFLTEN is set, with
/// the filter reset in between, so that it is the first of a Sinc5.
#[test]
fn the_single_mode_gives_a_sample_at_a_time() {
    let first = {
        let mut b = listening(HALF, LF);
        b.filter(SINC5, BARE, mode(0)).sample()
    };
    let mut b = listening(HALF, LF);
    b.filter(SINC5, BARE, mode(1)).pass(2);
    assert!(b.is_running());
    for _ in 0..3 {
        assert_eq!(b.sample(), first);
        assert!(!b.is_running());
        b.pass(50);
        assert_eq!(b.flags(), 0);
        b.set(reg::DFLTCR, mode(1) | 1);
    }
}

/// RM0456 rev 7 figures 374 and 375: TRGO starts the filter, and "the trigger
/// is ignored if an acquisition is ongoing or if DFLTEN is set to 0".
#[test]
fn trgo_starts_an_acquisition() {
    for (acqmod, is_single) in [(2, false), (3, true)] {
        let mut b = listening(HALF, LF);
        b.set(reg::GCR, 1).pass(5).filter(SINC5, BARE, mode(acqmod)).pass(50);
        assert_eq!((b.is_running(), b.flags()), (false, 0));
        b.set(reg::GCR, 1).pass(3);
        assert!(b.is_running());
        b.sample();
        assert_eq!(b.is_running(), !is_single);
        b.pass(20);
        assert_eq!(b.flags() & filter::RXNEF != 0, !is_single);
        if is_single {
            b.set(reg::GCR, 1).sample();
        }
    }
}

/// RM0456 rev 7 figure 376: a window starts with the edge that TRGSENS selects
/// and ends with the other one. Each has its discarded samples.
#[test]
fn a_window_lasts_from_one_edge_to_the_other() {
    for (sense, [active, idle]) in
        [(0, [Drive::High, Drive::Low]), (TRGSENS, [Drive::Low, Drive::High])]
    {
        let (mut b, trigger) = with_trigger(listening(HALF, LF), idle);
        b.filter(SINC5, BARE, mode(4) | 2 << 12 | sense | 4 << 20).pass(20);
        assert!(!b.is_running());
        for _ in 0..2 {
            b.mcu.drive(trigger, active);
            b.pass(2);
            assert!(b.is_running());
            assert_eq!(b.samples(2), [FULL; 2]);
            b.mcu.drive(trigger, idle);
            b.pass(2);
            assert!(!b.is_running());
            b.pass(50);
            assert_eq!(b.flags(), 0);
        }
    }
}

/// NBDIS drops the first samples, in which the filter settles.
#[test]
fn nbdis_discards_the_first_samples() {
    let all = listening(HALF, LF).filter(SINC5, BARE, 0).samples(9);
    assert_eq!(all[4..], [FULL; 5]);
    assert!(all[0] < all[1] && all[3] < FULL);
    for count in [1, 3, 7] {
        let mut b = listening(HALF, LF);
        let samples = b.filter(SINC5, BARE, (count as u32) << 20).samples(2);
        assert_eq!(samples, all[count..count + 2]);
    }
}

/// RM0456 rev 7 section 40.4.9: SKPDLY drops bits of the stream, each of which
/// delays the samples by a period of its clock. SKPBF is set meanwhile.
#[test]
fn skpdly_skips_bits() {
    let mut b = bench();
    // One bit in eight is high, at a place that moves with the skipped bits.
    b.microphone("PB3", |n| [n % 8 == 0, false]);
    b.start(QUARTER, SPI).filter(7 << 8 | 4 << 4, BARE, 4 << 20);
    let settled = b.sample();
    assert_eq!(settled, -6 * 512);
    b.pass(8).set(reg::DLYCR, 100);
    assert_eq!(b.get(reg::DLYCR), ACTIVE | 100);
    // A write meanwhile changes nothing.
    b.set(reg::DLYCR, 3);
    assert_eq!(b.get(reg::DLYCR), ACTIVE | 100);
    while b.flags() & filter::RXNEF != 0 {
        b.get(reg::DFLTDR);
    }
    b.pass(90);
    assert_eq!((b.flags() & filter::RXNEF, b.get(reg::DLYCR)), (0, ACTIVE | 100));
    b.pass(12);
    assert_eq!(b.get(reg::DLYCR), 100);
    b.sample();
}

/// RM0456 rev 7 section 40.4.11: the FIFO has four samples, FTHF is set with
/// one or with two of them by FTH, and one that has no room sets DOVRF.
#[test]
fn the_fifo_has_four_samples() {
    for (fth, threshold) in [(0, 1), (filter::FTH, 2)] {
        let mut b = bench();
        b.microphone("PB3", |_| [true, true]);
        b.start(HALF, LF).filter(SINC5, BARE, fth);
        let expected = listening(HALF, LF).filter(SINC5, BARE, 0).samples(4);
        // A sample in 4 us.
        let mut seen = Vec::new();
        for _ in 0..30 {
            seen.push(b.flags());
            b.pass(1);
        }
        seen.dedup();
        let (one, two) = (filter::RXNEF, filter::RXNEF | filter::FTHF);
        let full = two | filter::DOVRF;
        let flags = if threshold == 1 { vec![0, two, full] } else { vec![0, one, two, full] };
        assert_eq!(seen, flags);
        assert_eq!(b.samples(4), expected);
        assert_eq!(b.flags() & filter::RXNEF, 0);
        b.set(reg::DFLTISR, filter::DOVRF);
        assert_eq!(b.flags() & filter::DOVRF, 0);
    }
}

#[test]
fn an_empty_fifo_is_not_read() {
    let addr = ADF1 + reg::DFLTDR;
    let fault = bench().mcu.read(addr, Size::Word).unwrap_err();
    assert_eq!(what(fault), "a read of DFLTxDR without a sample");
}

/// RM0456 rev 7 section 40.8: a sample has the upper 24 bits of ADF_DFLT0DR,
/// whose upper half-word can be read alone.
#[test]
fn a_half_word_has_the_upper_bits_of_a_sample() {
    let mut b = listening(HALF, LF);
    b.filter(SINC5 | 7 << 20, BARE, 4 << 20).pass(40);
    let sample = (FULL * 12) as u32;
    assert_eq!(b.get(reg::DFLTDR), sample << 8);
    assert_eq!(b.mcu.read(ADF1 + reg::DFLTDR + 2, Size::Half).unwrap(), sample >> 8);
    let fault = b.mcu.read(ADF1 + reg::DFLTDR, Size::Half).unwrap_err();
    assert_eq!(what(fault), "a read of the lower half-word of DFLTxDR");
}

/// RM0456 rev 7 table 403: the flags with their enables.
#[test]
fn a_flag_requests_the_interrupt_if_its_enable_is_set() {
    let mut b = listening(HALF, LF);
    b.filter(SINC5, BARE, filter::FTH).pass(4);
    for flags in [filter::FTHF, filter::DOVRF] {
        b.set(reg::DFLTIER, flags);
        assert!(!b.interrupt());
        while b.flags() & flags == 0 {
            b.pass(1);
        }
        assert!(b.interrupt());
        b.set(reg::DFLTIER, 0);
        assert!(!b.interrupt());
    }
}

/// RM0456 rev 7 table 137: request 98 of the GPDMA.
#[test]
fn the_dma_takes_the_samples() {
    const SRAM: u32 = 0x2000_1000;
    let expected = listening(HALF, LF).filter(SINC5, BARE, 0).samples(8);
    for fth in [0, filter::FTH] {
        let mut b = listening(HALF, LF);
        let source = ADF1 + reg::DFLTDR;
        channel(&mut b.mcu, GPDMA, 0, [FIXED_WORDS | DINC, 98, 32, source, SRAM]).unwrap();
        b.filter(SINC5, BARE, filter::DMAEN | fth).pass(60);
        let words: Vec<_> = (0..8).map(|n| b.peek(SRAM + 4 * n) as i32 >> 8).collect();
        assert_eq!(words, expected);
    }
}

#[test]
fn the_dma_has_no_request_without_dmaen() {
    const SRAM: u32 = 0x2000_1000;
    let mut b = listening(HALF, LF);
    b.poke(SRAM, 0x1234_5678);
    let source = ADF1 + reg::DFLTDR;
    channel(&mut b.mcu, GPDMA, 0, [FIXED_WORDS | DINC, 98, 32, source, SRAM]).unwrap();
    b.filter(SINC5, BARE, 0).pass(60);
    assert_eq!(b.peek(SRAM), 0x1234_5678);
}

/// RM0456 rev 7 section 40.4.9: DFLTEN starts the single mode again, and in the
/// synchronous modes only the trigger does.
#[test]
fn dflten_again_does_not_start_a_triggered_filter() {
    for acqmod in [2, 3] {
        let mut b = listening(HALF, LF);
        b.filter(SINC5, BARE, mode(acqmod)).pass(5).set(reg::DFLTCR, mode(acqmod) | 1).pass(50);
        assert_eq!((b.is_running(), b.flags()), (false, 0));
    }
}
