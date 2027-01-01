//! Tests of the FIFO, the flags, the interrupt and the DMA requests.

use super::*;
use crate::dma::u5::tests::{FIXED_WORDS, GPDMA, channel};
use crate::dma::u5::{DINC, DREQ, SINC};

const SRAM: u32 = 0x2000_1000;

/// RM0456 rev 7 sections 69.4.9 and 69.6.7: FLVL and FREQ by the samples in the
/// FIFO of a transmitter, and the samples below which FREQ is set for each
/// threshold of FTH.
#[test]
fn the_fifo_of_a_transmitter_asks_for_samples() {
    let levels = [0, 1, 1, 2, 2, 3, 3, 4, 5];
    for (threshold, until) in [(0, 1), (1, 3), (2, 5), (3, 7), (4, 8)] {
        let mut b = bench();
        b.set(A, reg::CR2, threshold);
        for (words, level) in (0..).zip(levels) {
            let freq = if words < until { FREQ } else { 0 };
            assert_eq!(b.get(A, reg::SR), level << 16 | freq, "{threshold} {words}");
            b.set(A, reg::DR, 0);
        }
        // "A write to this register loads the FIFO provided the FIFO is not
        // full."
        assert_eq!(b.level(A), 5);
    }
}

/// The same for a receiver, and the samples from which FREQ is set.
#[test]
fn the_fifo_of_a_receiver_offers_its_samples() {
    let levels = [0, 1, 2, 2, 3, 3, 4, 4, 5];
    for (threshold, from) in [(0, 1), (1, 2), (2, 4), (3, 6), (4, 8)] {
        let mut b = bench();
        b.speaker(A, i2s::Format::i2s(16, 16), (0..4).map(|n| vec![n, n + 10]).collect());
        b.setup(A, RECEIVES, I2S, STEREO).set(A, reg::CR2, threshold).enable(A).pass(4 * 32 + 5);
        for (words, level) in (0..9).zip(levels).rev() {
            let freq = if words >= from { FREQ } else { 0 };
            assert_eq!(b.get(A, reg::SR), level << 16 | freq, "{threshold} {words}");
            if words > 0 {
                b.take(A, 1);
            }
        }
    }
}

/// RM0456 rev 7 section 69.5 table 715: each flag with its enable in SAI_xIM.
#[test]
fn a_flag_requests_the_interrupt_if_its_enable_is_set() {
    let mut b = bench();
    b.setup(B, SENDS, I2S, STEREO).set(B, reg::IM, FREQ);
    assert!(b.interrupt());
    b.fill(B, &[1]);
    assert!(!b.interrupt());
    b.set(B, reg::IM, OVRUDR).enable(B).pass(40);
    assert!(b.interrupt());
    b.set(B, reg::IM, 0);
    assert!(!b.interrupt());
    b.set(B, reg::IM, OVRUDR);
    // Without a sample, each frame sets the flag again.
    b.set(B, reg::CLRFR, !OVRUDR);
    assert!(b.interrupt());
    b.set(B, reg::CLRFR, OVRUDR);
    assert!(!b.interrupt());
}

/// RM0456 rev 7 sections 69.4.6 and 69.4.14: without NODIV, a master whose
/// frame is not "a power of 2, from 8 to 256" sets WCKCFG and clears SAIEN.
#[test]
fn a_wrong_frame_length_sets_wckcfg() {
    for (bits, is_right) in [(4, false), (8, true), (24, false), (64, true), (256, true)] {
        let mut b = bench();
        b.mcu.sim.allow(FindingKind::FloatingInput);
        b.setup(A, 0b010 << 5 | RECEIVE | 8 << 20, bits - 1, 1 << 16).enable(A);
        let expected = if is_right { (0, true) } else { (WCKCFG, false) };
        assert_eq!((b.flags(A), b.is_enabled(A)), expected, "{bits}");
        b.set(A, reg::CLRFR, WCKCFG);
        assert_eq!(b.flags(A), 0);
    }
    // With NODIV, "the (FRL+1) field can take any value from 8 to 256".
    let mut b = bench();
    b.setup(A, MHZ | 0b010 << 5, 23, 1 << 16).enable(A);
    assert_eq!((b.flags(A), b.is_enabled(A)), (FREQ, true));
    let mut b = bench();
    b.setup(A, MHZ | 0b010 << 5, 6, 1 << 16);
    let what = b.refused(A, reg::CR1, MHZ | 0b010 << 5 | SAIEN);
    assert_eq!(what, "an SAI with a frame of fewer than 8 bits (SAI_xFRCR FRL)");
}

/// RM0456 rev 7 section 69.4.13: MUTEDET is set "just once, when the counter
/// reaches the value specified in the MUTECNT[5:0] bits", and a sample that is
/// not 0 clears the counter.
#[test]
fn mutedet_counts_silent_frames() {
    let mut b = bench();
    let frames = [[1, 2], [0, 0], [0, 0], [0, 1], [0, 0], [0, 0], [0, 0], [0, 0], [0, 0], [0, 0]];
    b.speaker(A, i2s::Format::i2s(16, 16), frames.map(|frame| frame.to_vec()).to_vec());
    b.setup(A, RECEIVES, I2S, STEREO).set(A, reg::CR2, 3 << 7).enable(A).pass(3);
    let mut flags = Vec::new();
    for _ in frames {
        b.pass(32);
        flags.push(b.flags(A) & MUTEDET != 0);
        b.set(A, reg::CLRFR, MUTEDET | OVRUDR);
    }
    let expected = [false, false, false, false, false, false, true, false, false, false];
    assert_eq!(flags, expected);
    // Without an active slot, no sample is 0.
    let mut b = bench();
    b.speaker(A, i2s::Format::i2s(16, 16), vec![vec![0, 0]; 4]);
    b.setup(A, RECEIVES, I2S, 1 << 8).set(A, reg::CR2, 1 << 7).enable(A).pass(120);
    assert_eq!(b.flags(A) & MUTEDET, 0);
}

/// RM0456 rev 7 section 69.4.16 and table 137: a request of each block while
/// FREQ is set, with DMAEN.
#[test]
fn the_dma_feeds_a_transmitter_and_empties_a_receiver() {
    let mut b = bench();
    let samples: Vec<u32> = (1..=24).map(|n| n * 0x321).collect();
    let (from, to) = (SRAM, SRAM + 0x100);
    for (addr, &sample) in (from..).step_by(4).zip(&samples) {
        b.poke(addr, sample);
    }
    let (sent, received) = (address(A, reg::DR), address(B, reg::DR));
    channel(&mut b.mcu, GPDMA, 0, [FIXED_WORDS | SINC, 36 | DREQ, 96, from, sent]).unwrap();
    channel(&mut b.mcu, GPDMA, 1, [FIXED_WORDS | DINC, 37, 96, received, to]).unwrap();
    // Block B listens to block A, on a wire.
    let wire = ["PA10", "PB5"].map(|pad| b.mcu.pad(pad).unwrap());
    b.wire(wire[0], wire[1]);
    b.setup(B, BITS_16 | CKSTR | RECEIVE | SLAVE | SYNCHRONOUS | DMAEN, I2S, STEREO).enable(B);
    b.setup(A, SENDS, I2S, STEREO).set(A, reg::CR2, 2).pass(20);
    assert_eq!(b.level(A), 0);
    b.set(A, reg::CR1, SENDS | DMAEN).pass(20);
    // FREQ is clear from half of the FIFO on.
    assert_eq!(b.level(A), 3);
    b.enable(A).pass(13 * 32);
    let arrived: Vec<u32> = (to..).step_by(4).take(24).map(|addr| b.peek(addr)).collect();
    assert_eq!(arrived, samples);
}
