//! Tests of SAI2, and of an SAI that takes the clocks of the other one, on a
//! whole STM32U585.

use super::clocks::pll1_start;
use super::target::{FORMATS, SLAVE_RECEIVES, SLAVE_SENDS, frcr};
use super::*;
use crate::dma::u5::tests::{FIXED_WORDS, GPDMA, channel};
use crate::dma::u5::{DINC, DREQ, SINC};

/// SYNCOUT for each block.
const OUT: [u32; 2] = [1 << 4, 2 << 4];

/// Write SAI_GCR of SAI1 or SAI2.
fn gcr(b: &mut Bench, sai: usize, value: u32) -> Result<(), Fault> {
    b.write(2 * sai, reg::GCR, value)
}

/// Have the blocks of `sai` go by `block` of the other SAI.
fn follow(b: &mut Bench, sai: usize, block: usize) {
    gcr(b, 1 - sai, OUT[block]).unwrap();
    // RM0456 rev 7 table 707.
    gcr(b, sai, 1 - sai as u32).unwrap();
}

/// RM0456 rev 7 tables 6 and 186: SAI2 has registers, pins, a clock and an
/// interrupt of its own.
#[test]
fn sai2_works_beside_sai1() {
    let format = FORMATS[0];
    let mut b = both();
    let heard = [A, B2].map(|block| b.listener(block, format));
    b.setup(A, SENDS, I2S, STEREO).fill(A, &[1, 2]);
    b.setup(B2, SENDS, I2S, STEREO).fill(B2, &[3, 4]).enable(A).enable(B2).pass(36);
    assert_eq!(b.values(&heard[0]), [(0, 1), (1, 2)]);
    assert_eq!(b.values(&heard[1]), [(0, 3), (1, 4)]);
    assert_eq!(b.interrupts(), [false, false]);
    b.set(B2, reg::IM, OVRUDR);
    assert_eq!(b.interrupts(), [false, true]);
    // RCC_APB2RSTR (section 11.8.27).
    let mut b = both();
    for block in [A, B2] {
        b.setup(block, SENDS, I2S, STEREO).enable(block);
    }
    write(&mut b.mcu, 0x7C, SAI2EN).unwrap();
    write(&mut b.mcu, 0x7C, 0).unwrap();
    assert_eq!([A, B2].map(|block| b.is_enabled(block)), [true, false]);
    write(&mut b.mcu, APB2ENR, SAI1EN).unwrap();
    assert_eq!(b.refused(A2, reg::IM, 0), "an SAI with its clock disabled in RCC");
}

/// RM0456 rev 7 table 137: the GPDMA's requests 38 and 39 are those of SAI2's
/// blocks.
#[test]
fn sai2_has_dma_requests_of_its_own() {
    const SRAM: u32 = 0x2000_1000;
    let mut b = both();
    for n in 0..16 {
        b.poke(SRAM + 4 * n, 0x101 * n);
    }
    let (sent, received) = (address(A2, reg::DR), address(B2, reg::DR));
    channel(&mut b.mcu, GPDMA, 0, [FIXED_WORDS | SINC, 38 | DREQ, 64, SRAM, sent]).unwrap();
    channel(&mut b.mcu, GPDMA, 1, [FIXED_WORDS | DINC, 39, 64, received, SRAM + 0x100]).unwrap();
    let wire = [b.pins(A2).sd, b.pins(B2).sd];
    b.wire(wire[0], wire[1]);
    b.setup(B2, SLAVE_RECEIVES | SYNCHRONOUS | DMAEN, I2S, STEREO).enable(B2);
    b.setup(A2, SENDS | DMAEN, I2S, STEREO).set(A2, reg::CR2, 2).pass(20).enable(A2).pass(300);
    let arrived: Vec<_> = (0..16).map(|n| b.peek(SRAM + 0x100 + 4 * n)).collect();
    assert_eq!(arrived, (0..16).map(|n| 0x101 * n).collect::<Vec<_>>());
}

/// RM0456 rev 7 section 69.4.4: "The audio subblocks can also be configured to
/// operate synchronously with another SAI", whose SYNCOUT selects the block.
#[test]
fn a_block_takes_the_clocks_of_the_other_sai() {
    for format in FORMATS {
        for (sai, source) in [(0, A), (0, B), (1, A), (1, B)] {
            let (master, slave) = (2 * (1 - sai) + source, 2 * sai + B);
            let mut b = both();
            follow(&mut b, sai, source);
            let wire = [b.pins(master).sd, b.pins(slave).sd];
            b.wire(wire[0], wire[1]);
            b.setup(slave, SLAVE_RECEIVES | EXTERNAL, frcr(&format), STEREO).enable(slave);
            b.setup(master, SENDS, frcr(&format), STEREO).fill(master, &[1, 2, 3, 4]);
            b.enable(master).pass(68);
            assert_eq!(b.take(slave, 4), [1, 2, 3, 4], "{sai} {source} {format:?}");
            assert_eq!(b.flags(slave), 0);
        }
    }
}

/// The same with a source that is a slave itself.
#[test]
fn the_source_may_be_a_slave() {
    let mut b = both();
    follow(&mut b, 1, A);
    b.setup(A, SLAVE_RECEIVES, I2S, STEREO).enable(A);
    b.setup(A2, SLAVE_RECEIVES | EXTERNAL, I2S, STEREO).enable(A2);
    let wire = [b.pins(A).sd, b.pins(A2).sd];
    b.wire(wire[0], wire[1]);
    b.controller(A, FORMATS[0], |controller| async move {
        controller.lead_in().await;
        controller.send(&[5, 6]).await;
        controller.send(&[7, 8]).await;
    });
    b.pass(75);
    assert_eq!([A, A2].map(|block| b.take(block, 4)), [[5, 6, 7, 8], [5, 6, 7, 8]]);
}

/// RM0456 rev 7 section 69.4.4: "If both audio subblocks in a given SAI need to
/// be synchronized with another SAI", each has SYNCEN at 10, or one has it and
/// the other one is synchronous with that.
#[test]
fn both_blocks_take_the_clocks_of_the_other_sai() {
    for other in [EXTERNAL, SYNCHRONOUS] {
        let mut b = both();
        follow(&mut b, 1, A);
        let heard = b.listener(A, FORMATS[0]);
        // Block B sends what block A gets, one frame later.
        let pins = [b.pins(A2), b.pins(B2)];
        b.wire(pins[1].sd, pins[0].sd);
        b.setup(A2, SLAVE_RECEIVES | EXTERNAL, I2S, STEREO).enable(A2);
        b.setup(B2, SLAVE_SENDS | other, I2S, STEREO).fill(B2, &[7, 8, 9, 10]).enable(B2);
        b.setup(A, SENDS, I2S, STEREO).fill(A, &[1, 2, 3, 4]).enable(A).pass(68);
        assert_eq!(b.values(&heard), [(0, 1), (1, 2), (0, 3), (1, 4)]);
        assert_eq!(b.take(A2, 4), [7, 8, 9, 10]);
    }
}

/// A block ends with the frame that the master of the other SAI ends with, also
/// with a kernel clock of its own that is as slow as SCK.
#[test]
fn a_block_ends_after_the_master_of_the_other_sai() {
    for (is_slow, wait) in [(false, 0), (false, 60), (true, 0), (true, 60)] {
        let mut b = both();
        if is_slow {
            write(&mut b.mcu, APB2ENR, SAI1EN).unwrap();
            pll1_start(&mut b, 32, 128);
            // SAI2SEL at 010: section 11.8.47.
            write(&mut b.mcu, rcc::CCIPR2, 0b010 << 8 | 0b100 << 5).unwrap();
            write(&mut b.mcu, APB2ENR, SAI1EN | SAI2EN).unwrap();
        }
        follow(&mut b, 1, B);
        let wire = [b.pins(B).sd, b.pins(A2).sd];
        b.wire(wire[0], wire[1]);
        b.setup(A2, SLAVE_RECEIVES | EXTERNAL, I2S, STEREO).enable(A2);
        b.setup(B, SENDS, I2S, STEREO).fill(B, &[1, 2, 3, 4]).enable(B);
        b.pass(10).disable(B).pass(wait).disable(A2);
        assert_eq!(b.is_enabled(A2), wait == 0);
        b.pass(40);
        assert_eq!([B, A2].map(|block| b.is_enabled(block)), [false, false]);
        assert_eq!((b.take(A2, 2), b.level(A2)), (vec![1, 2], 0));
        // They start again.
        b.enable(A2).enable(B).pass(50);
        assert_eq!(b.take(A2, 2), [3, 4]);
    }
}

/// RM0456 rev 7 section 69.6.1: SYNCOUT and SYNCIN read back, "must be set when
/// both audio blocks (A and B) are disabled", and have reserved values.
#[test]
fn sai_gcr_has_its_rules() {
    let mut b = both();
    for value in [0x22, 0x11, 0x10] {
        gcr(&mut b, 1, value).unwrap();
        assert_eq!(b.get(A2, reg::GCR), value);
    }
    b.setup(B2, SENDS, I2S, STEREO).enable(B2);
    gcr(&mut b, 1, 0x10).unwrap();
    let fault = gcr(&mut b, 1, 0x20).unwrap_err();
    assert_eq!(what(fault), "a change of SAI_GCR while a block of the SAI is enabled");
    let mut b = both();
    assert_eq!(what(gcr(&mut b, 0, 1 << 2).unwrap_err()), RESERVED);
    let fault = gcr(&mut b, 0, 3 << 4).unwrap_err();
    assert_eq!(what(fault), "a reserved synchronisation output of an SAI (SAI_GCR SYNCOUT)");
    let fault = b.refused(A, reg::CR1, SLAVE_SENDS | SYNCEN);
    assert_eq!(fault, "a reserved synchronisation of an SAI block (SAI_xCR1 SYNCEN)");
}

/// A block with SYNCEN at 10 is a slave of a block that SYNCIN and SYNCOUT
/// select, and that has clocks of its own.
#[test]
fn a_synchronous_sai_needs_a_source() {
    let enabled = SLAVE_RECEIVES | EXTERNAL | SAIEN;
    let mut b = both();
    b.setup(A2, SLAVE_RECEIVES | EXTERNAL, I2S, STEREO);
    let fault = b.refused(A2, reg::CR1, enabled);
    assert_eq!(fault, "an SAI synchronous with another whose SYNCOUT selects no block");
    for sai in [0, 1] {
        let mut b = both();
        follow(&mut b, sai, A);
        // The other value is the one for the other SAI.
        gcr(&mut b, sai, sai as u32).unwrap();
        b.setup(2 * sai, SLAVE_RECEIVES | EXTERNAL, I2S, STEREO);
        let fault = b.refused(2 * sai, reg::CR1, enabled);
        assert_eq!(fault, "a reserved synchronisation input of an SAI (SAI_GCR SYNCIN)");
    }
    let mut b = both();
    follow(&mut b, 1, A);
    b.setup(A, SLAVE_RECEIVES | SYNCHRONOUS, I2S, STEREO);
    b.setup(A2, SLAVE_RECEIVES | EXTERNAL, I2S, STEREO);
    let fault = b.refused(A2, reg::CR1, enabled);
    assert_eq!(fault, "an SAI synchronous with a block of another that is synchronous itself");
    let mut b = both();
    follow(&mut b, 1, A);
    b.setup(A2, SENDS | EXTERNAL, I2S, STEREO);
    let fault = b.refused(A2, reg::CR1, SENDS | EXTERNAL | SAIEN);
    assert_eq!(fault, "a synchronous block of an SAI (SAI_xCR1 SYNCEN) as a master");
}

/// The source stays what it is while the other SAI goes by it.
#[test]
fn a_source_does_not_change_under_the_other_sai() {
    let followed = || {
        let mut b = both();
        follow(&mut b, 1, A);
        b.setup(A, SLAVE_SENDS, I2S, STEREO);
        b.setup(A2, SLAVE_RECEIVES | EXTERNAL, I2S, STEREO).enable(A2);
        b
    };
    let what_changes =
        "changing SYNCOUT, MODE or SYNCEN of an SAI that the other one is synchronous with";
    assert_eq!(what(gcr(&mut followed(), 0, OUT[1]).unwrap_err()), what_changes);
    assert_eq!(followed().refused(A, reg::CR1, SENDS), what_changes);
    assert_eq!(followed().refused(A, reg::CR1, SLAVE_SENDS | SYNCHRONOUS), what_changes);
    // What is not a clock may change, and all of it once nobody follows.
    let mut b = followed();
    b.set(A, reg::CR1, SLAVE_RECEIVES).disable(A2).pass(1).set(A, reg::CR1, SENDS);
    gcr(&mut b, 0, 0).unwrap();
}
