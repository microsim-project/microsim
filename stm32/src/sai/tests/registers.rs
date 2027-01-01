//! Tests of the registers, and of what stays a fault.

use super::*;

/// RM0456 rev 7 sections 69.6.2 to 69.6.6: every bit that the model has reads
/// back.
#[test]
fn the_registers_keep_what_they_get() {
    let mut b = bench();
    for block in [A, B] {
        for (offset, values) in [
            (reg::CR1, &[0x40, 0x07F0_03E1 & !0x10, OSR | MONO | OUTDRIV | DMAEN | 0x40][..]),
            (reg::CR2, &[0x2000 | 0x1F80 | MUTEVAL | MUTE | TRIS | 4, 0]),
            (reg::FRCR, &[FRCR_BITS, FRCR_RESET]),
            (reg::SLOTR, &[SLOTEN | NBSLOT | 0b10 << 6 | FBOFF, 0]),
            (reg::IM, &[IM_BITS, 0]),
        ] {
            for &value in values {
                let value = if offset == reg::CR1 { value & CR1_BITS } else { value };
                b.set(block, offset, value);
                assert_eq!(b.get(block, offset), value);
            }
        }
        // SAI_xSR is read-only, and SAI_xCLRFR reads as 0.
        b.set(block, reg::SR, 0).set(block, reg::CLRFR, 0xFFFF_FFFF);
        assert_eq!((b.get(block, reg::SR), b.get(block, reg::CLRFR)), (FREQ, 0));
    }
    // The global ones take their reset value.
    for offset in [reg::GCR, reg::PDMCR, reg::PDMDLY] {
        b.poke(SAI1 + offset, 0);
        assert_eq!(b.peek(SAI1 + offset), 0);
    }
}

#[test]
fn what_has_no_model_is_refused() {
    let mut b = bench();
    for (offset, value, expected) in [
        (reg::CR1, 1 << 2, "the SPDIF output of an SAI (SAI_xCR1 PRTCFG)"),
        (reg::CR1, 2 << 2, "the AC'97 protocol of an SAI (SAI_xCR1 PRTCFG)"),
        (reg::CR1, 3 << 2, "a reserved protocol of an SAI (SAI_xCR1 PRTCFG)"),
        (reg::CR1, 1 << 4, RESERVED),
        (reg::CR2, 0b10 << 14, "companding in an SAI (SAI_xCR2 COMP)"),
        (reg::CR2, 5, "a reserved FIFO threshold of an SAI (SAI_xCR2 FTH)"),
        (reg::CR2, 1 << 16, RESERVED),
        (reg::FRCR, 1 << 15, RESERVED),
        (reg::SLOTR, 1 << 5, RESERVED),
        (reg::SLOTR, 0b11 << 6, "a reserved slot size of an SAI (SAI_xSLOTR SLOTSZ)"),
        (reg::IM, 1 << 7, RESERVED),
    ] {
        assert_eq!(b.refused(B, offset, value), expected);
    }
    for (offset, expected) in [
        (reg::GCR, "the synchronisation of an SAI with another (SAI_GCR)"),
        (reg::PDMCR, "the PDM interface of an SAI (SAI_PDMCR and SAI_PDMDLY)"),
        (reg::PDMDLY, "the PDM interface of an SAI (SAI_PDMCR and SAI_PDMDLY)"),
    ] {
        assert_eq!(what(b.mcu.write(SAI1 + offset, Size::Word, 1).unwrap_err()), expected);
    }
    // "The peripheral registers have to be accessed by words."
    let fault = b.mcu.read(SAI1 + reg::CR1, Size::Half).unwrap_err();
    assert_eq!(what(fault), "an access to a register of an SAI that is not of a word");
}

/// RM0456 rev 7 sections 69.4.6 and 69.4.7: the rules for a frame "to avoid bad
/// SAI behavior", for a master and a slave.
#[test]
fn a_frame_that_breaks_a_rule_is_refused() {
    let fits = "an SAI with a sample that does not fit its slot (RM0456 rev 7 section 69.4.7)";
    let slots = "an SAI with slots that do not fit the frame (RM0456 rev 7 section 69.4.7)";
    let odd = "an SAI with FSDEF and an odd number of slots or of bits in a frame";
    for (cr1, frcr, slotr, expected) in [
        (0b001 << 5, 31, 0, "an SAI with a reserved data size (SAI_xCR1 DS)"),
        (BITS_16, 6, 0, "an SAI with a frame of fewer than 8 bits (SAI_xFRCR FRL)"),
        (BITS_16, 31, 1, fits),
        (BITS_16, 31, 0b10 << 6 | 17, fits),
        (0b110 << 5, 31, 0b01 << 6, fits),
        (BITS_16, 30, 1 << 8, slots),
        (BITS_16, FSDEF | 15 << 8 | 31, 0, odd),
        (BITS_16, FSDEF | 15 << 8 | 32, 1 << 8, odd),
    ] {
        for mode in [0, SLAVE] {
            let mut b = bench();
            b.setup(A, MHZ | cr1 | mode, frcr, slotr);
            assert_eq!(b.refused(A, reg::CR1, MHZ | cr1 | mode | SAIEN), expected);
        }
    }
    // What is right just fits.
    let mut b = bench();
    b.setup(A, SENDS, FSDEF | 15 << 8 | 31, 1 << 8 | 0b01 << 6).enable(A);
    for (frcr, cycles, expected) in [
        (31 << 8 | 31, 16, "an SAI with an FS as long as the frame (SAI_xFRCR FSALL)"),
        (FSDEF | 14 << 8 | 31, 16, "an SAI master with FSDEF whose FS is not half of the frame"),
        (31, 1, "an SCK of an SAI as fast as its kernel clock"),
        (31, 0, "an SCK of an SAI as fast as its kernel clock"),
    ] {
        let mut b = bench();
        let cr1 = NODIV | cycles << 20 | BITS_16;
        b.setup(A, cr1, frcr, STEREO);
        assert_eq!(b.refused(A, reg::CR1, cr1 | SAIEN), expected);
    }
}

/// RM0456 rev 7 sections 69.6.2 to 69.6.5: what has to be "configured when the
/// audio block is disabled".
#[test]
fn an_enabled_block_keeps_its_configuration() {
    let mut b = bench();
    b.setup(A, SENDS, I2S, STEREO).enable(A);
    for (offset, value) in [
        (reg::CR1, SENDS ^ LSBFIRST | SAIEN),
        (reg::CR1, SENDS | OUTDRIV | SAIEN),
        (reg::CR2, TRIS),
        (reg::FRCR, I2S ^ FSPOL),
        (reg::SLOTR, 0b01 << 16 | 1 << 8),
    ] {
        assert_eq!(b.refused(A, offset, value), WHILE_ENABLED);
    }
    // The same values, and what may change.
    b.set(A, reg::CR2, 0);
    b.set(A, reg::FRCR, I2S).set(A, reg::SLOTR, STEREO).set(A, reg::CR2, MUTE | 2);
    b.set(A, reg::CR1, SENDS | SAIEN | DMAEN | MCKEN);
    let what = b.refused(A, reg::CR1, SENDS | SAIEN);
    assert_eq!(what, "clearing MCKEN of an SAI with SAIEN set (RM0456 rev 7 69.4.8)");
    let mut b = bench();
    b.set(A, reg::CR1, SENDS | MCKEN);
    let what = b.refused(A, reg::CR1, (SENDS | MCKEN) ^ 1 << 20);
    assert_eq!(what, "a change of MCKDIV of an SAI with MCKEN set (RM0456 rev 7 69.4.8)");
}

#[test]
fn the_data_register_has_one_direction() {
    let mut b = bench();
    b.fill(A, &[1]);
    let addr = address(A, reg::DR);
    let empty = "a read of SAI_xDR without a received sample";
    assert_eq!(what(b.mcu.read(addr, Size::Word).unwrap_err()), empty);
    let mut b = bench();
    b.set(A, reg::CR1, RECEIVES);
    assert_eq!(what(b.mcu.read(addr, Size::Word).unwrap_err()), empty);
    let what = b.refused(A, reg::DR, 1);
    assert_eq!(what, "a write of SAI_xDR of a block that receives");
}

/// RM0456 rev 7 section 11.8.35: the registers need SAI1EN, which cannot be
/// cleared while a block is at work, and a reset clears them.
#[test]
fn rcc_clocks_and_resets_the_sai() {
    const APB2RSTR: u32 = 0x7C;
    let mut b = bench();
    b.setup(A, SENDS, I2S, STEREO).enable(A).pass(5);
    let stops = "stopping the clock of an SAI with a block enabled, or that makes MCLK";
    assert_eq!(what(write(&mut b.mcu, APB2ENR, 0).unwrap_err()), stops);
    // MCLK alone is at work too.
    write(&mut b.mcu, APB2RSTR, SAI1EN).unwrap();
    b.pass(1);
    write(&mut b.mcu, APB2RSTR, 0).unwrap();
    b.set(A, reg::CR1, SENDS | MCKEN).pass(5);
    assert_eq!(what(write(&mut b.mcu, APB2ENR, 0).unwrap_err()), stops);
    write(&mut b.mcu, APB2RSTR, SAI1EN).unwrap();
    b.pass(1);
    write(&mut b.mcu, APB2RSTR, 0).unwrap();
    assert_eq!((b.get(A, reg::CR1), b.get(A, reg::FRCR), b.get(A, reg::SR)), (0x40, 7, 8));
    assert_eq!(b.pad_level("PA8"), Level::Floating);
    write(&mut b.mcu, APB2ENR, 0).unwrap();
    let fault = b.mcu.read(address(A, reg::CR1), Size::Word).unwrap_err();
    assert_eq!(what(fault), "an SAI with its clock disabled in RCC");
}

/// An enabled block keeps TRIS, and the other fields of SAI_xCR2 may change.
#[test]
fn an_enabled_block_may_write_the_same_tris() {
    let mut b = bench();
    b.setup(A, SENDS, I2S, STEREO).set(A, reg::CR2, TRIS).enable(A);
    b.set(A, reg::CR2, TRIS | 1);
    assert_eq!(b.get(A, reg::CR2), TRIS | 1);
    assert_eq!(b.refused(A, reg::CR2, 1), WHILE_ENABLED);
}

/// RM0456 rev 7 section 69.6.17: a write "loads the FIFO provided the FIFO is
/// not full", and the samples in it stay as they are.
#[test]
fn a_full_fifo_drops_a_sample() {
    let mut b = bench();
    b.setup(A, SENDS, PCM, MONAURAL);
    let heard = b.listener(A, i2s::Format::tdm(1, 16, 16));
    b.fill(A, &[1, 2, 3, 4, 5, 6, 7, 8, 9]).enable(A).pass(200);
    let samples: Vec<_> = b.values(&heard).iter().map(|value| value.1).collect();
    assert_eq!(samples[..10], [1, 2, 3, 4, 5, 6, 7, 8, 0, 0]);
}

/// RM0456 rev 7 section 69.6: "The peripheral registers have to be accessed by
/// words (32 bits)". The example SAI_AudioPlay of ST's STM32CubeU5 has the
/// GPDMA write SAI_xDR by half-words for samples of 16 bits.
#[test]
fn a_sample_of_16_bits_may_be_accessed_by_a_half_word() {
    let refused = "an access to a register of an SAI that is not of a word";
    let dr = address(A, reg::DR);
    let mut b = bench();
    let heard = b.listener(A, i2s::Format::i2s(16, 16));
    b.setup(A, SENDS, I2S, STEREO);
    for sample in [0x8001, 0x1234] {
        b.mcu.write(dr, Size::Half, sample).unwrap();
    }
    b.enable(A).pass(40);
    assert_eq!(b.values(&heard)[..2], [(0, 0x8001), (1, 0x1234)]);

    let mut b = bench();
    b.speaker(A, i2s::Format::i2s(16, 16), vec![vec![0x8001, 0x1234]; 4]);
    b.setup(A, RECEIVES, I2S, STEREO).enable(A).pass(40);
    for sample in [0x8001, 0x1234] {
        assert_eq!(b.mcu.read(dr, Size::Half), Ok(sample));
    }

    for (cr1, addr, size) in [
        (SENDS, dr, Size::Byte),
        (SENDS, dr + 2, Size::Half),
        (SENDS, address(A, reg::CR2), Size::Half),
        (MHZ | 0b101 << 5, dr, Size::Half),
    ] {
        let mut b = bench();
        b.set(A, reg::CR1, cr1);
        assert_eq!(what(b.mcu.write(addr, size, 0).unwrap_err()), refused, "{addr:#x} {size:?}");
    }
}
