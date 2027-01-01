//! Tests of the configuration errors, the errors on the bus, and what the model
//! refuses.

use super::*;

/// Modes, and registers that are wrong in them.
type Case<'a> = (&'a [u32], &'a [(u32, u32)]);

/// What `registers` and then START in DMA2D_CR give: DMA2D_ISR, or a fault.
fn started(cr: u32, registers: &[(u32, u32)]) -> Result<u32, String> {
    let mut b = bench();
    b.store(FRONT, &[0; 64]).store(BACK, &[0; 64]);
    b.set(reg::NLR, nlr(2, 2));
    for &(offset, value) in registers {
        b.set(offset, value);
    }
    b.write(reg::CR, cr | START).map_err(|fault| fault.to_string())?;
    b.wait(reg::CR, START);
    Ok(b.read(reg::ISR))
}

/// RM0456 rev 7 section 19.3.13, "Configuration error detection", with the
/// modes that each error is for.
#[test]
fn a_wrong_configuration_sets_ceif() {
    const NO_FILL: [u32; 4] = [COPY, CONVERT, BLEND, FIXED_BG];
    const BACKGROUND: [u32; 2] = [BLEND, FIXED_FG];
    const CONVERTING: [u32; 5] = [CONVERT, BLEND, FILL, FIXED_FG, FIXED_BG];
    const ADDRESSED: [u32; 4] = [CONVERT, BLEND, FILL, FIXED_BG];
    const ALL: [u32; 6] = [COPY, CONVERT, BLEND, FILL, FIXED_FG, FIXED_BG];
    let cases: [Case<'_>; 16] = [
        (&NO_FILL, &[(reg::FGMAR, FRONT + 2)]),
        (&NO_FILL, &[(reg::FGMAR, FRONT + 1), (reg::FGPFCCR, RGB565)]),
        (&NO_FILL, &[(reg::FGPFCCR, 0xB)]),
        (&NO_FILL, &[(reg::NLR, nlr(3, 1)), (reg::FGPFCCR, A4)]),
        (&NO_FILL, &[(reg::NLR, nlr(3, 1)), (reg::FGPFCCR, L4)]),
        (&NO_FILL, &[(reg::FGOR, 1), (reg::FGPFCCR, A4)]),
        (&[BLEND], &[(reg::BGMAR, BACK + 2)]),
        (&BACKGROUND, &[(reg::BGPFCCR, 0xF)]),
        (&BACKGROUND, &[(reg::NLR, nlr(3, 1)), (reg::BGPFCCR, A4)]),
        (&BACKGROUND, &[(reg::BGOR, 1), (reg::BGPFCCR, L4)]),
        (&ADDRESSED, &[(reg::OMAR, OUT + 2)]),
        (&ADDRESSED, &[(reg::OMAR, OUT + 1), (reg::OPFCCR, ARGB4444)]),
        (&CONVERTING, &[(reg::OPFCCR, 5)]),
        (&ALL, &[(reg::NLR, nlr(0, 1))]),
        (&ALL, &[(reg::NLR, nlr(1, 0))]),
        (&[6 << 16, 7 << 16], &[]),
    ];
    for (modes, registers) in cases {
        for &mode in modes {
            assert_eq!(started(mode, registers), Ok(CEIF), "{mode:#x} {registers:x?}");
        }
    }
    // What is fine: half a byte's pixels with an offset in bytes, and what the
    // mode does not use.
    let half = [(reg::FGOR, 1), (reg::FGPFCCR, L4), (reg::CLUTS, 0)];
    assert_eq!(started(CONVERT | LOM, &half), Ok(TCIF));
    for (mode, registers) in [
        (FILL, [(reg::FGMAR, 1), (reg::FGPFCCR, 0xF)]),
        (FIXED_FG, [(reg::FGMAR, 1), (reg::FGPFCCR, 0xF)]),
        (CONVERT, [(reg::BGMAR, 1), (reg::BGPFCCR, 0xF)]),
        (FIXED_BG, [(reg::BGMAR, 1), (reg::BGPFCCR, 0xF)]),
        (COPY, [(reg::BGMAR, 1), (reg::OPFCCR, 5)]),
        (COPY, [(reg::FGPFCCR, 3 << 16), (reg::BGPFCCR, 3 << 16)]),
        (CONVERT, [(reg::BGMAR, 1), (reg::BGPFCCR, 3 << 16)]),
    ] {
        assert_eq!(started(mode, &registers), Ok(TCIF), "{mode:#x}");
    }
}

/// RM0456 rev 7 section 19.5.1: START is reset "when the data transfer has not
/// started due to a configuration error", and SUSP with it.
#[test]
fn a_configuration_error_clears_start_and_susp() {
    let mut b = bench();
    b.set(reg::CR, FILL | SUSP | START);
    assert_eq!((b.read(reg::CR), b.read(reg::ISR)), (FILL, CEIF));
}

/// RM0456 rev 7 section 19.3.10: with SB, "the number of pixel per line [...]
/// must be even, the output memory address [...] must be even, and the output
/// line offset computed in bytes [...] must be even".
#[test]
fn a_wrong_configuration_of_the_byte_swap_sets_ceif() {
    let sb = (reg::OPFCCR, SB | RGB888);
    for (lom, offset, value, expected) in [
        (0, reg::NLR, nlr(3, 1), CEIF),
        (0, reg::OMAR, OUT + 1, CEIF),
        (0, reg::OOR, 1, CEIF),
        (LOM, reg::OOR, 3, CEIF),
        (0, reg::OOR, 2, TCIF),
        (LOM, reg::OOR, 2, TCIF),
    ] {
        assert_eq!(started(FILL | lom, &[sb, (offset, value)]), Ok(expected), "{value:#x}");
        let plain = [(reg::OPFCCR, RGB888), (offset, value)];
        assert_eq!(started(FILL | lom, &plain), Ok(TCIF));
    }
}

/// RM0456 rev 7 section 19.3.13: the address of a CLUT is "not aligned with
/// CCM".
#[test]
fn a_clut_of_32_bits_at_an_unaligned_address_sets_ceif() {
    for (cmar, pfccr) in [(reg::FGCMAR, reg::FGPFCCR), (reg::BGCMAR, reg::BGPFCCR)] {
        let mut b = bench();
        b.set(cmar, FRONT + 2).set(pfccr, CLUT_START);
        assert_eq!((b.read(pfccr), b.read(reg::ISR)), (0, CEIF));
    }
}

/// What the list of errors leaves out.
#[test]
fn what_the_manual_does_not_cover_is_a_fault() {
    let address = "an address of the DMA2D that is not aligned with the colour mode";
    let offset = "a line offset of the DMA2D in bytes that is no multiple of a pixel";
    let inverted = "inverting the alpha value of a colour without one in the DMA2D (AI)";
    for (cr, registers, what) in [
        (COPY, [(reg::OMAR, OUT + 2)], address),
        (FIXED_FG, [(reg::OMAR, OUT + 2)], address),
        (FIXED_FG, [(reg::BGMAR, BACK + 2)], address),
        (FILL | LOM, [(reg::OOR, 2)], offset),
        (CONVERT | LOM, [(reg::FGOR, 2)], offset),
        (CONVERT, [(reg::FGPFCCR, 3 << 16)], "a reserved alpha mode of the DMA2D (AM)"),
        (FIXED_BG, [(reg::BGPFCCR, 3 << 16)], "a reserved alpha mode of the DMA2D (AM)"),
        (CONVERT, [(reg::FGPFCCR, AI | RGB888)], inverted),
        (CONVERT, [(reg::FGPFCCR, AI | 2 << 16 | RGB565)], inverted),
        (FIXED_FG, [(reg::FGPFCCR, AI)], inverted),
        (FILL | ABORT, [(reg::LWR, 0)], "starting and aborting a transfer of the DMA2D at once"),
    ] {
        let fault = started(cr, &registers).unwrap_err();
        assert!(fault.contains(what), "{fault}");
    }
    let odd = [(reg::FGPFCCR, A4), (reg::OPFCCR, SB)];
    let fault = started(COPY, &odd).unwrap_err();
    assert!(fault.contains("swapping the bytes of lines with an odd number of them (SB)"));
    // With AM 1 the alpha value is ALPHA, which there is.
    assert_eq!(started(CONVERT, &[(reg::FGPFCCR, AI | 1 << 16 | RGB565)]), Ok(TCIF));
}

/// The manual does not say what a CLUT has before something is written to it.
#[test]
fn an_entry_of_a_clut_that_was_not_written_is_a_fault() {
    let what = "an entry of a CLUT of the DMA2D that was not written";
    let mut b = bench();
    let fault = b.mcu.read(DMA2D + 0xBFC, Size::Word).unwrap_err().to_string();
    assert!(fault.contains(what), "{fault}");
    b.clut(0, 0, &[0]).store(FRONT, &[0, 1]).set(reg::FGPFCCR, L8);
    b.set(reg::NLR, nlr(1, 1)).transfer(CONVERT);
    b.set(reg::NLR, nlr(2, 1)).set(reg::CR, CONVERT | START);
    let fault = b.run(100).unwrap_err().to_string();
    assert!(fault.contains(what), "{fault}");
}

/// RM0456 rev 7 section 19.3.16: TEIF is for "AHB master port errors", and
/// section 19.5.1: START is reset "when a data transfer error occurs". The
/// loading of a CLUT has the same.
#[test]
fn an_address_without_memory_is_a_transfer_error() {
    const NOTHING: u32 = 0x2FFF_0000;
    for (mode, offset) in [(FILL, reg::OMAR), (COPY, reg::FGMAR), (BLEND, reg::BGMAR)] {
        assert_eq!(started(mode, &[(offset, NOTHING)]), Ok(TEIF));
    }
    let mut b = bench();
    b.set(reg::BGCMAR, NOTHING).set(reg::BGPFCCR, CLUT_START).wait(reg::BGPFCCR, CLUT_START);
    assert_eq!(b.read(reg::ISR), TEIF);
}

/// The bits that the registers do not have.
#[test]
fn a_reserved_bit_is_refused() {
    let mut b = bench();
    for (offset, value) in [
        (reg::CR, 1 << 3),
        (reg::CR, 1 << 7),
        (reg::CR, 1 << 14),
        (reg::CR, 1 << 19),
        (reg::IFCR, 1 << 6),
        (reg::FGOR, 1 << 16),
        (reg::FGPFCCR, 1 << 6),
        (reg::FGPFCCR, 1 << 18),
        (reg::BGCOLR, 1 << 24),
        (reg::OPFCCR, 1 << 3),
        (reg::OPFCCR, 1 << 9),
        (reg::NLR, 1 << 30),
        (reg::AMTCR, 1 << 1),
    ] {
        let what = "setting a reserved bit in a register of the DMA2D";
        let fault = b.write(offset, value).unwrap_err().to_string();
        assert!(fault.contains(what), "{offset:#x}: {fault}");
    }
}
