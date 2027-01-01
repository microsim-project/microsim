//! Tests of starting, suspending and aborting, of the flags, of the times, and
//! of the clock and the reset.

use super::*;

/// A fill of a hundred words.
fn long_fill() -> Bench {
    let mut b = bench();
    b.set(reg::OCOLR, 0x1234_5678).set(reg::NLR, nlr(10, 10)).set(reg::CR, FILL | START);
    b
}

/// The words that a fill has written so far.
fn filled(b: &mut Bench) -> u32 {
    (0..100).take_while(|&index| b.out(index) == 0x1234_5678).count() as u32
}

/// RM0456 rev 7 section 19.3.14: SUSP suspends a transfer "at any time", and it
/// goes on "by resetting SUSP".
#[test]
fn a_transfer_can_be_suspended() {
    let mut b = long_fill();
    b.pass(30).set(reg::CR, FILL | SUSP).pass(5);
    let count = filled(&mut b);
    assert!((1..100).contains(&count), "{count}");
    b.pass(1000);
    assert_eq!(filled(&mut b), count);
    assert_eq!((b.read(reg::CR), b.read(reg::ISR)), (FILL | SUSP | START, 0));
    b.set(reg::CR, FILL).wait(reg::CR, START);
    assert_eq!((filled(&mut b), b.read(reg::CR), b.read(reg::ISR)), (100, FILL, TCIF));
}

/// RM0456 rev 7 section 19.3.14: after an abort "the TCIF flag is not raised".
/// Section 19.5.1: ABORT and SUSP are "automatically reset by hardware when the
/// START bit is reset". ST's HAL writes START as 0 with it.
#[test]
fn a_transfer_can_be_aborted() {
    for suspended in [0, SUSP] {
        for start in [0, START] {
            let mut b = long_fill();
            b.pass(30).set(reg::CR, FILL | suspended).pass(5);
            b.set(reg::CR, FILL | suspended | start | ABORT).wait(reg::CR, START);
            assert_eq!((b.read(reg::CR), b.read(reg::ISR)), (FILL, 0));
            let count = filled(&mut b);
            assert!(count < 100);
            b.pass(1000);
            assert_eq!(filled(&mut b), count);
            // The next one starts from the beginning.
            b.transfer(FILL);
            assert_eq!(filled(&mut b), 100);
        }
    }
}

/// RM0456 rev 7 section 19.3.14: "Automatic CLUT transfers can also be aborted
/// or suspended".
#[test]
fn the_loading_of_a_clut_can_be_suspended_and_aborted() {
    for last in [0, ABORT] {
        let mut b = bench();
        b.store(FRONT, &[1; 0x400]).set(reg::FGCMAR, FRONT);
        b.set(reg::FGPFCCR, CS | CLUT_START).pass(50).set(reg::CR, SUSP).pass(1000);
        assert_eq!(b.read(reg::FGPFCCR), CS | CLUT_START);
        b.set(reg::CR, last).wait(reg::FGPFCCR, CLUT_START);
        let expected = if last == 0 { CTCIF } else { 0 };
        assert_eq!((b.read(reg::CR), b.read(reg::ISR)), (0, expected));
        assert_eq!(b.read(reg::CLUTS), 0x0101_0101);
        // Nothing wrote the last entry before the abort.
        assert_eq!(b.mcu.read(DMA2D + 0x7FC, Size::Word).is_ok(), last == 0);
    }
}

/// RM0456 rev 7 section 19.3.15: TWIF is set "when the last pixel of a given
/// line has been written".
#[test]
fn the_watermark_is_after_the_last_pixel_of_its_line() {
    let mut b = bench();
    b.set(reg::OCOLR, 0x1234_5678).set(reg::NLR, nlr(10, 10)).set(reg::LWR, 4);
    b.set(reg::CR, FILL | START);
    while b.read(reg::ISR) == 0 {
        b.pass(1);
    }
    assert_eq!(b.read(reg::ISR), TWIF);
    assert!((40..43).contains(&filled(&mut b)));
    b.wait(reg::CR, START);
    assert_eq!(b.read(reg::ISR), TWIF | TCIF);
    for lwr in [0, 11] {
        b.set(reg::LWR, lwr).set(reg::IFCR, TWIF).transfer(FILL);
        assert_eq!(b.read(reg::ISR), TCIF);
    }
}

/// RM0456 rev 7 table 167, and section 19.5.3: a 1 in DMA2D_IFCR clears the
/// flag.
#[test]
fn each_flag_has_its_enable_bit() {
    let mut b = bench();
    b.set(reg::NLR, nlr(1, 1)).set(reg::LWR, 1).transfer(FILL);
    b.set(reg::FGCMAR, FRONT).store(FRONT, &[0; 4]);
    b.set(reg::FGPFCCR, CLUT_START).read(reg::CLUTS);
    b.wait(reg::FGPFCCR, CLUT_START);
    b.set(reg::NLR, 0).set(reg::CR, FILL | START);
    b.set(reg::NLR, nlr(1, 1)).set(reg::OMAR, 0x3000_0000 - 4);
    b.set(reg::CR, FILL | START).wait(reg::CR, START);
    assert_eq!(b.read(reg::ISR), FLAGS);
    for flag in [TEIF, TCIF, TWIF, CAEIF, CTCIF, CEIF] {
        // The others that are still set.
        b.set(reg::CR, 0);
        assert!(!b.requested());
        b.set(reg::CR, flag << 8);
        assert!(b.requested());
        b.set(reg::IFCR, flag);
        assert!(!b.requested());
        assert_eq!(b.read(reg::ISR) & flag, 0);
    }
    assert_eq!(b.read(reg::ISR), 0);
}

/// RM0456 rev 7 sections 19.5.1 to 19.5.22: the registers are read-only once a
/// transfer has started, but for the enable bits.
#[test]
fn a_transfer_keeps_its_registers() {
    let mut b = long_fill();
    let before: Vec<u32> = REGISTERS.iter().map(|register| b.read(register.offset)).collect();
    for register in REGISTERS.iter().filter(|register| register.offset > reg::IFCR) {
        if register.offset != reg::AMTCR {
            b.set(register.offset, 0x0011_0101 & bits(register.offset).unwrap());
        }
    }
    let after: Vec<u32> = REGISTERS.iter().map(|register| b.read(register.offset)).collect();
    assert_eq!(before, after);
    // Another START changes nothing, nor do MODE and LOM.
    b.set(reg::CR, START | LOM | 1 << 9);
    assert_eq!(b.read(reg::CR), FILL | START | 1 << 9);
    b.wait(reg::CR, START);
    assert_eq!((filled(&mut b), b.read(reg::ISR)), (100, TCIF));
}

/// RM0456 rev 7 sections 19.5.8 and 19.5.12: what an automatic loading goes by
/// can be written only when none is ongoing. "The automatic CLUT loading
/// process can not work in parallel with classical DMA2D transfers" (section
/// 19.3.13).
#[test]
fn a_loading_keeps_its_registers() {
    let mut b = bench();
    b.store(FRONT, &[1; 0x400]).set(reg::FGCMAR, FRONT).set(reg::NLR, nlr(1, 1));
    b.set(reg::FGPFCCR, CS | CLUT_START);
    b.set(reg::FGCMAR, BACK).set(reg::FGPFCCR, CCM | L8).set(reg::CR, FILL | START);
    assert_eq!(b.read(reg::FGCMAR), FRONT);
    assert_eq!(b.read(reg::FGPFCCR), CS | CLUT_START | L8);
    assert_eq!(b.read(reg::CR), 0);
    b.wait(reg::FGPFCCR, CLUT_START);
    assert_eq!(b.read(reg::ISR), CTCIF);
    assert_eq!(b.read(reg::CLUTS + 0x3FC), 0x0101_0101);
}

/// RM0456 rev 7 section 19.3.16: CAEIF is for the "CPU trying to access the
/// CLUT while a CLUT loading or a DMA2D transfer is ongoing", and section
/// 19.3.13: one that "uses the CLUT".
#[test]
fn a_clut_in_use_is_closed_to_the_core() {
    let clut = |layer: u32| reg::CLUTS + 0x400 * layer;
    for (loads, format, is_closed) in [(true, 0, true), (false, L8, true), (false, A8, false)] {
        let mut b = bench();
        b.clut(0, 0, &[5]).clut(1, 0, &[6]).store(FRONT, &[0; 0x400]).set(reg::FGCMAR, FRONT);
        b.set(reg::NLR, nlr(100, 1)).set(reg::FGPFCCR, format | CS);
        match loads {
            true => b.set(reg::FGCMAR, FRONT).set(reg::FGPFCCR, CS | CLUT_START),
            false => b.set(reg::CR, CONVERT | START),
        };
        // That of the background is open.
        assert_eq!((b.read(clut(1)), b.read(reg::ISR)), (6, 0));
        let expected = if is_closed { (0, CAEIF) } else { (5, 0) };
        assert_eq!((b.read(clut(0)), b.read(reg::ISR)), expected);
        b.set(reg::IFCR, CAEIF).set(clut(0) + 0x3FC, 7);
        assert_eq!(b.read(reg::ISR), expected.1);
        b.wait(reg::CR, START);
        b.wait(reg::FGPFCCR, CLUT_START);
        // The write had no effect then.
        let last = b.mcu.read(DMA2D + clut(0) + 0x3FC, Size::Word);
        match (loads, is_closed) {
            (true, _) => assert_eq!(last, Ok(0)),
            (_, true) => assert!(last.is_err()),
            _ => assert_eq!(last, Ok(7)),
        }
    }
}

/// The model's time, without one in the manual: an access in each cycle.
#[test]
fn a_fill_takes_a_cycle_for_each_word() {
    let mut b = long_fill();
    let cycles = b.wait(reg::CR, START);
    assert!((100..104).contains(&cycles), "{cycles}");
}

/// The same with half-words and bytes at the ends of a line: how many accesses
/// a copy of `pixels` at a distance from an aligned address makes.
#[test]
fn a_line_ends_with_narrower_accesses() {
    for (format, at, pixels, accesses) in [
        (RGB565, 0, 1, 2),
        (RGB565, 2, 1, 2),
        (RGB565, 2, 4, 6),
        (L8, 1, 7, 6),
        (L8, 0, 7, 6),
        (RGB888, 0, 4, 6),
    ] {
        let mut b = bench();
        b.store(FRONT, &[1; 16]).set(reg::FGPFCCR, format).set(reg::NLR, nlr(pixels, 1));
        b.set(reg::FGMAR, FRONT + at).set(reg::OMAR, OUT + at).set(reg::CR, COPY | START);
        let cycles = b.wait(reg::CR, START);
        assert!((accesses..accesses + 4).contains(&cycles), "{format} {at}: {cycles}");
    }
}

/// RM0456 rev 7 section 19.3.17: DT is "the guaranteed minimum number of cycles
/// between two consecutive transactions on the AHB bus", if EN is set.
#[test]
fn the_dead_time_is_between_two_accesses() {
    let mut cycles = [(DT, 0), (EN, 0), (3 << 8 | EN, 3), (DT | EN, 255)].map(|(amtcr, dead)| {
        let mut b = bench();
        b.set(reg::AMTCR, amtcr).set(reg::NLR, nlr(10, 2)).set(reg::CR, FILL | START);
        (b.wait(reg::CR, START), dead)
    });
    cycles.sort_unstable();
    for (count, dead) in cycles {
        let least = 19 * (1 + dead);
        assert!((least..least + dead + 5).contains(&count), "{count} with {dead}");
    }
}

/// RM0456 rev 7 section 19.3.17: "The update of the dead time value while the
/// DMA2D runs is taken into account for the next AHB transfer."
#[test]
fn the_dead_time_can_change_during_a_transfer() {
    let mut b = long_fill();
    b.pass(10).set(reg::AMTCR, DT | EN).pass(1000);
    assert!(filled(&mut b) < 20);
    b.set(reg::AMTCR, 0);
    assert!(b.wait(reg::CR, START) < 100);
}

/// RM0456 rev 7 section 11.8.30: DMA2DEN in RCC_AHB1ENR.
#[test]
fn the_dma2d_without_its_clock_is_refused() {
    let mut b = bench();
    b.clocked(false);
    let what = "the DMA2D with its clock disabled in RCC";
    assert!(b.write(reg::NLR, 1).unwrap_err().to_string().contains(what));
    let fault = b.mcu.read(DMA2D + reg::CLUTS, Size::Word).unwrap_err().to_string();
    assert!(fault.contains(what), "{fault}");
}

/// RM0456 rev 7 section 11.8.21: DMA2DRST in RCC_AHB1RSTR. The CLUTs are
/// unknown after it, as the manual does not say what they have.
#[test]
fn a_reset_ends_a_transfer_and_clears_the_registers() {
    let mut b = long_fill();
    b.clut(0, 0, &[5]).pass(20);
    b.mcu.write(RCC_AHB1RSTR, Size::Word, DMA2DEN).unwrap();
    b.mcu.write(RCC_AHB1RSTR, Size::Word, 0).unwrap();
    for register in REGISTERS {
        assert_eq!(Some(b.read(register.offset)), register.reset, "{}", register.name);
    }
    let count = filled(&mut b);
    b.pass(1000);
    assert!(count < 100 && filled(&mut b) == count);
    assert!(b.mcu.read(DMA2D + reg::CLUTS, Size::Word).is_err());
    b.clut(0, 0, &[5]).set(reg::OMAR, OUT).set(reg::NLR, nlr(10, 10)).transfer(FILL);
}
