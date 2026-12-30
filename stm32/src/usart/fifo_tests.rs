//! Tests of the FIFOs of a USART, on the STM32C031's USART1, as in
//! [`super::tests`]: 16 cycles a bit and 160 a frame. The word of a frame sent
//! to it from cycle 1000 reaches the FIFO at 1154.

use super::tests::{Bench, bench, frame, refused, usart1_bench};
use super::*;

const BIT: u64 = 16;
const FRAME: u64 = 10 * BIT;

/// The words of 1/8, 1/4, 1/2, 3/4, 7/8 and all of a FIFO of 8, which TXFTCFG
/// and RXFTCFG select with 0 to 5 (RM0490 rev 6 section 26.8.4).
const THRESHOLDS: [(u32, u64); 6] = [(0, 1), (1, 2), (2, 4), (3, 6), (4, 7), (5, 8)];

/// USART1 with `cr1`, FIFOEN and `cr3` from cycle 100 on.
fn with_fifos(cr1: u32, cr3: u32) -> Bench {
    let mut b = usart1_bench();
    b.at(90).set(reg::CR3, cr3);
    b.enable(100, FIFOEN | cr1);
    b
}

/// The cycle at which the `n`-th word of those that [`words_send`] sends
/// reaches the FIFO.
fn arrival(n: u64) -> u64 {
    1154 + (n - 1) * FRAME
}

/// Send the words 1 to `count` to the USART without a pause, from cycle 1000.
fn words_send(b: &mut Bench, count: u8) {
    for n in 0..count {
        b.send(1000 + u64::from(n) * FRAME, n + 1, true, BIT);
    }
}

/// Eight words wait behind the one in the shift register and go out without a
/// pause. TXFNF is clear while the eight are there, TXFE set from when the last
/// leaves them, and TC once that is sent.
///
/// RM0490 rev 6 table 124: the FIFOs hold 8. Section 26.8.8: TXFNF "remains
/// set until the TXFIFO is full", TXFE "is set by hardware when TXFIFO is
/// empty". Section 26.5.5: with FIFOs, TC "indicates that both TXFIFO and shift
/// register are empty".
#[test]
fn eight_words_wait_to_be_sent() {
    let mut b = with_fifos(TE, 0);
    assert_eq!(b.isr() & (TXE | TXFE | TC), TXE | TXFE | TC);
    b.at(300);
    for n in 1..=9 {
        assert_eq!(b.isr() & TXE, TXE, "before word {n}");
        b.set(reg::TDR, n);
    }
    assert_eq!(b.isr() & (TXE | TXFE | TC), 0);
    let what = "writing USART_TDR while TXE is clear";
    assert_eq!(b.write(reg::TDR, 10), refused("USART1", what));
    b.at(459);
    assert_eq!(b.isr() & TXE, 0);
    b.at(460);
    assert_eq!(b.isr() & (TXE | TXFE), TXE);
    b.at(300 + 8 * FRAME - 1);
    assert_eq!(b.isr() & TXFE, 0);
    b.at(300 + 8 * FRAME);
    assert_eq!(b.isr() & (TXFE | TC), TXFE);
    b.at(300 + 9 * FRAME - 1);
    assert_eq!(b.isr() & TC, 0);
    b.at(300 + 9 * FRAME);
    assert_eq!(b.isr() & TC, TC);
    let mut expected = vec![(100, Level::High)];
    for n in 1..=9 {
        expected.extend(frame(300 + (n - 1) * FRAME, u8::try_from(n).unwrap(), BIT));
    }
    assert_eq!(b.tx_history(), expected);
}

/// TXFT is set while at least as many places of the TXFIFO are empty as
/// TXFTCFG selects, and requests the interrupt with TXFTIE.
///
/// RM0444 rev 6 section 33.5.4: "when the number of empty locations in the
/// TXFIFO reaches the threshold programmed in the TXFTCFG bits fields".
#[test]
fn txft_follows_the_empty_places_of_the_txfifo() {
    for (cfg, places) in THRESHOLDS {
        let mut b = with_fifos(TE, cfg << 29 | TXFTIE);
        assert_eq!(b.isr() & TXFT, TXFT, "{cfg}");
        assert!(b.requested(101), "{cfg}");
        b.at(300);
        for n in 1..=9 {
            b.set(reg::TDR, n);
        }
        // At 300 + 160 n, n words have left the TXFIFO for the shift register.
        let reached = 300 + places * FRAME;
        b.at(reached - 1);
        assert_eq!(b.isr() & TXFT, 0, "{cfg}");
        assert!(!b.requested(reached - 1), "{cfg}");
        b.at(reached);
        assert_eq!(b.isr() & TXFT, TXFT, "{cfg}");
        assert!(!b.requested(reached) && b.requested(reached + 1), "{cfg}");
        b.set(reg::TDR, 10);
        assert_eq!(b.isr() & TXFT, 0, "{cfg}");
    }
}

/// TXFE requests the interrupt with TXFEIE, and TXFNF with TXFNFIE.
///
/// RM0490 rev 6 section 26.8.1: "USART interrupt generated when TXFE = 1 in the
/// USART_ISR register".
#[test]
fn txfe_and_txfnf_request_the_interrupt() {
    for (enable, places) in [(TXFEIE, 8), (TXEIE, 1)] {
        let mut b = with_fifos(TE | enable, 0);
        assert!(b.requested(101));
        b.at(300);
        for n in 1..=9 {
            b.set(reg::TDR, n);
        }
        assert!(!b.requested(301));
        let at = 300 + places * FRAME;
        b.at(at);
        assert!(!b.requested(at) && b.requested(at + 1), "{enable:#x}");
    }
}

/// TXFECF clears TXFE until the TXFIFO is emptied again.
///
/// RM0490 rev 6 section 26.8.10: "Writing 1 to this bit clears the TXFE flag in
/// the USART_ISR register."
#[test]
fn txfecf_clears_txfe() {
    let mut b = with_fifos(TE, 0);
    b.at(300).set(reg::ICR, 1 << 5);
    assert_eq!(b.isr() & (TXFE | TXE), TXE);
    b.set(reg::TDR, 1).at(301).set(reg::TDR, 2);
    assert_eq!(b.isr() & TXFE, 0);
    // While a word waits there is nothing to clear.
    b.set(reg::ICR, 1 << 5);
    b.at(460);
    assert_eq!(b.isr() & TXFE, TXFE);
}

/// TXFRQ empties the TXFIFO, and the frame that is being sent ends.
///
/// RM0490 rev 6 section 26.8.7: "When FIFO is enabled, TXFRQ bit is set to
/// flush the whole FIFO. This sets the TXFE flag".
#[test]
fn txfrq_empties_the_txfifo() {
    let mut b = with_fifos(TE, 0);
    b.at(300).set(reg::TDR, 0x55).set(reg::TDR, 2).set(reg::TDR, 3);
    b.at(350).set(reg::RQR, 1 << 4);
    assert_eq!(b.isr() & (TXE | TXFE | TC), TXE | TXFE);
    b.set(reg::ICR, 1 << 5).set(reg::RQR, 1 << 4);
    assert_eq!(b.isr() & TXFE, TXFE);
    b.at(460);
    assert_eq!(b.isr() & TC, TC);
    b.at(1000);
    let mut expected = vec![(100, Level::High)];
    expected.extend(frame(300, 0x55, BIT));
    assert_eq!(b.tx_history(), expected);
}

/// Nine words wait to be read, one of them in USART_RDR, and RXFF is set with
/// the ninth. The tenth is lost and sets ORE.
///
/// RM0490 rev 6 section 26.8.8: RXFF is set "when the number of received data
/// corresponds to RXFIFO size + 1". Section 26.5.6: "The first entry in the
/// RXFIFO is not lost".
#[test]
fn the_tenth_word_that_waits_overruns() {
    let mut b = with_fifos(RE | RXFFIE, 0);
    words_send(&mut b, 10);
    b.at(arrival(8));
    assert!(!b.requested(arrival(8) + 1));
    assert_eq!(b.isr() & (RXNE | RXFF | ORE), RXNE);
    b.at(arrival(9) - 1);
    assert_eq!(b.isr() & RXFF, 0);
    b.at(arrival(9));
    assert_eq!(b.isr() & (RXNE | RXFF | ORE), RXNE | RXFF);
    assert!(!b.requested(arrival(9)) && b.requested(arrival(9) + 1));
    b.at(arrival(10));
    assert_eq!(b.isr() & (RXNE | RXFF | ORE), RXNE | RXFF | ORE);
    for n in 1..=9 {
        assert_eq!(b.isr() & RXNE, RXNE);
        assert_eq!(b.read(reg::RDR), n);
        assert_eq!(b.isr() & RXFF, 0);
    }
    assert_eq!(b.isr() & RXNE, 0);
}

/// RXFT is set while as many words wait as RXFTCFG selects, the one in
/// USART_RDR among them, and requests the interrupt with RXFTIE.
///
/// RM0490 rev 6 section 26.5.4: "RXFTCFG data have been received: one data in
/// USART_RDR and (RXFTCFG - 1) data in the RXFIFO".
#[test]
fn rxft_follows_the_words_that_wait() {
    for (cfg, words) in THRESHOLDS {
        let mut b = with_fifos(RE, cfg << 25 | RXFTIE);
        words_send(&mut b, 9);
        let at = arrival(words);
        b.at(at - 1);
        assert_eq!(b.isr() & RXFT, 0, "{cfg}");
        b.at(at);
        assert_eq!(b.isr() & (RXFT | RXFF), RXFT, "{cfg}");
        assert!(!b.requested(at) && b.requested(at + 1), "{cfg}");
        b.read(reg::RDR);
        assert_eq!(b.isr() & RXFT, 0, "{cfg}");
        assert!(!b.requested(at + 1), "{cfg}");
    }
}

/// A word's errors rise as it reaches USART_RDR, not as it arrives.
///
/// RM0490 rev 6 section 26.5.4: "The received data is stored in the RXFIFO
/// together with the corresponding flags", and section 26.8.8 of FE and PE:
/// "This error is associated with the character in the USART_RDR."
#[test]
fn an_error_comes_with_its_word() {
    let mut b = with_fifos(RE | PCE | PEIE, EIE);
    // Even parity in the eighth bit: 0x01 fails it, and 0x81 does not.
    b.send(1000, 0x81, true, BIT);
    b.send(1200, 0x01, true, BIT);
    b.send(1400, 0x82, false, BIT);
    b.at(1600);
    assert_eq!(b.isr() & (RXNE | PE | FE), RXNE);
    assert!(!b.requested(1601));
    assert_eq!(b.read(reg::RDR), 0x81);
    assert_eq!(b.isr() & (RXNE | PE | FE), RXNE | PE);
    assert!(!b.requested(1600) && b.requested(1601));
    b.set(reg::ICR, PE);
    assert_eq!(b.read(reg::RDR), 0x01);
    assert_eq!(b.isr() & (RXNE | PE | FE), RXNE | FE);
    assert_eq!(b.read(reg::RDR), 0x82);
    assert_eq!(b.isr() & (RXNE | PE | FE), FE);
}

/// With DMAR, a word with an error sets its flag as its turn comes, and the DMA
/// gets the next one.
///
/// RM0490 rev 6 section 26.8.4, DDRE = 0: "the DMA request is not asserted, so
/// the erroneous data is not transferred (no DMA request), but next correct
/// received data is transferred".
#[test]
fn with_dmar_a_word_with_an_error_is_dropped() {
    let mut b = with_fifos(RE, DMAR);
    b.send(1000, 0x11, true, BIT);
    b.send(1200, 0x22, false, BIT);
    b.send(1400, 0x33, true, BIT);
    b.at(1600);
    assert_eq!(b.isr() & (RXNE | FE), RXNE);
    assert_eq!(b.read(reg::RDR), 0x11);
    assert_eq!(b.isr() & (RXNE | FE), RXNE | FE);
    assert_eq!(b.read(reg::RDR), 0x33);
    assert_eq!(b.isr() & RXNE, 0);
}

/// RXFRQ empties the RXFIFO, and so does clearing UE.
///
/// RM0490 rev 6 section 26.8.7: "Writing 1 to this bit empties the entire
/// receive FIFO". Section 26.8.1, UE: "all the USART_ISR status flags are
/// reset".
#[test]
fn rxfrq_and_clearing_ue_empty_the_rxfifo() {
    for clears_ue in [false, true] {
        let mut b = with_fifos(RE, 0);
        words_send(&mut b, 3);
        b.at(1600);
        if clears_ue {
            b.set(reg::CR1, FIFOEN);
            assert_eq!(b.isr(), TXE | TXFE | TC);
            b.set(reg::CR1, UE | RE | FIFOEN);
        } else {
            b.set(reg::RQR, 1 << 3);
        }
        assert_eq!(b.isr() & RXNE, 0);
        b.send(2000, 0x77, true, BIT);
        b.at(2154);
        assert_eq!(b.isr() & (RXNE | ORE), RXNE);
        assert_eq!(b.read(reg::RDR), 0x77);
    }
}

/// RTS rises with the ninth word, not with the first.
///
/// RM0490 rev 6 section 26.5.20: "When FIFO mode is enabled, RTS is asserted
/// only when RXFIFO is full." DS13867 rev 4 table 13: USART1_RTS_DE_CK is
/// PA12's AF1.
#[test]
fn rts_rises_as_the_rxfifo_is_full() {
    let mut b = usart1_bench();
    let set = |b: &mut Bench, addr: u32, mask: u32, value: u32| {
        let old = b.mcu.read(addr, Size::Word).unwrap();
        b.mcu.write(addr, Size::Word, old & !mask | value).unwrap();
    };
    set(&mut b, 0x5000_0024, 0xF << 16, 1 << 16); // GPIOA_AFRH
    set(&mut b, 0x5000_0000, 0b11 << 24, 0b10 << 24); // GPIOA_MODER
    let rts = b.mcu.pad("PA12").unwrap();
    b.at(90).set(reg::CR3, RTSE);
    b.enable(100, FIFOEN | RE);
    words_send(&mut b, 9);
    b.at(arrival(9) - 1);
    assert_eq!(b.mcu.nets().level(rts), Level::Low);
    b.at(arrival(9) + 1);
    assert_eq!(b.mcu.nets().level(rts), Level::High);
    b.read(reg::RDR);
    b.at(arrival(9) + 2);
    assert_eq!(b.mcu.nets().level(rts), Level::Low);
}

/// FIFOEN and the thresholds may change only while UE is clear, two values of
/// the thresholds are reserved, and the basic feature set has no FIFOs.
///
/// RM0490 rev 6 sections 26.8.1 and 26.8.4: "This bitfield can only be written
/// when the USART is disabled (UE = 0)." Table 124 for the FIFOs.
#[test]
fn what_the_fifos_do_not_allow_is_refused() {
    let mut b = usart1_bench();
    for (shift, cfg) in [(29, 0b110), (29, 0b111), (25, 0b110), (25, 0b111)] {
        let what = "a reserved threshold of a USART's FIFO (TXFTCFG, RXFTCFG)";
        assert_eq!(b.write(reg::CR3, cfg << shift), refused("USART1", what));
    }
    b.enable(100, RE);
    let what = "changing USART_CR1's FIFOEN while UE is set";
    assert_eq!(b.write(reg::CR1, UE | RE | FIFOEN), refused("USART1", what));
    let what = "changing USART_CR3's TXFTCFG or RXFTCFG while UE is set";
    for shift in [25, 29] {
        assert_eq!(b.write(reg::CR3, 1 << shift), refused("USART1", what));
    }
    let what = "this USART_RQR request (only RXFRQ, and TXFRQ with the FIFOs, are modelled)";
    assert_eq!(b.write(reg::RQR, 1 << 4), refused("USART1", what));

    let mut b = bench();
    let what = "a reserved bit of USART_CR1 (this instance has no FIFOs)";
    for bit in [FIFOEN, TXFEIE, RXFFIE] {
        assert_eq!(b.write(reg::CR1, bit), refused("USART2", what));
    }
    let what = "a reserved bit of USART_CR3 (this instance has no FIFOs)";
    for bits in [TXFTIE, RXFTIE, 1 << 25, 1 << 29] {
        assert_eq!(b.write(reg::CR3, bits), refused("USART2", what));
    }
}

/// Without FIFOEN the thresholds may be set, as ST's HAL does, and none of the
/// FIFOs' flags is.
///
/// RM0490 rev 6 section 26.8.9: with FIFOEN = 0, USART_ISR has no TXFT, RXFT,
/// RXFF and TXFE.
#[test]
fn without_fifoen_the_fifos_flags_stay_clear() {
    let mut b = usart1_bench();
    b.set(reg::CR3, 5 << 29 | RXFTIE | TXFTIE);
    b.enable(100, RE | TE);
    b.send(1000, 0x11, true, BIT);
    b.at(1200);
    assert_eq!(b.isr() & (TXFT | RXFT | RXFF | TXFE | RXNE), RXNE);
    assert!(!b.requested(1201));
}

/// Writing back to USART_ICR what USART_ISR reads clears the flags that it can.
/// The bits of the others are reserved there, and nothing is known to come of
/// them: Embassy's driver writes them each time it clears flags.
#[test]
fn writing_isr_back_to_icr_clears_its_flags() {
    let mut b = with_fifos(RE | TE, EIE);
    b.send(1000, 0x11, false, BIT);
    b.at(1250);
    let isr = b.isr();
    assert_eq!(isr & (RXNE | FE | TC | REACK | TXFE | TXFT), isr & !(TXE | RXFT | TEACK));
    b.set(reg::ICR, isr);
    assert_eq!(b.isr() & (RXNE | FE | TC), RXNE);
}
