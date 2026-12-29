//! Tests of synchronous mode, oversampling by 8 and automatic baud rate
//! detection.

use super::*;

// ---- synchronous mode ----

/// The bench with PA4 on USART1_CK, and PA4.
fn with_ck() -> (Bench, NetId) {
    let mut b = bench();
    b.mcu.write(0x5000_0020, Size::Word, 0x1_1100).unwrap();
    b.mcu.write(0x5000_0000, Size::Word, 0xEBFF_FEAF).unwrap();
    let ck = b.mcu.pad("PA4").unwrap();
    (b, ck)
}

/// The changes on `net` after cycle 200, in cycles.
fn changes(b: &Bench, net: NetId) -> Vec<(u64, Level)> {
    let clock = b.mcu.chip.clock();
    let history = b.mcu.nets().history(net).iter();
    history
        .map(|&(time, level)| (clock.edge_at_or_after(time), level))
        .filter(|&(cycle, _)| cycle > 200)
        .collect()
}

/// RM figures 26-10 and 26-11: "During the start and stop bits, there is no
/// clock pulse on the CK pin". CPOL is the level outside the data. With CPHA
/// clear, the first edge is in the middle of the first data bit, and with CPHA
/// set at its start. Section 26.5.5, LBCL: whether the last data bit has its
/// pulse.
#[test]
fn ck_has_a_pulse_in_each_data_bit() {
    for case in 0..16 {
        let [cpol, cpha, lbcl, m] = [0, 1, 2, 3].map(|bit| case >> bit & 1 != 0);
        let (mut b, ck) = with_ck();
        let set = |on: bool, bit| if on { bit } else { 0 };
        b.set(reg::CR2, CLKEN | set(cpol, CPOL) | set(cpha, CPHA) | set(lbcl, LBCL));
        b.enable(100, TE | set(m, M));
        b.at(300);
        let rest = if cpol { Level::High } else { Level::Low };
        let active = if cpol { Level::Low } else { Level::High };
        assert_eq!(b.mcu.nets().level(ck), rest);
        b.set(reg::DR, 0x55).at(600);
        // The first data bit starts at 316.
        let first = if cpha { 316 } else { 324 };
        let pulses = 7 + u64::from(lbcl) + u64::from(m);
        let expected: Vec<_> = (0..pulses)
            .map(|bit| first + bit * BIT)
            .flat_map(|edge| [(edge, active), (edge + BIT / 2, rest)])
            .collect();
        assert_eq!(changes(&b, ck), expected, "case {case:#06b}");
        assert_eq!(changes(&b, b.tx), frame(300, 0x55, if m { 9 } else { 8 }));
    }
}

/// RM section 26.3.8: "the data is sampled on CK ... without any oversampling".
/// Figure 26-10 has the capture strobe in the middle of each data bit. RX has
/// each bit for the two cycles about that alone.
#[test]
fn in_synchronous_mode_rx_is_captured_in_the_middle_of_each_bit() {
    for lbcl in [0, LBCL] {
        let (mut b, _) = with_ck();
        b.set(reg::CR2, CLKEN | lbcl).enable(100, TE | RE);
        for index in (0..8).filter(|index| 0xA6 >> index & 1 == 0) {
            let middle = 316 + index * BIT + 8;
            b.low(middle - 1, middle + 1);
        }
        b.at(300).set(reg::DR, 0x55);
        // Sample 10 of the stop bit, which starts at 444.
        b.at(444 + 8);
        assert_eq!(b.sr() & RXNE, 0);
        b.at(444 + 9);
        assert_eq!(b.sr() & (RXNE | ERRORS), RXNE);
        assert_eq!(b.read(reg::DR), 0xA6);
    }
}

/// RM section 26.3.8: "it is impossible to receive a sync data without sending
/// data".
#[test]
fn in_synchronous_mode_nothing_is_received_without_sending() {
    let (mut b, _) = with_ck();
    b.set(reg::CR2, CLKEN).enable(100, TE | RE);
    b.send(400, 0x55, 8, true);
    b.at(1000);
    assert_eq!(b.sr() & RXNE, 0);
}

/// RM section 26.3.8: "The external CK clock is not activated during bus idle
/// periods, before actual data arrives and when the disconnect symbol is sent."
#[test]
fn a_break_has_no_clock() {
    let (mut b, ck) = with_ck();
    b.set(reg::CR2, CLKEN).enable(100, TE).at(300).set(reg::CR1, UE | TE | SBK).at(700);
    assert_eq!(b.read(reg::CR1) & SBK, 0);
    assert_eq!(changes(&b, ck), []);
}

/// RM section 26.3.8: HDSEL "must be kept cleared", and LBCL, CPOL and CPHA
/// "cannot be changed when the transmitter or receiver is enabled". The manual
/// has nothing of synchronous mode with the others.
#[test]
fn synchronous_mode_refuses_what_it_does_not_go_with() {
    for (cr3, cr1) in [(HDSEL, 0), (ABREN, 0), (0, WAKE), (0, IDLEIE)] {
        let mut b = bench();
        b.set(reg::BRR, 16).set(reg::CR2, CLKEN).set(reg::CR3, cr3);
        let text = b.refused(reg::CR1, UE | TE | cr1);
        assert!(text.contains("CLKEN"), "{text}");
    }
    let mut b = bench();
    b.set(reg::CR2, CLKEN).enable(100, TE);
    for value in [CLKEN | CPOL, CLKEN | CPHA, CLKEN | LBCL, 0] {
        assert!(b.refused(reg::CR2, value).contains("while it is enabled"));
    }
}

// ---- oversampling by 8 ----

/// Puya's HAL, `UART_BRR_SAMPLING8`: USARTDIV is fCK / (8 * baud), with its
/// fraction in the low three bits of USART_BRR. So 0x25 is 2 5/8, and a bit
/// lasts 21 cycles.
// The reference manual has the bit OVER8, and no baud rate for it.
#[test]
fn with_over8_a_bit_lasts_eight_times_usartdiv() {
    let mut b = bench();
    b.set(reg::BRR, 0x25).set(reg::CR3, OVER8).at(100).set(reg::CR1, UE | TE);
    b.at(400).set(reg::DR, 0x55).at(700);
    let expected: Vec<_> = (0..10)
        .map(|bit| (400 + bit * 21, if bit % 2 == 0 { Level::Low } else { Level::High }))
        .collect();
    assert_eq!(changes(&b, b.tx), expected);
}

/// RM0490 rev 6 figure 259, of ST's USART: samples 4, 5 and 6 of 8 give a bit.
/// Table 26-1 has their majority, and NE unless they agree.
// Puya's manual does not say which samples there are.
#[test]
fn with_over8_the_middle_samples_of_eight_give_a_bit() {
    // A bit lasts 16 cycles, and a sample two. Sample 1 of the start bit is
    // 401, so that samples 4 to 6 of the first data bit are 423, 425 and 427.
    let received = |from: u64, to: u64| {
        let mut b = bench();
        b.set(reg::BRR, 0x20).set(reg::CR3, OVER8).at(100).set(reg::CR1, UE | RE);
        b.send(400, 0xFF, 8, true);
        b.low(from, to);
        b.at(600);
        (b.sr() & (RXNE | ERRORS), b.read(reg::DR))
    };
    assert_eq!(received(419, 422), (RXNE, 0xFF));
    assert_eq!(received(422, 423), (RXNE | NE, 0xFF));
    assert_eq!(received(422, 425), (RXNE | NE, 0xFE));
    assert_eq!(received(422, 427), (RXNE, 0xFE));
    assert_eq!(received(427, 431), (RXNE, 0xFF));
}

/// No document has the samples of a start bit with OVER8. One that all of them
/// agree on is clear.
#[test]
fn with_over8_a_start_bit_with_noise_in_it_is_a_fault() {
    let mut b = bench();
    b.set(reg::BRR, 0x20).set(reg::CR3, OVER8).at(100).set(reg::CR1, UE | RE);
    b.low(200, 202);
    b.at(300);
    assert_eq!(b.sr() & (RXNE | ERRORS), 0);
    b.low(400, 408);
    let time = b.mcu.time_of_cycle(500);
    let text = b.mcu.advance_to(time).unwrap_err().to_string();
    assert!(text.contains("OVER8"), "{text}");
}

/// RM section 26.5.6: OVER8 "can only be written when UE = 0". Puya's HAL
/// leaves bit 3 of USART_BRR at 0.
#[test]
fn over8_changes_only_while_the_usart_is_off() {
    let mut b = bench();
    b.enable(100, 0);
    assert!(b.refused(reg::CR3, OVER8).contains("OVER8"));
    let mut b = bench();
    b.set(reg::BRR, 0x28).set(reg::CR3, OVER8);
    assert!(b.refused(reg::CR1, UE | RE).contains("bit 3 of USART_BRR"));
}

// ---- automatic baud rate detection ----

/// The bench with the receiver on and automatic baud rate detection, from a
/// USART_BRR that is far off.
fn detecting(abrmod: u32) -> Bench {
    let mut b = bench();
    b.set(reg::BRR, 0x1000).set(reg::CR3, ABREN | abrmod).set(reg::CR1, UE | RE);
    b
}

/// Levels on PA3 from cycle `start`, one for each bit of `length` cycles, the
/// lowest bit of `bits` first. The line is high after them.
fn line(b: &mut Bench, start: u64, bits: u32, count: u64, length: u64) {
    for index in 0..=count {
        let high = index == count || bits >> index & 1 != 0;
        let time = b.mcu.time_of_cycle(start + index * length);
        b.mcu.driver_schedule(b.sender, if high { Drive::High } else { Drive::Low }, time);
    }
}

/// `data` as a frame of 10 bits for [`line`].
fn framed(data: u32) -> u32 {
    data << 1 | 1 << 9
}

/// RM section 26.3.6: with ABRMOD 0, "the USART measures the duration of the
/// Start bit (falling edge to rising edge)", and with 1 "of the Start and of
/// the 1st data bit". USART_BRR is the length of a bit in cycles, by section
/// 26.3.4. Section 26.5.1: ABRF is set with RXNE.
#[test]
fn the_first_character_sets_the_baud_rate() {
    for abrmod in [0, ABRMOD] {
        for length in [16, 69, 1000] {
            let mut b = detecting(abrmod);
            // 0x55 starts with 10.
            line(&mut b, 1000, framed(0x55), 10, length);
            b.at(1000 + 9 * length);
            assert_eq!(b.sr() & (RXNE | ABRF), 0);
            b.at(1000 + 10 * length);
            assert_eq!(b.sr() & (RXNE | ABRF | ABRE | ERRORS), RXNE | ABRF);
            assert_eq!(b.read(reg::BRR), u32::try_from(length).unwrap());
            assert_eq!(b.read(reg::DR), 0x55);
        }
    }
}

/// RM section 26.5.1, ABRRQ: "Writing 1 to this bit resets the ABRF flag and
/// requests automatic baud rate detection for the next frame." Without it, the
/// rate stays.
#[test]
fn abrrq_measures_the_next_character_again() {
    let mut b = detecting(0);
    line(&mut b, 1000, framed(0x55), 10, 100);
    b.at(2000);
    assert_eq!(b.read(reg::DR), 0x55);
    line(&mut b, 2100, framed(0x41), 10, 100);
    b.at(3200);
    assert_eq!((b.read(reg::DR), b.read(reg::BRR)), (0x41, 100));
    let sr = b.sr();
    b.set(reg::SR, sr | ABRRQ);
    assert_eq!(b.sr() & ABRF, 0);
    line(&mut b, 4000, framed(0x43), 10, 50);
    b.at(4600);
    assert_eq!((b.read(reg::DR), b.read(reg::BRR)), (0x43, 50));
    assert_eq!(b.sr() & ABRF, ABRF);
}

/// RM section 26.3.6: it is an error if the bit's duration is "not between 16
/// and 65536 clock periods", or by "fCK/65535 and fCK/16", 65535, on which the
/// model agrees. Section 26.5.1: then "ABRE = 1, RXNE = 1, FE = 1", and ABRRQ
/// clears ABRE.
#[test]
fn a_bit_out_of_range_is_an_error() {
    for (low, error) in [(15, true), (16, false), (65_535, false), (65_536, true)] {
        let mut b = detecting(0);
        b.low(1000, 1000 + low);
        b.at(1000 + low + 2);
        assert_eq!(b.sr() & ABRE != 0, error, "{low} cycles");
        if error {
            assert_eq!(b.sr() & (ABRE | ABRF | RXNE | ERRORS), ABRE | ABRF | RXNE | FE);
            b.set(reg::SR, ABRRQ);
            assert_eq!(b.sr() & (ABRE | ABRF), 0);
        }
    }
}

/// RM section 26.3.6: ABRMOD 1 takes "Any character starting with a 10xx bit
/// pattern", and "An error is generated if the transitions on RX are not
/// sufficiently synchronized with the receiver".
#[test]
fn with_abrmod_1_another_character_is_an_error() {
    // Characters that start with 110, 1110 and 010. One that starts with 0110
    // is the same as 10 at half the rate.
    for data in [0b011, 0b0111, 0b1010] {
        let mut b = detecting(ABRMOD);
        line(&mut b, 1000, framed(data), 10, 100);
        b.at(1000 + 900);
        assert_eq!(b.sr() & (ABRE | ABRF), ABRE | ABRF, "{data:#b}");
    }
}

/// No document says how far off the edge between the two bits may be.
#[test]
fn with_abrmod_1_an_edge_out_of_step_is_a_fault() {
    let mut b = detecting(ABRMOD);
    b.low(1000, 1110);
    b.low(1200, 1300);
    let time = b.mcu.time_of_cycle(1400);
    let text = b.mcu.advance_to(time).unwrap_err().to_string();
    assert!(text.contains("out of step"), "{text}");
}

/// RM section 26.3.6: "If the USART is disabled (UE = 0) during an auto baud
/// rate operation, the BRR value may be corrupted." "Oversampling by 16 must be
/// selected". Section 26.5.6: ABRMOD changes with ABREN or UE at 0. Section
/// 26.3.6 has writing 0 to ABRF clear it, and section 26.5.1 has it read-only.
#[test]
fn automatic_baud_rate_detection_refuses_what_is_not_clear() {
    let mut b = detecting(0);
    assert!(b.refused(reg::CR3, ABREN | ABRMOD).contains("ABRMOD"));
    b.low(1000, 2000);
    b.at(1500);
    assert!(b.refused(reg::CR1, 0).contains("automatic baud rate detection"));

    let mut b = detecting(0);
    line(&mut b, 1000, framed(0x55), 10, 100);
    b.at(2100);
    assert!(b.refused(reg::SR, 0).contains("ABRF"));

    let mut b = bench();
    b.set(reg::BRR, 16).set(reg::CR3, ABREN | OVER8);
    assert!(b.refused(reg::CR1, UE | RE).contains("OVER8"));
}
