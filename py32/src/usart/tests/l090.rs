//! Tests of the PY32L090's USARTs against the PY32L090 Reference Manual
//! (Chinese) V0.2 ("RM"), on a whole PY32L090. What they share with the
//! PY32F032's and the PY32F040's is tested there.

use super::f040::{
    CARD, Usart, Wired, card_levels, card_on, dma_check, levels, wired_on, wired_to, zeros,
};
use super::*;
use crate::timer::tests::f040::alternate;
use crate::{py32l090, testing};

const APBENR1: u32 = 0x4002_103C;
const APBENR2: u32 = 0x4002_1040;

/// On the pads of PY32L090 Datasheet V1.4 table 3-3, with the interrupt of RM
/// section 10.1.3 and the requests of section 8.1.3.
const USART1: Usart = Usart {
    name: "USART1",
    base: 0x4001_3800,
    enable: (APBENR2, 14),
    irq: 27,
    pads: [9, 10],
    af: 1,
    requests: [7, 8],
};

/// Port A has no pads for USART2. These are those of port C, in AF3 and AF4
/// (table 3-5).
const USART2: Usart = Usart {
    name: "USART2",
    base: 0x4000_4400,
    enable: (APBENR1, 17),
    irq: 28,
    pads: [10, 11],
    af: 3,
    requests: [9, 10],
};

fn wired(usart: &Usart) -> Wired {
    if usart.name == "USART1" {
        return wired_on(py32l090::device(), usart);
    }
    let (register, bit) = usart.enable;
    let mut bench = testing::Bench::with(Config::new(py32l090::device()), usart.base)
        .enable(0x4002_1034, 1 << 2) // RCC_IOPENR: GPIOC
        .enable(register, 1 << bit);
    alternate(&mut bench, "PC10", 3);
    alternate(&mut bench, "PC11", 4);
    wired_to(bench, ["PC10".into(), "PC11".into()], usart.irq)
}

/// USART1 in smartcard mode from cycle 100, with a card on PA9.
fn card(cr1: u32, cr2: u32, cr3: u32, gtpr: u32) -> Wired {
    card_on(wired(&USART1), cr1, cr2, cr3, gtpr)
}

/// RM section 30.5, and sections 6.4.9 and 6.4.15 for the clock and the reset.
#[test]
fn each_usart_has_its_registers_its_clock_and_its_reset() {
    for (usart, reset) in [(USART1, 0x4002_1030), (USART2, 0x4002_102C)] {
        let mut w = wired(&usart);
        for register in L090_REGISTERS {
            assert_eq!(Some(w.bench.read(register.offset)), register.reset, "{}", register.name);
        }
        w.bench.set(reg::BRR, 16).set(reg::CR1, UE | TE);
        w.bench.mcu.write(reset, Size::Word, 1 << usart.enable.1).unwrap();
        w.bench.mcu.write(reset, Size::Word, 0).unwrap();
        assert_eq!(w.bench.read(reg::CR1), 0);
        w.bench.mcu.write(usart.enable.0, Size::Word, 0).unwrap();
        assert!(w.bench.unreadable(reg::SR).contains("clock"));
    }
}

/// RM section 30.3, with the interrupts of section 10.1.3.
#[test]
fn each_usart_sends_and_receives_and_interrupts() {
    for usart in [USART1, USART2] {
        let mut w = wired(&usart);
        w.bench.at(100).set(reg::BRR, 16).set(reg::CR1, UE | TE | RE | RXNEIE);
        w.bench.at(300).set(reg::DR, 0x55);
        w.send(300, levels(0xA6));
        w.bench.at(300 + 9 * BIT);
        assert!(!w.bench.requests(w.irq), "{}", usart.name);
        w.bench.at(300 + 10 * BIT + 4);
        assert!(w.bench.requests(w.irq), "{}", usart.name);
        assert_eq!(w.bench.read(reg::SR), TXLSEF | TXE | TC | RXNE);
        assert_eq!(w.bench.read(reg::DR), 0xA6);
        assert_eq!(w.changes(w.tx, 300), frame(300, 0x55, 8));
    }
}

/// RM section 30.3.17, with the requests of section 8.1.3.
#[test]
fn the_dma_serves_each_usart() {
    for usart in [USART1, USART2] {
        dma_check(wired(&usart), &usart, 1 << 5);
    }
}

/// RM section 30.5.4: SWAP exchanges the pins, here in IrDA mode, which the
/// PY32F032's USART does not have.
#[test]
fn swap_exchanges_the_pins_in_irda_mode() {
    let mut w = wired_on(py32l090::device(), &Usart { pads: [10, 9], ..USART1 });
    w.bench.at(100).set(reg::BRR, 64).set(reg::GTPR, 1).set(reg::CR3, IREN);
    w.bench.set(reg::CR1, SWAP).set(reg::CR1, UE | TE | RE | SWAP);
    w.bench.at(800).set(reg::DR, 0x35).at(1500);
    let starts: Vec<_> = w.changes(w.tx, 101).iter().step_by(2).map(|change| change.0).collect();
    assert_eq!(starts, zeros(800, 0x35).iter().map(|bit| bit + 16).collect::<Vec<_>>());
    w.pulses(zeros(1600, 0xA6), 12);
    w.bench.at(1600 + 10 * 64);
    assert_eq!(w.bench.read(reg::DR), 0xA6);
}

/// RM section 30.5.4 has MSBFIRST, SWAP and DATAINV writable with UE at 0 only,
/// and not M, WAKE, PCE and PS, as the PY32F032's manual does.
#[test]
fn msbfirst_swap_and_datainv_change_only_while_the_usart_is_off() {
    for bit in [MSBFIRST, SWAP, DATAINV] {
        let mut w = wired(&USART1);
        w.bench.set(reg::CR1, UE);
        assert!(w.bench.refused(reg::CR1, UE | bit).contains("while UE is set"), "{bit:#x}");
        w.bench.set(reg::CR1, 0).set(reg::CR1, bit);
        assert_eq!(w.bench.read(reg::CR1), bit);
    }
    let mut w = wired(&USART1);
    w.bench.set(reg::CR1, UE);
    for bit in [M, WAKE, PCE, PS] {
        w.bench.set(reg::CR1, UE | bit);
        assert_eq!(w.bench.read(reg::CR1), UE | bit);
    }
}

/// RM section 30.5.1: TXLSEF tells that the shift register is empty, requests
/// the interrupt with TXLSEIE, and is cleared by a write of USART_DR.
#[test]
fn txlsef_tells_that_the_shift_register_is_empty() {
    let mut w = wired(&USART1);
    w.bench.at(100).set(reg::BRR, 16).set(reg::CR1, UE | TE);
    assert!(!w.bench.requests(w.irq));
    w.bench.set(reg::CR3, TXLSEIE);
    assert!(w.bench.requests(w.irq));
    w.bench.at(300).set(reg::DR, 0x55).set(reg::DR, 0x55);
    for cycle in [300, 301, 300 + 10 * BIT + 1, 300 + 20 * BIT - 1] {
        w.bench.at(cycle);
        assert_eq!(w.bench.read(reg::SR) & TXLSEF, 0, "cycle {cycle}");
        assert!(!w.bench.requests(w.irq));
    }
    w.bench.at(300 + 20 * BIT + 2);
    assert_eq!(w.bench.read(reg::SR) & (TXLSEF | TXBUSY | TC), TXLSEF | TC);
    assert!(w.bench.requests(w.irq));
    // A break is in the shift register too.
    w.bench.at(700).set(reg::CR1, UE | TE | SBK).at(710);
    assert_eq!(w.bench.read(reg::SR) & (TXLSEF | TXBUSY), TXBUSY);
    w.bench.at(900);
    assert_eq!(w.bench.read(reg::SR) & (TXLSEF | TXBUSY), TXLSEF);
}

/// RM section 30.3.15: "the empty shift register" starts the guard time, after
/// which TC is set.
#[test]
fn txlsef_is_set_before_the_guard_time_and_tc_after_it() {
    let mut w = card(TE, 0, 0, 4 << 8);
    w.bench.at(200).set(reg::DR, 0x35).set(reg::SR, !TC);
    let end = 208 + 11 * BIT + BIT / 2;
    for (cycle, flags) in [
        (end - 1, TXBUSY),
        (end + 1, TXLSEF),
        (end + 4 * BIT - 1, TXLSEF),
        (end + 4 * BIT + 1, TXLSEF | TC),
    ] {
        w.bench.at(cycle);
        assert_eq!(w.bench.read(reg::SR) & (TXLSEF | TXBUSY | TC), flags, "cycle {cycle}");
    }
}

/// RM section 30.3.15: the USART inserts the guard time between two characters.
#[test]
fn the_guard_time_passes_between_two_characters() {
    for gt in [0, 1, 5] {
        let mut w = card(TE, 0, 0, gt << 8);
        w.bench.at(200).set(reg::DR, 0x35).set(reg::DR, 0x35).at(800);
        let second = 208 + (12 + u64::from(gt)) * BIT;
        let expected: Vec<_> =
            [208, second].into_iter().flat_map(|start| frame(start, 0x35, 9)).collect();
        assert_eq!(w.changes(w.tx, 101), expected, "GT {gt}");
    }
}

/// RM section 30.5.5, ERSW: a NACK lasts 1 bit with 3, 1.5 bits with 2, and 2
/// bits with 1 and 0. Section 30.5.1, WAIT_RPT: it is set as the NACK starts,
/// until the next start bit.
#[test]
fn a_nack_lasts_as_long_as_ersw_has_it() {
    for (ersw, halves) in [(0, 4), (1, 4), (2, 3), (3, 2)] {
        let mut w = card(RE, ersw << 26, NACK, 0);
        w.card_sends(300, card_levels(0x35, false).into_iter().chain([true]));
        let stop = 300 + 10 * BIT;
        w.bench.at(stop + 7);
        assert_eq!(w.bench.read(reg::SR) & WAIT_RPT, 0);
        w.bench.at(stop + 4 * BIT);
        let end = stop + BIT / 2 + halves * BIT / 2;
        let nack = [(stop + BIT / 2, Level::Low), (end, Level::High)];
        assert_eq!(w.changes(w.tx, stop + 1), nack, "ERSW {ersw}");
        assert_eq!(w.bench.read(reg::SR) & (WAIT_RPT | RXNE | ERRORS), WAIT_RPT | RXNE | PE);
        assert_eq!(w.bench.read(reg::DR) & 0xFF, 0x35);
        // The card sends it again.
        w.card_sends(600, card_levels(0x35, true).into_iter().chain([true]));
        w.bench.at(600 + BIT);
        assert_eq!(w.bench.read(reg::SR) & WAIT_RPT, 0);
        w.bench.at(600 + 12 * BIT);
        assert_eq!(w.bench.read(reg::SR) & (WAIT_RPT | RXNE | ERRORS), RXNE);
    }
}

/// RM section 30.5.1, WAIT_RPT: a transmission clears it as well.
#[test]
fn a_transmission_ends_the_wait_for_a_character() {
    let mut w = card(TE | RE, 0, NACK, 0);
    w.card_sends(300, card_levels(0x35, false).into_iter().chain([true]));
    w.bench.at(600);
    assert_eq!(w.bench.read(reg::SR) & WAIT_RPT, WAIT_RPT);
    w.bench.set(reg::DR, 0x11).at(602);
    assert_eq!(w.bench.read(reg::SR) & WAIT_RPT, 0);
}

/// RM section 30.5.5, TREPEN: without it a NACK sets TXPE, which requests the
/// interrupt with PEIE. Section 30.5.1: writing 0 clears it.
#[test]
fn a_nack_sets_the_transmitters_txpe() {
    for nacked in [false, true] {
        let mut w = card(TE | RE | PEIE, 0, NACK, 0);
        w.bench.at(200).set(reg::DR, 0x35);
        let stop = 208 + 10 * BIT;
        w.card_sends(stop + 8, [!nacked, true]);
        w.bench.at(stop + 2 * BIT);
        let expected = if nacked { TXPE | FE } else { 0 };
        assert_eq!(w.bench.read(reg::SR) & (TXPE | ERRORS), expected);
        assert_eq!(w.bench.requests(w.irq), nacked);
        w.bench.set(reg::SR, !TXPE);
        assert_eq!(w.bench.read(reg::SR) & TXPE, 0);
        assert!(!w.bench.requests(w.irq));
    }
}

/// Send `count` characters from cycle `start`, and read each.
fn block(w: &mut Wired, start: u64, count: u64) {
    for start in (start..).step_by(12 * BIT as usize).take(count as usize) {
        w.send(start, levels(0x11));
        w.bench.at(start + 11 * BIT).read(reg::DR);
    }
}

/// RM section 30.5.1, EOBF: it is set once BLEN + 4 characters have come, and
/// requests the interrupt with EOBIE. Section 30.5.8: outside smartcard mode
/// writing 0 to it or clearing RE starts the count anew.
#[test]
fn eobf_tells_of_the_end_of_a_block() {
    for blen in [0, 3] {
        let mut w = wired(&USART1);
        w.bench.at(100).set(reg::BRR, 16).set(reg::RTOR, blen << 24).set(reg::CR3, EOBIE);
        w.bench.set(reg::CR1, UE | RE);
        let count = u64::from(blen) + 4;
        let mut start = 300;
        for anew in 0..3 {
            block(&mut w, start, count - 1);
            assert_eq!(w.bench.read(reg::SR) & EOBF, 0, "BLEN {blen}, {anew}");
            start += 12 * BIT * (count - 1);
            if anew == 1 {
                w.bench.set(reg::CR1, UE).set(reg::CR1, UE | RE);
                continue;
            }
            block(&mut w, start, 1);
            assert_eq!(w.bench.read(reg::SR) & EOBF, EOBF, "BLEN {blen}, {anew}");
            assert!(w.bench.requests(w.irq));
            w.bench.set(reg::SR, !EOBF);
            assert!(!w.bench.requests(w.irq));
            start += 12 * BIT;
        }
    }
}

/// RM section 30.3.15.1: the counter is reset as the USART sends, which section
/// 30.5.8 has as TXE at 0, and counts what it receives.
#[test]
fn a_transmission_starts_a_smartcards_block_anew() {
    let mut w = card(TE | RE, 0, 0, 0);
    let sends = |w: &mut Wired, start, count: u64| {
        for start in (start..).step_by(12 * BIT as usize).take(count as usize) {
            w.card_sends(start, card_levels(0x11, true).into_iter().chain([true]));
            w.bench.at(start + 12 * BIT - 1).read(reg::DR);
        }
    };
    sends(&mut w, 300, 3);
    w.bench.at(900).set(reg::DR, 0x35).at(900 + 13 * BIT).read(reg::DR);
    sends(&mut w, 1200, 3);
    assert_eq!(w.bench.read(reg::SR) & EOBF, 0);
    sends(&mut w, 1200 + 36 * BIT, 1);
    assert_eq!(w.bench.read(reg::SR) & EOBF, EOBF);
}

/// The character TS of a card with the inverse convention, LHHL LLL LLH.
const INVERSE: [bool; 10] = [false, true, true, false, false, false, false, false, false, true];

/// RM section 30.3.15.2: with MSBFIRST and DATAINV, LHHL LLL LLH is 3Fh, whose
/// parity is even. In the direct convention it is 03h with a parity error.
#[test]
fn ts_tells_the_convention_of_a_card() {
    for (cr1, received) in [(MSBFIRST | DATAINV, 0x3F), (0, 0x103)] {
        let mut w = card(RE | cr1, 0b11 << 26, NACK, 0);
        w.card_sends(300, INVERSE.into_iter().chain([true]));
        w.bench.at(300 + 12 * BIT);
        let pe = if cr1 == 0 { PE } else { 0 };
        assert_eq!(w.bench.read(reg::SR) & (RXNE | ERRORS), RXNE | pe);
        assert_eq!(w.bench.read(reg::DR), received);
        assert_eq!(w.changes(w.tx, 300 + 10 * BIT + 1).is_empty(), cr1 != 0, "a NACK");
    }
}

/// The same section, for a character that is sent.
#[test]
fn the_inverse_convention_sends_the_parity_bit_last_and_inverted() {
    let mut w = card(TE | MSBFIRST | DATAINV, 0, 0, 0);
    w.bench.at(200).set(reg::DR, 0x3F).at(500);
    let sent: Vec<_> = (0..10)
        .map(|bit| {
            let time = w.bench.mcu.time_of_cycle(208 + bit * BIT + 8);
            w.bench.mcu.nets().level_at(w.tx, time) == Level::High
        })
        .collect();
    assert_eq!(sent, INVERSE);
}

/// A half-word write puts its data in both halves (RM section 9.3.6.1).
#[test]
fn a_half_word_reaches_the_upper_half_too() {
    let mut w = wired(&USART1);
    for (offset, value, read) in [
        (reg::CR3, 1 << 14 | EIE, EOBIE | 1 << 14 | EIE),
        (reg::CR2, CPHA, RTOEN | CPHA),
        (reg::RTOR, 0x1234, 0x1234_1234),
    ] {
        w.bench.mcu.write(USART1.base + offset, Size::Half, value).unwrap();
        assert_eq!(w.bench.read(offset), read, "{offset:#x}");
    }
}

/// RM sections 30.5.4 to 30.5.7, and what the manual does not say: when a
/// character is sent again by itself, and from when the timeout of a smartcard
/// counts.
#[test]
fn what_is_reserved_or_undecided_is_refused() {
    for (offset, value, what) in [
        (reg::CR1, 1 << 14, "reserved"),
        (reg::CR1, 1 << 16, "reserved"),
        (reg::CR2, 1 << 4, "reserved"),
        (reg::CR2, 1 << 15, "reserved"),
        (reg::CR2, 1 << 31, "reserved"),
        (reg::CR2, 1 << 28, "REP_T"),
        (reg::CR2, 1 << 29, "TREPEN"),
        (reg::CR2, 1 << 30, "RREPEN"),
        // Section 30.5.5: it is writable with SCEN at 1 only.
        (reg::CR2, ERSW, "ERSW without SCEN"),
        (reg::CR3, 1 << 15, "reserved"),
        (reg::CR3, 1 << 28, "reserved"),
        (reg::CR1, UE | M | MSBFIRST | PCE, "MSBFIRST with PCE"),
    ] {
        let mut w = wired(&USART1);
        let text = w.bench.refused(offset, value);
        assert!(text.contains(what), "{offset:#x} {value:#x}: {text}");
    }
    let mut w = wired(&USART1);
    w.bench.set(reg::BRR, 16).set(reg::CR3, SCEN).set(reg::CR2, CARD[1] | RTOEN);
    assert!(w.bench.refused(reg::CR1, CARD[0]).contains("RTOEN"));
}
