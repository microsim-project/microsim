//! Tests of LIN, IrDA and smartcard mode against the CH32V003 Reference Manual
//! V1.9 ("RM"). It lacks some lengths, for which the tests cite ST's RM0383 rev
//! 4, whose USART has the same registers.

use super::*;

/// A cycle of HCLK, at 8 MHz.
const CYCLE_NS: u64 = 125;

/// The chip of [`usart`] with the other registers set, and then USART_CTLR1 at
/// UE and `cr1`, once an idle frame has passed.
fn in_mode(cr1: u32, cr2: u32, cr3: u32, gpr: u32) -> (Standalone, DriverId) {
    let (mut mcu, sender) = usart();
    for (offset, value) in [(reg::CR2, cr2), (reg::CR3, cr3), (reg::GTPR, gpr)] {
        reg_set(&mut mcu, offset, value);
    }
    reg_set(&mut mcu, reg::CR1, UE | cr1);
    wait(&mut mcu, bits(13));
    (mcu, sender)
}

/// The stretches of `level` on `pad` after `start` that are over: the cycles
/// from the first one's start, and how many it lasts.
fn stretches(mcu: &Standalone, pad: &str, level: Level, start: Time) -> Vec<(u64, u64)> {
    let history = mcu.nets().history(mcu.pad(pad).unwrap()).iter();
    let changes: Vec<_> = history.filter(|(time, _)| *time >= start).copied().collect();
    let found: Vec<_> = changes.windows(2).filter(|pair| pair[0].1 == level).collect();
    let cycles = |time: Time| time.as_ps() / (CYCLE_NS * 1000);
    let first = found.first().map_or(0, |pair| cycles(pair[0].0));
    found
        .into_iter()
        .map(|pair| (cycles(pair[0].0) - first, cycles(pair[1].0 - pair[0].0)))
        .collect()
}

/// Hold `sender`'s net low for `cycles`, and high for three bits after it.
fn pull(mcu: &mut Standalone, sender: DriverId, cycles: u64) {
    mcu.drive(sender, Drive::Low);
    wait(mcu, Time::from_ns(CYCLE_NS * cycles));
    mcu.drive(sender, Drive::High);
    wait(mcu, bits(3));
}

// ---- LIN ----

/// RM section 12.10.5, LINEN: it "enables the capability to send LIN Synch
/// Breaks using the SBK bit". RM0383 section 19.3.8 has them 13 bits long.
#[test]
fn in_lin_mode_sbk_sends_13_bits_of_low() {
    let (mut mcu, _) = in_mode(TE, LINEN, 0, 0);
    let start = mcu.now();
    reg_set(&mut mcu, reg::CR1, UE | TE | SBK);
    wait(&mut mcu, bits(16));
    let low = stretches(&mcu, "PD5", Level::Low, start);
    assert_eq!(low, [(0, 13 * u64::from(BRR))]);
    assert_eq!(reg_read(&mut mcu, reg::CR1) & SBK, 0);
}

/// RM section 12.10.5, LBDL: "1: 11-bit Break character detection. 0: 10-bit".
/// Section 12.10.1: LBD requests the interrupt with LBDIE, and software clears
/// it.
#[test]
fn lbd_tells_of_a_break_of_10_or_11_bits() {
    let bit = u64::from(BRR);
    for (lbdl, needs) in [(0, 10), (LBDL, 11)] {
        for length in [needs - 1, needs, 13] {
            let (mut mcu, sender) = in_mode(RE, LINEN | LBDIE | lbdl, 0, 0);
            pull(&mut mcu, sender, length * bit);
            let is_break = length >= needs;
            assert_eq!(reg_read(&mut mcu, reg::SR) & LBD != 0, is_break, "{length} bits");
            assert_eq!(requested(&mcu), is_break, "{length} bits");
            reg_set(&mut mcu, reg::SR, !LBD);
            assert_eq!(reg_read(&mut mcu, reg::SR) & LBD, 0);
            assert!(!requested(&mcu));
        }
    }
}

// ---- IrDA ----

/// RM section 12.7: "in SIR send logic, the high level is 0 and the low level
/// is 1". RM0383 section 19.3.12 has the pulse last 3/16 of a bit, and three
/// periods of the divided clock with IRLP. RM section 12.10.7 has PSC divide
/// HCLK with IRLP, and at 1 without.
#[test]
fn in_irda_mode_each_0_is_a_pulse_of_high() {
    let bit = u64::from(BRR);
    for (irlp, psc, width) in [(0, 1, 30), (IRLP, 4, 12)] {
        let (mut mcu, _) = in_mode(TE, 0, IREN | irlp, psc);
        assert_eq!(level(&mcu, "PD5"), Level::Low);
        let start = mcu.now();
        reg_set(&mut mcu, reg::DR, 0xA5);
        wait(&mut mcu, bits(11));
        // The start bit, and the bits 1, 3, 4 and 6 of 0xA5.
        let expected = [0, 2, 4, 5, 7].map(|at| (at * bit, width));
        assert_eq!(stretches(&mcu, "PD5", Level::High, start), expected, "PSC {psc}");
    }
}

/// RM section 12.7: "In SIR receive logic, the high level is 1 and the low
/// level is 0".
#[test]
fn in_irda_mode_a_pulse_of_low_is_received_as_a_0() {
    let (mut mcu, sender) = in_mode(RE, 0, IREN, 1);
    // A frame of 0xA5 with its stop bit.
    for bit in [false].into_iter().chain((0..8).map(|n| 0xA5 >> n & 1 != 0)).chain([true]) {
        mcu.drive(sender, if bit { Drive::High } else { Drive::Low });
        wait(&mut mcu, Time::from_ns(CYCLE_NS * 30));
        mcu.drive(sender, Drive::High);
        wait(&mut mcu, Time::from_ns(CYCLE_NS * 130));
    }
    wait(&mut mcu, bits(1));
    assert_eq!(reg_read(&mut mcu, reg::SR) & (RXNE | FE | NE), RXNE);
    assert_eq!(reg_read(&mut mcu, reg::DR), 0xA5);
}

// ---- smartcard ----

/// RM section 12.6: "8 bits of data plus 1 bit of parity", and 1.5 stop bits.
const CARD_CR1: u32 = M | PCE;
const CARD_CR2: u32 = STOP | STOP_HALF;

/// The chip in smartcard mode with a card on PD5, which has the "open-drain
/// output plus a pull" of RM section 12.6, and nothing on PD6.
fn with_card(cr1: u32, cr2: u32, cr3: u32, gpr: u32) -> (Standalone, DriverId) {
    let (mut mcu, _) = usart();
    set_up(&mut mcu, "PD5", MULTIPLEXED_OPEN_DRAIN);
    let card = bench(&mut mcu, "PD5");
    let pull = bench(&mut mcu, "PD5");
    mcu.drive(pull, Drive::PullUp);
    mcu.drive(card, Drive::HighZ);
    for (offset, value) in [(reg::CR2, CARD_CR2 | cr2), (reg::CR3, SCEN | cr3), (reg::GTPR, gpr)] {
        reg_set(&mut mcu, offset, value);
    }
    reg_set(&mut mcu, reg::CR1, UE | CARD_CR1 | cr1);
    wait(&mut mcu, bits(13));
    (mcu, card)
}

/// RM section 12.6: the frame has a parity bit, and "the TC flag ... can delay
/// the GT (protection time)". Section 12.10.7: TC "is set after this guard time
/// value", in bits.
#[test]
fn a_smartcard_frame_has_parity_and_tc_waits_for_the_guard_time() {
    let bit = u64::from(BRR);
    for guard in [0, 4] {
        let (mut mcu, _) = with_card(TE, 0, 0, (guard as u32) << 8 | 1);
        reg_read(&mut mcu, reg::SR);
        let start = mcu.now();
        reg_set(&mut mcu, reg::DR, 0x07);
        // Half a bit before the frame, of 10 bits and 1.5 stop bits.
        wait(&mut mcu, bits(12 + guard) - Time::from_us(5));
        assert_eq!(reg_read(&mut mcu, reg::SR) & TC, 0, "GT {guard}");
        wait(&mut mcu, Time::from_us(10));
        assert_eq!(reg_read(&mut mcu, reg::SR) & TC, TC, "GT {guard}");
        // The start bit, and the zeros in bits 3 to 7. The parity of 0x07 is 1.
        let low = stretches(&mcu, "PD5", Level::Low, start);
        assert_eq!(low, [(0, bit), (4 * bit, 5 * bit)], "GT {guard}");
    }
}

/// RM section 12.6: the card "actively pulls the TX down by one cycle during
/// the stop bit, and the sender detects the NACK signal, which generates a
/// frame error".
#[test]
fn a_nack_of_the_card_sets_fe() {
    for nack in [false, true] {
        let (mut mcu, card) = with_card(TE | RE, 0, 0, 1);
        reg_set(&mut mcu, reg::DR, 0x07);
        // Half a bit, 10 bits and half a stop bit.
        wait(&mut mcu, bits(11));
        mcu.drive(card, if nack { Drive::Low } else { Drive::HighZ });
        wait(&mut mcu, bits(1));
        mcu.drive(card, Drive::HighZ);
        wait(&mut mcu, bits(1));
        assert_eq!(reg_read(&mut mcu, reg::SR) & FE != 0, nack);
    }
}

/// RM section 12.6: the receiver sends the NACK if it "detects a parity error",
/// with NACK set (section 12.10.6).
#[test]
fn a_parity_error_is_answered_with_a_nack() {
    let bit = u64::from(BRR);
    for (nack, wrong) in [(NACK, true), (NACK, false), (0, true)] {
        let (mut mcu, card) = with_card(RE, 0, nack, 1);
        let parity = !wrong;
        let data = (0..8).map(|n| 0x07 >> n & 1 != 0);
        for high in [false].into_iter().chain(data).chain([parity]) {
            mcu.drive(card, if high { Drive::HighZ } else { Drive::Low });
            wait(&mut mcu, bits(1));
        }
        mcu.drive(card, Drive::HighZ);
        let end = mcu.now();
        wait(&mut mcu, bits(3));
        let answer = stretches(&mcu, "PD5", Level::Low, end + Time::from_us(1));
        let expected: &[_] = if nack != 0 && wrong { &[bit] } else { &[] };
        let lengths: Vec<_> = answer.iter().map(|&(_, length)| length).collect();
        assert_eq!(lengths, expected, "NACK {nack}, wrong {wrong}");
        assert_eq!(reg_read(&mut mcu, reg::SR) & PE != 0, wrong);
        assert_eq!(reg_read(&mut mcu, reg::DR) & 0xFF, 0x07);
    }
}

/// RM sections 12.6 and 12.10.7: CK has HCLK over twice PSC, of which the lower
/// five bits count, whether there is a frame or not.
#[test]
fn ck_has_the_clock_of_the_card() {
    for (psc, half) in [(1, 1), (5, 5), (31, 31), (0x22, 2)] {
        let (mut mcu, _) = with_card(TE, CLKEN, 0, psc);
        set_up(&mut mcu, "PD4", MULTIPLEXED);
        let start = mcu.now() + Time::from_us(10);
        wait(&mut mcu, Time::from_us(100));
        let high = stretches(&mcu, "PD4", Level::High, start);
        assert!(high.len() > 5 && high[1..].iter().all(|&(_, length)| length == half), "{psc}");
        assert_eq!(high[2].0 - high[1].0, 2 * half, "{psc}");
    }
}

/// RM sections 12.6 and 12.7 have the modes exclude each other, and section
/// 12.10.7 has PSC 0 reserved and only 1 without IRLP.
#[test]
fn modes_that_exclude_each_other_are_refused() {
    let card = UE | TE | CARD_CR1;
    for (cr1, cr2, cr3, gpr, text) in [
        (UE | TE, LINEN, IREN, 1, "LIN mode"),
        (UE | TE, LINEN, HDSEL, 1, "LIN mode"),
        (UE | TE, STOP, IREN, 1, "IrDA mode"),
        (UE | TE, 0, IREN | HDSEL, 1, "IrDA mode"),
        (UE | TE, 0, IREN, 0, "PSC 0"),
        (UE | TE, 0, IREN, 2, "PSC above 1"),
        (card, CARD_CR2, SCEN | IREN, 1, "mode"),
        (card, CARD_CR2, SCEN | HDSEL, 1, "smartcard mode"),
        (UE | TE, CARD_CR2, SCEN, 1, "smartcard mode"),
        (UE | TE, STOP_HALF, 0, 0, "0.5 or 1.5 bits"),
    ] {
        let (mut mcu, _) = usart();
        for (offset, value) in [(reg::CR2, cr2), (reg::CR3, cr3), (reg::GTPR, gpr)] {
            reg_set(&mut mcu, offset, value);
        }
        refused(&mut mcu, USART1 + reg::CR1, cr1, text);
    }
}
