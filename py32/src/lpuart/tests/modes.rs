//! Tests of the modes that only Puya's LPUART has in the model.

use microsim_stm32::usart::puya::{
    ADDM7, CMF, CMIE, DATAINV, DDRE, DEM, DEP, HDSEL, MME, MMRQ, MSBFIRST, OVRDIS, RWU, RXINV,
    SBKF, SBKRQ, SWAP, TXINV, WUF, WUFIE, WUS_ADDRESS, WUS_RXNE, WUS_START,
};
use microsim_stm32::usart::{BUSY, FE, IDLE, ORE, TC, WAKE};

use super::*;

/// A bit with [`BRR_4`] and PCLK at 8 MHz.
const BIT: Time = Time::from_ns(500);
const ERRORS: u32 = PE | FE | NE | ORE;

/// `count` bits.
fn bits(count: u64) -> Time {
    Time::from_ps(BIT.as_ps() * count)
}

/// An LPUART on PCLK with [`BRR_4`], LPUART_CR2 and LPUART_CR3 at `cr2` and
/// `cr3`, and `cr1` set besides UE, once an idle frame is over.
fn on(cr1: u32, cr2: u32, cr3: u32) -> Wired {
    let mut w = wired(Clock::Pclk);
    w.bench.set(reg::BRR, BRR_4).set(reg::CR2, cr2).set(reg::CR3, cr3).set(reg::CR1, UE | cr1);
    w.after(bits(30));
    w
}

impl Wired {
    /// Have the bench drive the pin of TX, and leave RX floating.
    fn cross(&mut self, drive: Drive) {
        self.bench.mcu.drive(self.sender, Drive::HighZ);
        let outside = self.bench.mcu.sim.component_add("other end", None);
        self.bench.mcu.sim.rails_set(outside, self.bench.mcu.rails);
        let nets = self.bench.mcu.nets_mut();
        self.sender = nets.driver_add(self.tx, outside, Electrical::PLACEHOLDER);
        self.bench.mcu.drive(self.sender, drive);
    }

    /// The levels of the `count` bits that `net` has from `start` on.
    fn levels(&self, net: NetId, start: Time, count: u64) -> Vec<Level> {
        let middle = |bit| start + bits(bit) + Time::from_ps(BIT.as_ps() / 2);
        (0..count).map(|bit| self.bench.mcu.nets().level_at(net, middle(bit))).collect()
    }

    /// Send a frame of `data` to the LPUART, and wait until it has it.
    fn receives(&mut self, data: u16) -> &mut Self {
        let start = self.now();
        self.send(data, 8, start, BIT);
        self.after(bits(11))
    }

    fn isr(&mut self, flags: u32) -> u32 {
        self.bench.read(reg::ISR) & flags
    }
}

/// A frame of the eight bits `data` with its start and stop bits, the first
/// lowest, as levels, inverted if `inverted`.
fn frame(data: u16, inverted: bool) -> Vec<Level> {
    let line = 1 << 9 | data << 1;
    let high = |bit: u32| (line >> bit & 1 != 0) != inverted;
    (0..10).map(|bit| if high(bit) { Level::High } else { Level::Low }).collect()
}

/// RM section 29.4.2, DATAINV and MSBFIRST: the data bits are inverted, and bit
/// 7 follows the start bit.
#[test]
fn the_bits_of_a_word_can_be_inverted_and_reversed() {
    for (cr2, line) in [(0, 0x31), (DATAINV, 0xCE), (MSBFIRST, 0x8C), (DATAINV | MSBFIRST, 0x73)] {
        let mut w = on(TE | RE, cr2, 0);
        w.bench.set(reg::TDR, 0x31);
        let start = w.now();
        w.after(bits(11));
        assert_eq!(w.levels(w.tx, start, 10), frame(line, false), "{cr2:#x}");
        w.receives(line);
        assert_eq!(w.isr(RXNE | ERRORS), RXNE);
        assert_eq!(w.bench.read(reg::RDR), 0x31, "{cr2:#x}");
    }
}

/// RM section 29.4.2, DATAINV: "the parity bit is inverted too".
#[test]
fn datainv_inverts_the_parity_bit() {
    let mut w = on(TE | RE | PCE, DATAINV, 0);
    // 0x31 has three ones, so that an even parity bit is 1: 0xB1.
    w.bench.set(reg::TDR, 0x31);
    let start = w.now();
    w.after(bits(11));
    assert_eq!(w.levels(w.tx, start, 10), frame(0x4E, false));
    w.receives(0x4E);
    assert_eq!(w.isr(RXNE | ERRORS), RXNE);
    assert_eq!(w.bench.read(reg::RDR), 0xB1);
    w.receives(0x4F);
    assert_eq!(w.isr(RXNE | ERRORS), RXNE | PE);
}

/// RM section 29.4.2, TXINV and RXINV: an idle line is low, and so on.
#[test]
fn the_levels_of_tx_and_rx_can_be_inverted() {
    let mut w = on(TE, TXINV, 0);
    assert_eq!(w.bench.mcu.nets().level(w.tx), Level::Low);
    w.bench.set(reg::TDR, 0x31);
    let start = w.now();
    w.after(bits(11));
    assert_eq!(w.levels(w.tx, start, 10), frame(0x31, true));

    let mut w = on(0, RXINV, 0);
    w.bench.mcu.drive(w.sender, Drive::Low);
    w.after(bits(1));
    w.bench.set(reg::CR1, UE | RE);
    let start = w.now() + bits(1);
    for (bit, level) in (0..).zip(frame(0x31, true)) {
        let drive = if level == Level::High { Drive::High } else { Drive::Low };
        w.bench.mcu.driver_schedule(w.sender, drive, start + bits(bit));
    }
    w.after(bits(12));
    assert_eq!(w.isr(RXNE | ERRORS), RXNE);
    assert_eq!(w.bench.read(reg::RDR), 0x31);
}

/// RM section 29.4.2, SWAP: "the TX and RX pins are exchanged".
#[test]
fn swap_exchanges_the_pins_of_tx_and_rx() {
    let mut w = wired(Clock::Pclk);
    let rx = w.bench.mcu.pad("PA2").unwrap();
    w.cross(Drive::High);
    w.bench.set(reg::BRR, BRR_4).set(reg::CR1, UE | RE).set(reg::CR1, 0);
    w.bench.set(reg::CR2, SWAP).set(reg::CR1, UE | TE | RE);
    w.after(bits(30));
    w.bench.set(reg::TDR, 0x31);
    let start = w.now();
    w.receives(0xA6);
    assert_eq!(w.levels(rx, start, 10), frame(0x31, false));
    assert_eq!(w.isr(RXNE | ERRORS), RXNE);
    assert_eq!(w.bench.read(reg::RDR), 0xA6);
}

/// RM section 29.4.2: LPUART_CR2 and the format bits of LPUART_CR3 change
/// "only when the LPUART is disabled (UE=0)".
#[test]
fn the_modes_change_only_while_ue_is_clear() {
    for value in [SWAP, RXINV, TXINV, DATAINV, MSBFIRST] {
        assert!(on(RE, 0, 0).bench.refused(reg::CR2, value).contains("UE is set"));
    }
    for value in [HDSEL, OVRDIS, DDRE, DEM, DEP, WUS_START] {
        assert!(on(RE, 0, 0).bench.refused(reg::CR3, value).contains("UE is set"));
    }
    let mut w = wired(Clock::Pclk);
    w.bench.set(reg::BRR, BRR_4).set(reg::CR2, MSBFIRST);
    assert!(w.bench.refused(reg::CR1, UE | RE | PCE).contains("MSBFIRST with PCE"));
}

/// RM section 29.2.10: "when no data is transmitted, the TX pin is released",
/// in a push-pull pin, to tell a high level from a release.
#[test]
fn in_half_duplex_mode_tx_is_released_between_frames() {
    let mut w = on(TE, 0, HDSEL);
    assert_eq!(w.bench.mcu.nets().level(w.tx), Level::Floating);
    w.bench.set(reg::TDR, 0x31).set(reg::TDR, 0x31);
    let start = w.now();
    w.after(bits(22));
    let frames = [frame(0x31, false), frame(0x31, false), vec![Level::Floating]].concat();
    assert_eq!(w.levels(w.tx, start, 21), frames);
}

/// RM section 29.2.10: "TX and RX are connected inside the module", and "the RX
/// pin is not used". So it hears what it sends, unless RE is clear.
#[test]
fn in_half_duplex_mode_the_receiver_listens_to_the_pin_of_tx() {
    let mut w = on(TE | RE, 0, HDSEL);
    w.cross(Drive::PullUp);
    w.after(bits(1)).bench.set(reg::TDR, 0x31);
    w.after(bits(11));
    assert_eq!(w.isr(RXNE | ERRORS), RXNE);
    assert_eq!(w.bench.read(reg::RDR), 0x31);
    w.receives(0x42);
    assert_eq!(w.bench.read(reg::RDR), 0x42);
    w.bench.mcu.drive(w.sender, Drive::PullUp);
    w.bench.set(reg::CR1, UE | TE).set(reg::TDR, 0x31);
    w.after(bits(11));
    assert_eq!(w.isr(RXNE | TC), TC);
}

/// A half-duplex line needs a pull-up, as nothing drives it between frames.
#[test]
fn a_half_duplex_line_without_a_pull_up_is_a_finding() {
    let mut w = wired(Clock::Pclk);
    w.cross(Drive::HighZ);
    w.bench.set(reg::BRR, BRR_4).set(reg::CR3, HDSEL).set(reg::CR1, UE | RE);
    w.after(bits(30));
    w.bench.mcu.drive(w.sender, Drive::Low);
    let end = w.now() + bits(1);
    let text = w.bench.mcu.advance_to(end).unwrap_err().to_string();
    assert!(text.contains("a USART receiver"), "{text}");
}

/// RM sections 29.2.3 and 29.2.4.3: a break goes out "after the current
/// transmission", as ten bits of low with eight data bits, whatever STOP is,
/// and two of high, which end with SBKF clear. Data that waits follows (RM0444
/// rev 6 section 34.4.5).
#[test]
fn a_break_goes_out_after_the_current_frame() {
    for (cr2, data_end) in [(0, 10), (0b10 << 12, 11)] {
        let mut w = on(TE, cr2, 0);
        w.bench.set(reg::TDR, 0x31).set(reg::TDR, 0x42).set(reg::RQR, SBKRQ);
        let start = w.now();
        assert_eq!(w.isr(SBKF), SBKF);
        w.after(bits(data_end) + bits(12) - Time::from_ns(200));
        assert_eq!(w.isr(SBKF), SBKF);
        w.after(Time::from_ns(400));
        assert_eq!(w.isr(SBKF | TC), 0);
        w.after(bits(12));
        assert_eq!(w.isr(TC), TC);
        assert_eq!(w.levels(w.tx, start, 10), frame(0x31, false));
        let breaks = [vec![Level::Low; 10], vec![Level::High; 2], frame(0x42, false)].concat();
        assert_eq!(w.levels(w.tx, start + bits(data_end), 22), breaks);
    }
}

/// RM section 29.2.3: "in 9-bit mode, the break is 11 bits of 0". TC follows
/// the last data frame, not the break (section 29.4.6).
#[test]
fn a_break_is_as_long_as_the_words() {
    for (cr1, length) in [(1 << 12, 11), (1 << 28, 9)] {
        let mut w = on(TE, 0, 0);
        w.bench.set(reg::CR1, 0).set(reg::CR1, UE | TE | cr1);
        w.after(bits(30)).bench.set(reg::ICR, TC).set(reg::RQR, SBKRQ);
        let start = w.now();
        w.after(bits(20));
        assert_eq!(w.isr(TC | SBKF), 0);
        let changes = w.changes(start);
        assert_eq!(changes.len(), 2);
        assert_eq!(changes[1] - changes[0], bits(length));
    }
}

/// RM section 29.2.5.3: a break is received as a framing error.
#[test]
fn a_received_break_is_a_framing_error() {
    let mut w = on(TE | RE, 0, HDSEL);
    w.cross(Drive::PullUp);
    w.after(bits(1)).bench.set(reg::RQR, SBKRQ);
    w.after(bits(14));
    assert_eq!(w.isr(RXNE | ERRORS), RXNE | FE);
    assert_eq!(w.bench.read(reg::RDR), 0);
}

/// No document says what a request does that has nothing to work on, or whether
/// a break waits for CTS.
#[test]
fn requests_without_their_mode_are_refused() {
    for (cr1, cr3, request, fault) in [
        (RE, 0, SBKRQ, "transmitter off"),
        (TE, CTSE, SBKRQ, "CTSE"),
        (RE, 0, MMRQ, "MME clear"),
        (TE | MME, 0, MMRQ, "receiver off"),
    ] {
        let text = on(cr1, 0, cr3).bench.refused(reg::RQR, request);
        assert!(text.contains(fault), "{text}");
    }
    let mut w = on(RE | MME | WAKE, 0, 0);
    w.receives(0x01);
    assert!(w.bench.refused(reg::RQR, MMRQ).contains("RXNE"));
}

/// RM section 29.2.8.1 and figure 29-4: MMRQ mutes the receiver until an idle
/// frame, which does not set IDLE.
#[test]
fn an_idle_frame_ends_mute_mode() {
    let mut w = on(RE | MME, 0, 0);
    w.receives(0x01);
    assert_eq!(w.bench.read(reg::RDR), 0x01);
    // The third frame follows the second at once.
    let start = w.now();
    w.send(0x02, 8, start, BIT);
    w.send(0x03, 8, start + bits(10), BIT);
    w.after(bits(5)).bench.set(reg::ICR, IDLE).set(reg::RQR, MMRQ);
    assert_eq!(w.isr(RWU | BUSY), RWU);
    w.after(bits(23));
    assert_eq!(w.isr(RWU | RXNE | IDLE), RWU, "the idle frame is not over");
    w.after(bits(2));
    assert_eq!(w.isr(RWU | RXNE | IDLE), 0);
    w.receives(0x04);
    assert_eq!(w.isr(RXNE | ERRORS), RXNE);
    assert_eq!(w.bench.read(reg::RDR), 0x04);
}

/// RM section 29.2.8.1, note: "if MMRQ is set when the IDLE character has
/// already elapsed, mute mode is not entered". On a line that is idle as the
/// receiver is enabled, that is after a frame's time, "not only after a
/// character frame".
#[test]
fn an_idle_line_keeps_the_receiver_out_of_mute_mode() {
    let mut w = wired(Clock::Pclk);
    w.bench.set(reg::BRR, BRR_4).set(reg::CR1, UE | RE | MME);
    w.after(bits(5)).bench.set(reg::RQR, MMRQ);
    assert_eq!(w.isr(RWU | IDLE), RWU);
    w.after(bits(6));
    assert_eq!(w.isr(RWU | IDLE), 0);
    w.bench.set(reg::RQR, MMRQ);
    assert_eq!(w.isr(RWU), 0);
}

/// The same note: IDLE is set a frame after the receiver is enabled on an idle
/// line, and once.
#[test]
fn an_idle_line_sets_idle_after_the_receiver_is_enabled() {
    let mut w = wired(Clock::Pclk);
    w.bench.set(reg::BRR, BRR_4).set(reg::CR1, UE | RE);
    w.after(bits(9));
    assert_eq!(w.isr(IDLE), 0);
    w.after(bits(2));
    assert_eq!(w.isr(IDLE), IDLE);
    w.bench.set(reg::ICR, IDLE);
    w.after(bits(30));
    assert_eq!(w.isr(IDLE), 0);
}

/// RM section 29.2.8.2 and figure 29-5: a word with its MSB set is an address,
/// and another one than ADD mutes the receiver, without RXNE. ADD's sets it.
#[test]
fn an_address_starts_and_ends_mute_mode() {
    for (addm7, own, other) in [(0, 0xF1, 0x82), (ADDM7, 0x91, 0x81)] {
        let mut w = on(RE | MME | WAKE, 0x11 << 24 | addm7, 0);
        w.bench.set(reg::RQR, MMRQ);
        assert_eq!(w.isr(RWU), RWU);
        for data in [other, 0x01] {
            w.receives(data);
            assert_eq!(w.isr(RWU | RXNE | ORE | CMF), RWU, "{data:#x}");
        }
        w.after(bits(30));
        assert_eq!(w.isr(RWU), RWU, "an idle line does not end it");
        w.receives(own);
        assert_eq!(w.isr(RWU | RXNE | CMF), RXNE | CMF);
        assert_eq!(w.bench.read(reg::RDR), u32::from(own));
        w.receives(0x02);
        assert_eq!(w.bench.read(reg::RDR), 0x02);
        w.receives(other);
        assert_eq!(w.isr(RWU | RXNE), RWU);
        w.bench.set(reg::CR1, UE | RE | WAKE);
        assert_eq!(w.isr(RWU), 0, "MME is clear");
    }
}

/// RM0444 rev 6 section 34.4.9, note: with words of 7 and 9 bits an address
/// with ADDM7 has 6 and 8 bits.
#[test]
fn an_address_fills_the_word_with_addm7() {
    for (cr1, bits_, own, other) in [(1 << 28, 7, 0x55, 0x45), (1 << 12, 9, 0x195, 0x115)] {
        let mut w = on(RE, 0, 0);
        w.bench.set(reg::CR1, 0).set(reg::CR2, 0x95 << 24 | ADDM7);
        w.bench.set(reg::CR1, UE | RE | MME | WAKE | cr1);
        for (data, flags) in [(other, RWU), (own, RXNE | CMF)] {
            let start = w.now();
            w.send(data, bits_, start, BIT);
            w.after(bits(12));
            assert_eq!(w.isr(RWU | RXNE | CMF), flags, "{data:#x}");
        }
    }
}

/// RM section 29.4.2, ADD: in normal reception a word that matches all of it
/// sets CMF, with CMIE an interrupt, and CMCF clears it.
#[test]
fn a_character_that_matches_sets_cmf() {
    let mut w = on(RE | CMIE, 0x0A << 24, 0);
    w.receives(0x8A);
    w.bench.read(reg::RDR);
    assert_eq!(w.isr(CMF), 0);
    assert!(!w.bench.requests(IRQ));
    w.receives(0x0A);
    assert_eq!(w.isr(CMF | RXNE), CMF | RXNE);
    assert!(w.bench.requests(IRQ));
    w.bench.set(reg::ICR, CMF);
    assert_eq!(w.isr(CMF), 0);
}

/// RM section 29.4.2: ADD "can be written only when RE=0 or UE=0". No document
/// says what a match compares of a parity bit or a ninth bit.
#[test]
fn addresses_have_their_limits() {
    let text = on(RE, 0, 0).bench.refused(reg::CR2, 1 << 24);
    assert!(text.contains("ADD while UE and RE"), "{text}");
    assert_eq!(on(TE, 0, 0).bench.set(reg::CR2, 1 << 24).read(reg::CR2), 1 << 24);
    for (cr1, fault) in
        [(PCE | CMIE, "CMIE"), (1 << 12 | CMIE, "CMIE"), (PCE | MME | WAKE, "MME and WAKE")]
    {
        let mut w = wired(Clock::Pclk);
        w.bench.set(reg::BRR, BRR_4);
        let text = w.bench.refused(reg::CR1, UE | RE | cr1);
        assert!(text.contains(fault), "{text}");
    }
    assert!(on(RE, 0, 0).bench.refused(reg::CR1, UE | RE | WAKE).contains("WAKE"));
}

/// RM section 29.2.13.2: in Stop mode only an address can end mute mode, as
/// idle frames are not detected, and RXNE keeps the LPUART out of it. No
/// document says where an address has its MSB with a parity bit.
#[test]
fn stop_mode_in_mute_mode_needs_addresses() {
    for (cr1, cr3, fault) in [
        (MME, WUS_ADDRESS, Some("in mute mode, but by addresses")),
        (MME | WAKE, WUS_START, Some("in mute mode, but by addresses")),
        (MME | WAKE, WUS_ADDRESS, None),
        (PCE, WUS_ADDRESS | WUFIE, Some("with PCE set")),
        (PCE, WUS_RXNE | WUFIE, None),
    ] {
        let mut w = wired(Clock::Lsi);
        w.bench.set(reg::BRR, BRR_9600).set(reg::CR3, cr3).set(reg::CR1, UE | UESM | RE | cr1);
        if cr1 & MME != 0 {
            w.bench.set(reg::RQR, MMRQ);
        }
        w.firmware_load();
        w.bench.mcu.write(0x2000_0000, Size::Word, 1).unwrap();
        let end = w.now() + Time::from_us(100);
        let result = w.bench.mcu.advance_to(end).map_err(|err| err.to_string());
        match fault {
            Some(fault) => assert!(result.unwrap_err().contains(fault)),
            None => assert_eq!(result, Ok(Stop::Deadline)),
        }
    }
}

/// A cycle of PCLK.
const CYCLE: Time = Time::from_ns(125);

fn cycles(count: u64) -> Time {
    Time::from_ps(CYCLE.as_ps() * count)
}

/// RM section 29.2.12.3: DE is active 1 + DEAT × P cycles before the start bit
/// and 1 + DEDT × P after the last stop bit, or 1 + DEAT and 1 + DEDT with P,
/// LPUART_BRR's bits 20 to 11, at 0. DEP has it active low.
#[test]
fn de_surrounds_what_is_sent() {
    for (brr, dep, before, after) in [(0x400, 0, 4, 6), (0x1000, DEP, 7, 11)] {
        let mut w = wired(Clock::Pclk);
        w.bench.set(reg::BRR, brr).set(reg::CR3, DEM | dep);
        assert_eq!(w.bench.mcu.nets().level(w.rts), Level::Floating);
        w.bench.set(reg::CR1, UE | TE | 3 << 21 | 5 << 16);
        let at_rest = if dep == 0 { Level::Low } else { Level::High };
        w.after(bits(100));
        w.bench.set(reg::TDR, 0x55);
        let start = w.now();
        w.after(cycles(before)).bench.set(reg::TDR, 0x55);
        let bit = cycles(u64::from(brr) / 0x100);
        w.after(Time::from_ps(bit.as_ps() * 25));
        let sent = w.changes(start);
        assert_eq!(sent.len(), 20);
        assert_eq!(sent[0], start + cycles(before));
        // The last change is the rise of the stop bit.
        let end = sent[19] + bit;
        let de = w.bench.mcu.nets().history(w.rts).iter().filter(|&&(time, _)| time >= start);
        let active = if dep == 0 { Level::High } else { Level::Low };
        let expected = [(start, active), (end + cycles(after), at_rest)];
        assert_eq!(de.copied().collect::<Vec<_>>(), expected, "{brr:#x}");
        assert_eq!(w.isr(TC), TC);
    }
}

/// RM section 29.4.1, DEDT: data written during it "is sent only once both DEDT
/// and DEAT are over".
#[test]
fn data_written_during_dedt_waits_for_dedt_and_deat() {
    let mut w = wired(Clock::Pclk);
    w.bench.set(reg::BRR, BRR_4).set(reg::CR3, DEM).set(reg::CR1, UE | TE | 3 << 21 | 31 << 16);
    w.after(bits(30)).bench.set(reg::TDR, 0x55);
    let end = w.now() + cycles(4) + bits(10);
    w.after(cycles(4) + bits(10) + cycles(2));
    assert_eq!(w.isr(TC), TC);
    w.bench.set(reg::TDR, 0x55);
    w.after(bits(30));
    assert_eq!(w.changes(end)[0], end + cycles(32 + 4));
}

/// DE goes with a break as with data. No document says what it does with the
/// flow control.
#[test]
fn de_goes_with_a_break_and_without_flow_control() {
    let mut w = on(TE, 0, DEM);
    assert_eq!(w.bench.mcu.nets().level(w.rts), Level::Low);
    w.bench.set(reg::RQR, SBKRQ);
    w.after(bits(5));
    assert_eq!(w.bench.mcu.nets().level(w.rts), Level::High);
    w.after(bits(10));
    assert_eq!(w.bench.mcu.nets().level(w.rts), Level::Low);
    for flow in [CTSE, RTSE] {
        let mut w = wired(Clock::Pclk);
        w.bench.set(reg::BRR, BRR_4).set(reg::CR3, DEM | flow);
        assert!(w.bench.refused(reg::CR1, UE | TE).contains("DEM"));
    }
}

/// RM section 29.4.3, OVRDIS: "RXNE=1, ORE=0, and the new data overwrites the
/// contents of LPUART_RDR".
#[test]
fn ovrdis_keeps_the_last_word() {
    for (cr3, flags, word) in [(0, RXNE | ORE, 0x31), (OVRDIS, RXNE, 0x42)] {
        let mut w = on(RE, 0, cr3);
        w.receives(0x31).receives(0x42);
        assert_eq!(w.isr(RXNE | ERRORS), flags);
        assert_eq!(w.bench.read(reg::RDR), word);
        assert_eq!(w.isr(RXNE), 0);
    }
}

/// RM section 29.4.3, DDRE: with it "both RXNE and the error flag are set", and
/// "the DMA request is masked until the error flag is cleared". Without, RXNE
/// stays clear.
#[test]
fn ddre_masks_the_dma_after_an_error() {
    for (ddre, flags) in [(0, PE), (DDRE, PE | RXNE)] {
        let mut w = wired(Clock::Pclk);
        w.bench.or(0x4002_1038, 1).or(0x4002_1040, 1); // DMA, and SYSCFG
        for (address, value) in [
            (0x4001_0008, 0x3F << 16 | 0x3F << 8 | 13), // SYSCFG_CFGR3: channel 1
            (0x4002_000C, 2),                           // DMA channel 1: LPUART_RDR
            (0x4002_0010, LPUART1 + reg::RDR),
            (0x4002_0014, 0x2000_0104),
            (0x4002_0008, 1),
        ] {
            w.bench.mcu.write(address, Size::Word, value).unwrap();
        }
        w.bench.set(reg::BRR, BRR_4).set(reg::CR3, DMAR | ddre).set(reg::CR1, UE | RE | PCE);
        w.after(bits(30)).receives(0x01);
        assert_eq!(w.isr(RXNE | ERRORS), flags);
        assert_eq!(w.bench.mcu.read(0x4002_000C, Size::Word), Ok(2), "nothing was read");
        w.bench.set(reg::ICR, PE);
        w.after(bits(1));
        assert_eq!(w.isr(RXNE | ERRORS), 0);
        let left = if ddre == 0 { 2 } else { 1 };
        assert_eq!(w.bench.mcu.read(0x4002_000C, Size::Word), Ok(left));
    }
}

/// An LPUART on the LSI in Stop mode, at 9600 baud, with UESM, WUFIE and
/// `cr3`, `cr1` and ADD at 0x11.
fn asleep(cr1: u32, cr3: u32) -> Wired {
    let mut w = wired(Clock::Lsi);
    w.bench.set(reg::BRR, BRR_9600).set(reg::CR2, 0x11 << 24 | ADDM7).set(reg::CR3, WUFIE | cr3);
    w.bench.set(reg::CR1, UE | UESM | RE | cr1);
    if cr1 & MME != 0 {
        w.bench.set(reg::RQR, MMRQ);
    }
    w.stop();
    w
}

/// RM section 29.2.13.3, note: with the start bit as its event, the LPUART
/// wakes the chip "at the end of the start bit". The frame goes on.
#[test]
fn a_start_bit_wakes_the_chip() {
    let mut w = asleep(0, WUS_START);
    let start = w.now() + Time::from_ms(1);
    w.send(0xA6, 8, start, BAUD_9600);
    w.after(Time::from_us(1_095));
    assert!(!w.is_awake());
    w.after(Time::from_us(100));
    assert!(w.is_awake());
    assert_eq!(w.isr(WUF | RXNE), WUF);
    w.after(Time::from_ms(1));
    assert_eq!(w.isr(WUF | RXNE | ERRORS), WUF | RXNE);
    assert_eq!(w.bench.read(reg::RDR), 0xA6);
    w.bench.set(reg::ICR, WUF);
    assert_eq!(w.isr(WUF), 0);
}

/// RM figures 29-11 and 29-12: the address in ADD wakes the chip, and another
/// does not. So it is in mute mode (section 29.2.13.2).
#[test]
fn only_its_address_wakes_the_chip() {
    for cr1 in [0, MME | WAKE] {
        let mut w = asleep(cr1, WUS_ADDRESS);
        for (data, wakes) in [(0x92, false), (0x11, false), (0x91, true)] {
            let start = w.now() + Time::from_ms(1);
            w.send(data, 8, start, BAUD_9600);
            w.after(Time::from_us(2_200));
            assert_eq!(w.is_awake(), wakes, "{data:#x}");
        }
        assert_eq!(w.isr(WUF | RXNE | RWU), WUF | RXNE);
        if cr1 != 0 {
            assert_eq!(w.isr(ERRORS), 0, "mute mode took the first two");
            assert_eq!(w.bench.read(reg::RDR), 0x91);
        }
    }
}

/// RM sections 29.2.13.1 and 29.4.6: WUF is set by RXNE with WUS at 3, in run
/// mode too, and requests the interrupt with WUFIE. It is cleared with UESM.
#[test]
fn wuf_is_set_outside_stop_mode_too() {
    let mut w = asleep(0, WUS_RXNE);
    let start = w.now() + Time::from_ms(1);
    w.send(0xA6, 8, start, BAUD_9600);
    w.after(Time::from_us(2_200));
    assert!(w.is_awake());

    let mut w = on(RE | UESM, 0, WUS_RXNE);
    w.receives(0x01);
    assert_eq!(w.isr(WUF), WUF);
    assert!(!w.bench.requests(IRQ));
    w.bench.set(reg::CR3, WUS_RXNE | WUFIE);
    w.after(bits(1));
    assert!(w.bench.requests(IRQ));
    w.bench.set(reg::CR1, UE | RE);
    assert_eq!(w.isr(WUF), 0);
    w.receives(0x01);
    assert_eq!(w.isr(WUF), 0, "without UESM nothing sets it");
}

/// RM table 12-6: with WUFIE as with RXNEIE, the chip wakes only through a line
/// of EXTI that is not masked.
#[test]
fn a_masked_line_of_exti_is_a_fault_with_wufie_too() {
    let mut w = wired(Clock::Lsi);
    w.bench.set(reg::BRR, BRR_9600).set(reg::CR3, WUFIE | WUS_START);
    w.bench.set(reg::CR1, UE | UESM | RE);
    w.bench.mcu.write(EXTI_IMR, Size::Word, 0).unwrap();
    w.bench.mcu.write(EXTI_EMR, Size::Word, 0).unwrap();
    w.firmware_load();
    w.bench.mcu.write(0x2000_0000, Size::Word, 1).unwrap();
    let end = w.now() + Time::from_us(100);
    let text = w.bench.mcu.advance_to(end).unwrap_err().to_string();
    assert!(text.contains("line of EXTI masked"), "{text}");
}
