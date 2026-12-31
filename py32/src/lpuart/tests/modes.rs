//! Tests of the modes that only Puya's LPUART has in the model.

use microsim_stm32::usart::puya::{DATAINV, HDSEL, MSBFIRST, RXINV, SWAP, TXINV};
use microsim_stm32::usart::{FE, ORE, TC};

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
    assert!(on(RE, 0, 0).bench.refused(reg::CR3, HDSEL).contains("UE is set"));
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
