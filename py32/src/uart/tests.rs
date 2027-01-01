//! Tests of the UART against the PY32F032 Reference Manual (Chinese) V0.3
//! ("RM") chapter 28, on a whole PY32F032 whose core sleeps while the test
//! reads and writes registers at chosen cycles.
//!
//! UART_BRR is 1, the smallest divisor: 16 cycles a bit. A frame that is on RX
//! from cycle 1000 is first seen low at 1001, and bit n is sampled at 1009 + n
//! × 16.

use microsim_core::FindingKind;

use super::*;
use crate::py32f032::{Config, device};
use crate::testing::Bench;

mod l090;

const UART1: u32 = 0x4000_4800;
/// RM section 12.1.3.
const IRQ: u32 = 28;
const APBENR1: u32 = 0x4002_103C;
const APBRSTR1: u32 = 0x4002_102C;
const UART1EN: u32 = 1 << 18;
const BIT: u64 = 16;
/// UART_SR with nothing to do.
const IDLE: u32 = TXE | TDRE;

/// The UART on PA9 (TX) and PA10 (RX), which a sender outside holds high.
struct Wired {
    bench: Bench,
    pads: [NetId; 2],
    sender: DriverId,
}

/// PY32F032 Datasheet V0.11 table 3-3: AF4 of PA9 and PA10.
fn wired() -> Wired {
    let mut bench = Bench::with(Config::new(device()), UART1)
        .enable(0x4002_1034, 1) // RCC_IOPENR: GPIOA
        .enable(APBENR1, UART1EN);
    bench.mcu.write(0x5000_0024, Size::Word, 0x440).unwrap(); // GPIOA_AFRH
    bench.mcu.write(0x5000_0000, Size::Word, 0xEBEB_FFFF).unwrap(); // GPIOA_MODER
    let pads = ["PA9", "PA10"].map(|pad| bench.mcu.pad(pad).unwrap());
    let sender = sender(&mut bench, pads[1]);
    Wired { bench, pads, sender }
}

fn sender(bench: &mut Bench, net: NetId) -> DriverId {
    let outside = bench.mcu.sim.component_add("bench", None);
    bench.mcu.sim.rails_set(outside, bench.mcu.rails);
    let sender = bench.mcu.nets_mut().driver_add(net, outside, INTERNAL);
    bench.mcu.drive(sender, Drive::High);
    sender
}

/// The UART set up at cycle 100, with UART_BRR at 1.
fn enabled(cr1: u32, cr3: u32) -> Wired {
    let mut w = wired();
    w.bench.at(100).set(reg::CR1, cr1).set(reg::CR3, cr3).set(reg::BRR, 1);
    w.bench.at(200);
    w
}

impl Wired {
    /// The sender drives RX with each of `levels` for a bit, from cycle
    /// `start`.
    fn send(&mut self, start: u64, levels: impl IntoIterator<Item = bool>) {
        for (cycle, high) in (start..).step_by(BIT as usize).zip(levels) {
            let time = self.bench.mcu.time_of_cycle(cycle);
            let drive = if high { Drive::High } else { Drive::Low };
            self.bench.mcu.driver_schedule(self.sender, drive, time);
        }
    }

    /// The changes on TX's pad from cycle `from`, in cycles.
    fn changes(&self, from: u64) -> Vec<(u64, bool)> {
        let clock = self.bench.mcu.chip.clock();
        let history = self.bench.mcu.nets().history(self.pads[0]).iter();
        history
            .map(|&(time, level)| (clock.edge_at_or_after(time), level == Level::High))
            .filter(|&(cycle, _)| cycle >= from)
            .collect()
    }

    /// The level of TX in the middle of each of `count` bits from `start`.
    fn sent(&mut self, start: u64, count: u64) -> String {
        let end = self.bench.mcu.cycles().max(start + count * BIT);
        self.bench.at(end);
        let clock = self.bench.mcu.chip.clock();
        let nets = self.bench.mcu.nets();
        let level =
            |bit| nets.level_before(self.pads[0], clock.time_of_edge(start + bit * BIT + BIT / 2));
        (0..count).map(|bit| if level(bit) == Level::High { '1' } else { '0' }).collect()
    }

    fn sr(&mut self) -> u32 {
        self.bench.read(reg::SR)
    }
}

/// The levels that a string of 0s and 1s stands for.
fn levels(bits: &str) -> impl Iterator<Item = bool> {
    bits.chars().filter(|bit| *bit != ' ').map(|bit| bit == '1')
}

/// RM section 28.6.
#[test]
fn the_registers_have_their_reset_values() {
    let mut w = wired();
    for register in REGISTERS {
        assert_eq!(Some(w.bench.read(register.offset)), register.reset, "{}", register.name);
    }
}

/// RM section 28.6: what no feature has is refused.
#[test]
fn reserved_bits_are_refused() {
    let mut w = wired();
    for (register, bits) in
        [(reg::CR1, 1 << 7), (reg::CR1, 1 << 10), (reg::CR2, 1 << 5), (reg::CR3, 1 << 7)]
    {
        assert!(w.bench.refused(register, bits).contains("reserved"), "{register:#x} {bits:#x}");
    }
    assert!(w.bench.refused(reg::CR3, DMA_SOFT_ACK).contains("DMA_SOFT_ACK"));
}

// ---- the transmitter ----

/// RM section 28.4.1: a start bit, the data from its lowest bit on, and a stop
/// bit, each 16 cycles of the baud clock.
#[test]
fn a_frame_has_a_start_bit_the_data_and_a_stop_bit() {
    let mut w = enabled(3, 0);
    w.bench.set(reg::DR, 0xA6);
    assert_eq!(
        w.changes(0).iter().filter(|change| !change.1).count(),
        1,
        "TX is high until the start bit"
    );
    assert_eq!(w.sent(200, 10), "0011001011");
    let changes = w.changes(200);
    assert_eq!(changes[..3], [(200, false), (232, true), (264, false)]);
}

/// RM section 28.6.4: M selects 5 to 8 bits.
#[test]
fn m_selects_the_number_of_data_bits() {
    for (m, expected) in
        [(0, "0 01101 11"), (1, "0 011010 1"), (2, "0 0110101 1"), (3, "0 01101011 1")]
    {
        let mut w = enabled(m, 0);
        w.bench.set(reg::DR, 0xD6);
        let expected = expected.replace(' ', "");
        assert_eq!(w.sent(200, expected.len() as u64), expected, "M = {m}");
    }
}

/// RM sections 28.4.1 and 28.6.4: PS makes the number of ones even, and clear
/// it is odd. With SP the bit is 0 with PS, and 1 without.
#[test]
fn a_parity_bit_follows_the_data() {
    for (data, bits, parity) in [
        (0x07, PCE, '0'),
        (0x03, PCE, '1'),
        (0x07, PCE | PS, '1'),
        (0x03, PCE | PS, '0'),
        (0x07, PCE | SP, '1'),
        (0x03, PCE | SP, '1'),
        (0x07, PCE | SP | PS, '0'),
        (0x03, PCE | SP | PS, '0'),
    ] {
        let mut w = enabled(3 | bits, 0);
        w.bench.set(reg::DR, data);
        let sent = w.sent(200, 11);
        assert_eq!(sent.chars().nth(9), Some(parity), "{data:#x} with {bits:#x}");
        assert_eq!(sent.chars().last(), Some('1'));
    }
}

/// RM section 28.6.4: STOP gives two stop bits, or one and a half with five
/// data bits.
#[test]
fn stop_selects_1_or_1_5_or_2_stop_bits() {
    for (cr1, halves) in [(3, 20), (3 | STOP, 22), (0, 14), (STOP, 15), (1 | STOP, 18)] {
        let mut w = enabled(cr1, 0);
        w.bench.set(reg::DR, 0xFF).set(reg::DR, 0xFF);
        let end = 200 + halves * BIT / 2;
        w.bench.at(end + 1);
        assert_eq!(w.changes(201)[1], (end, false), "UART_CR1 = {cr1:#x}");
    }
}

/// RM section 28.6.3: TDRE is clear while data waits, and TXE until all is
/// sent. The second frame follows the first.
#[test]
fn tdre_and_txe_tell_what_is_left_to_send() {
    let mut w = enabled(3, 0);
    w.bench.set(reg::DR, 0x55);
    assert_eq!(w.sr(), TDRE | BUSY);
    w.bench.at(210).set(reg::DR, 0x0F);
    assert_eq!(w.sr(), BUSY);
    w.bench.at(359);
    assert_eq!(w.sr(), BUSY);
    w.bench.at(360);
    assert_eq!(w.sr(), TDRE | BUSY);
    assert_eq!(w.sent(360, 10), "0111100001");
    w.bench.at(520);
    assert_eq!(w.sr(), IDLE);
}

/// RM section 28.6.1: "Any additional writes to the TDR before TDRE is set
/// again cause the TDR data to be overwritten."
#[test]
fn data_written_with_tdre_clear_replaces_what_waits() {
    let mut w = enabled(3, 0);
    w.bench.set(reg::DR, 0x55).set(reg::DR, 0x11).set(reg::DR, 0x0F);
    assert_eq!(w.sent(360, 10), "0111100001");
    w.bench.at(530);
    assert_eq!(w.sr(), IDLE);
}

/// RM section 28.6.4: SBK forces TX low until it is cleared.
#[test]
fn sbk_holds_tx_low() {
    let mut w = enabled(3, 0);
    w.bench.set(reg::CR1, 3 | SBK).at(500).set(reg::CR1, 3).at(501);
    assert_eq!(w.changes(200), [(200, false), (500, true)]);
}

/// RM sections 28.4.3 and 28.6.9: a bit is 16 × (BRR + BRRF / 16) cycles.
#[test]
fn a_bit_lasts_16_times_the_divisor_with_its_fraction() {
    for (brr, brrf, bit) in [(1, 0, 16), (1, 5, 21), (2, 15, 47), (26, 1, 417)] {
        let mut w = wired();
        w.bench.at(100).set(reg::CR1, 3).set(reg::BRR, brr).set(reg::BRRF, brrf);
        w.bench.at(200).set(reg::DR, 0x55).at(200 + 10 * bit);
        let expected: Vec<_> = (0..10).map(|index| (200 + index * bit, index % 2 == 1)).collect();
        assert_eq!(w.changes(200), expected, "{brr} and {brrf}");
        assert_eq!(w.sr(), IDLE);
    }
}

/// RM section 28.4.3: the clock is PCLK, not HCLK.
#[test]
fn the_baud_rate_follows_pclk() {
    let mut w = wired();
    w.bench.or(0x4002_1008, 0b100 << 12); // RCC_CFGR: PCLK is HCLK / 2
    w.bench.at(100).set(reg::CR1, 3).set(reg::BRR, 1);
    w.bench.at(200).set(reg::DR, 0x55).at(300);
    assert_eq!(w.changes(200)[..3], [(200, false), (232, true), (264, false)]);
}

/// RM section 28.6.2: with a divisor of 0 there is no communication, and "at
/// least 8 clock cycles" have to pass after setting it.
#[test]
fn uart_brr_starts_the_uart_and_takes_8_cycles() {
    let mut w = wired();
    w.bench.at(100).set(reg::CR1, 3).set(reg::DR, 0x55).at(1000);
    assert_eq!(w.changes(100), []);
    assert_eq!(w.sr(), 0);
    let mut w = wired();
    w.bench.at(100).set(reg::BRR, 1).at(107);
    assert!(w.bench.refused(reg::DR, 0x55).contains("8 cycles"));
    w.bench.at(108).set(reg::DR, 0x55);
}

/// RM section 28.6.4: SWAP exchanges the pins.
#[test]
fn swap_exchanges_tx_and_rx() {
    let mut w = wired();
    w.bench.mcu.drive(w.sender, Drive::HighZ);
    w.bench.at(100).set(reg::CR1, 3 | SWAP).set(reg::BRR, 1);
    w.sender = sender(&mut w.bench, w.pads[0]);
    w.pads.reverse();
    w.bench.at(200).set(reg::DR, 0xA6);
    w.send(200, levels("0 01010101 1"));
    assert_eq!(w.sent(200, 10), "0011001011");
    assert_eq!(w.bench.read(reg::DR), 0xAA);
}

/// RM sections 28.4.2 and 28.6.4: MSBFIRST turns all data bits round, and the
/// parity bit stays after them.
#[test]
fn msbfirst_sends_and_receives_the_highest_bit_first() {
    let mut w = enabled(3 | MSBFIRST | PCE, 0);
    w.bench.set(reg::DR, 0xD6);
    w.send(200, levels("0 11010110 0 1"));
    assert_eq!(w.sent(200, 11), "01101011001");
    assert_eq!(w.bench.read(reg::DR), 0xD6);
    assert_eq!(w.sr() & PE, 0);
    let mut w = enabled(1 | MSBFIRST, 0);
    w.bench.set(reg::DR, 0x0B);
    assert_eq!(w.sent(200, 8), "00010111");
}

// ---- the receiver ----

/// RM section 28.4.1: bits are sampled in the middle, the first stop bit too.
#[test]
fn a_frame_reaches_uart_dr_in_the_middle_of_its_stop_bit() {
    let mut w = enabled(3, 0);
    w.send(1000, levels("0 01100101 1"));
    w.bench.at(1009);
    assert_eq!(w.sr(), IDLE | BUSY);
    w.bench.at(1152);
    assert_eq!(w.sr(), IDLE | BUSY);
    w.bench.at(1153);
    assert_eq!(w.sr(), IDLE | BUSY | RXNE);
    assert_eq!(w.bench.read(reg::DR), 0xA6);
    assert_eq!(w.sr(), IDLE);
}

/// RM section 28.6.3: BUSY may be clear until the middle of the start bit.
#[test]
fn busy_is_clear_until_the_middle_of_the_start_bit() {
    let mut w = enabled(3, 0);
    w.send(1000, levels("0 01100101 1"));
    w.bench.at(1008);
    assert_eq!(w.sr(), IDLE);
}

/// RM section 28.4.1: a start bit is one only if the line is low half a bit
/// later too.
#[test]
fn a_short_low_pulse_is_no_start_bit() {
    let mut w = enabled(3, 0);
    for (cycle, drive) in [(1000, Drive::Low), (1007, Drive::High)] {
        let time = w.bench.mcu.time_of_cycle(cycle);
        w.bench.mcu.driver_schedule(w.sender, drive, time);
    }
    w.send(1040, levels("0 01100101 1"));
    w.bench.at(1040 + 153);
    assert_eq!(w.bench.read(reg::DR), 0xA6);
}

/// RM section 28.6.4: a receiver takes each format, and only checks the first
/// stop bit.
#[test]
fn the_receiver_takes_each_format() {
    for (cr1, bits, expected, flags) in [
        (0, "0 01101 1", 0x16, 0),
        (STOP, "0 01101 1", 0x16, 0),
        (1, "0 011010 1", 0x16, 0),
        (2, "0 0110101 1", 0x56, 0),
        (3 | STOP, "0 01101011 1", 0xD6, 0),
        (3 | PCE, "0 01101011 0 1", 0xD6, 0),
        (3 | PCE, "0 01101011 1 1", 0xD6, PE),
        (3 | PCE | PS, "0 01101011 1 1", 0xD6, 0),
        (3 | PCE | PS, "0 01101011 0 1", 0xD6, PE),
        (3 | PCE | SP, "0 01101011 1 1", 0xD6, 0),
        (3 | PCE | SP | PS, "0 01101011 1 1", 0xD6, PE),
    ] {
        let mut w = enabled(cr1, 0);
        w.send(1000, levels(bits));
        let count = levels(bits).count() as u64;
        w.bench.at(1000 + count * BIT);
        assert_eq!(w.sr() & !BUSY, IDLE | RXNE | flags, "{bits} with {cr1:#x}");
        assert_eq!(w.bench.read(reg::DR), expected, "{bits} with {cr1:#x}");
    }
}

/// RM section 28.6.3: FE for a stop bit that is low, which writing 1 clears.
#[test]
fn a_low_stop_bit_sets_fe() {
    let mut w = enabled(3, 0);
    w.send(1000, levels("0 01100101 0 1"));
    w.bench.at(1160);
    assert_eq!(w.sr(), IDLE | BUSY | RXNE | FE);
    assert_eq!(w.bench.read(reg::DR), 0xA6);
    w.bench.set(reg::SR, PE | ORE);
    assert_eq!(w.sr(), IDLE | FE);
    w.bench.set(reg::SR, FE);
    assert_eq!(w.sr(), IDLE);
}

/// RM section 28.6.3: a break sets BRI and FE, and PE with odd parity, as its
/// parity bit is 0. The receiver then waits for the line to rise.
#[test]
fn a_break_sets_bri_and_fe_once() {
    for (cr1, flags) in [(3, 0), (3 | PCE, PE), (3 | PCE | PS, 0)] {
        let mut w = enabled(cr1, 0);
        w.send(1000, (0..40).map(|_| false).chain([true]));
        w.bench.at(1200);
        assert_eq!(w.sr(), IDLE | BUSY | RXNE | BRI | FE | flags, "{cr1:#x}");
        assert_eq!(w.bench.read(reg::DR), 0);
        w.bench.set(reg::SR, BRI | FE | PE);
        w.bench.at(3000);
        assert_eq!(w.sr(), IDLE);
    }
}

/// RM sections 28.6.1 and 28.6.3: a frame overwrites data that was not read,
/// and sets ORE.
#[test]
fn unread_data_is_overwritten_and_sets_ore() {
    let mut w = enabled(3, 0);
    w.send(1000, levels("0 01100101 1 0 11110000 1"));
    w.bench.at(1160);
    assert_eq!(w.sr() & ORE, 0);
    w.bench.at(1320);
    assert_eq!(w.sr() & (ORE | RXNE), ORE | RXNE);
    assert_eq!(w.bench.read(reg::DR), 0x0F);
    w.bench.set(reg::SR, ORE);
    assert_eq!(w.sr(), IDLE);
}

/// A line without a level makes no data on hardware that could be relied on.
#[test]
fn a_floating_rx_is_a_finding() {
    let mut w = enabled(3, 0);
    w.send(1000, [false]);
    let time = w.bench.mcu.time_of_cycle(1030);
    w.bench.mcu.driver_schedule(w.sender, Drive::HighZ, time);
    let time = w.bench.mcu.time_of_cycle(1200);
    assert!(w.bench.mcu.advance_to(time).is_err() || !w.bench.mcu.sim.findings().is_empty());
}

// ---- nine bits ----

/// RM table 28-1: in mode 0 UART_DR's data has a ninth bit of 0, and SEND_ADDR
/// sends UART_TAR with one of 1, once.
#[test]
fn mode_0_makes_the_ninth_bit_itself() {
    let mut w = enabled(0, M_E);
    w.bench.set(reg::TAR, 0x55).set(reg::CR3, M_E | SEND_ADDR);
    assert_eq!(w.bench.read(reg::CR3), M_E, "the address is being sent");
    assert_eq!(w.sr(), TDRE | BUSY);
    w.bench.set(reg::DR, 0x1F0);
    assert_eq!(w.sent(200, 11), "01010101011");
    assert_eq!(w.sent(376, 11), "00000111101");
}

/// RM figure 28-6: the address goes ahead of data that waits.
#[test]
fn an_address_goes_ahead_of_data() {
    let mut w = enabled(0, M_E);
    w.bench.set(reg::TAR, 0x55).set(reg::DR, 0).set(reg::DR, 0xF0);
    w.bench.set(reg::CR3, M_E | SEND_ADDR);
    assert!(w.bench.refused(reg::CR3, M_E).contains("SEND_ADDR"));
    assert_eq!(w.sent(376, 11), "01010101011");
    assert_eq!(w.sent(552, 11), "00000111101");
}

/// RM table 28-1: in mode 1 all nine bits are UART_DR's, and SEND_ADDR has no
/// effect.
#[test]
fn mode_1_sends_the_nine_bits_of_uart_dr() {
    for (data, expected) in [(0x155, "01010101011"), (0x0F0, "00000111101")] {
        let mut w = enabled(0, M_E | TX_MODE | SEND_ADDR);
        w.bench.set(reg::DR, data);
        assert_eq!(w.sent(200, 11), expected);
        assert_eq!(w.sr(), IDLE);
    }
}

/// RM section 28.4.2.2: without ADDR_MATCH all words are received, and
/// ADDR_RCVD tells the addresses.
#[test]
fn addr_rcvd_tells_an_address_from_data() {
    let mut w = enabled(0, M_E);
    w.send(1000, levels("0 10101010 1 1 0 00001111 0 1"));
    w.bench.at(1176);
    assert_eq!(w.sr(), IDLE | BUSY | RXNE | ADDR_RCVD);
    assert_eq!(w.bench.read(reg::DR), 0x155);
    w.bench.set(reg::SR, ADDR_RCVD).at(1352);
    assert_eq!(w.sr(), IDLE | BUSY | RXNE);
    assert_eq!(w.bench.read(reg::DR), 0x0F0);
}

/// RM figure 28-7: with ADDR_MATCH only UART_RAR's address and what follows it
/// are received, until another address.
#[test]
fn addr_match_drops_what_is_for_others() {
    let mut w = enabled(0, M_E | ADDR_MATCH);
    w.bench.set(reg::RAR, 0x55);
    for (index, (bits, expected)) in [
        ("0 00001111 0 1", None),
        ("0 11111111 1 1", None),
        ("0 00001111 0 1", None),
        ("0 10101010 1 1", Some((0x155, ADDR_RCVD))),
        ("0 00001111 0 1", Some((0x0F0, 0))),
        ("0 11110000 0 1", Some((0x00F, 0))),
        ("0 11111111 1 1", None),
        ("0 00001111 0 1", None),
        // An address with an error is received, and does not match.
        ("0 11111111 1 0", Some((0x1FF, ADDR_RCVD | FE))),
        ("0 00001111 0 1", None),
        // As is a break.
        ("0 00000000 0 0", Some((0, BRI | FE))),
    ]
    .into_iter()
    .enumerate()
    {
        let start = 1000 + index as u64 * 200;
        w.send(start, levels(bits).chain([true]));
        w.bench.at(start + 190);
        let (data, flags) = expected.unwrap_or_default();
        let busy = if expected.is_some() { BUSY | RXNE } else { 0 };
        assert_eq!(w.sr(), IDLE | busy | flags, "frame {index}");
        if expected.is_some() {
            assert_eq!(w.bench.read(reg::DR), data, "frame {index}");
        }
        w.bench.set(reg::SR, CLEARABLE);
    }
}

// ---- BUSY, interrupts and DMA ----

/// RM sections 28.6.3 and 28.6.4: UART_CR1's format cannot be written while the
/// UART is busy. The attempt sets BUSY_ERR, whose interrupt is on after a
/// reset.
#[test]
fn writing_uart_cr1_while_busy_sets_busy_err() {
    let mut w = enabled(3, 0);
    w.bench.set(reg::DR, 0x55).set(reg::CR1, SBK | PCE);
    assert_eq!(w.bench.read(reg::CR1), 3 | SBK);
    assert_eq!(w.sr(), TDRE | BUSY | BUSY_ERR);
    w.bench.at(201);
    assert!(w.bench.requests(IRQ));
    w.bench.set(reg::SR, BUSY_ERR);
    assert!(!w.bench.requests(IRQ));
    w.bench.at(400).set(reg::CR1, 3 | PCE);
    assert_eq!(w.bench.read(reg::CR1), 3 | PCE);
    assert_eq!(w.sr(), IDLE);
}

/// RM figure 28-8 and table 28-3.
#[test]
fn each_flag_interrupts_with_its_enable() {
    let mut w = enabled(3 | PCE, 0);
    w.bench.set(reg::CR2, 0).at(210);
    for (flag, enable) in [(TDRE, TDREIE), (TXE, TXEIE)] {
        assert!(!w.bench.requests(IRQ));
        w.bench.set(reg::CR2, enable);
        assert!(w.bench.requests(IRQ), "{flag:#x}");
        w.bench.set(reg::CR2, 0);
    }
    for (frames, flag, enable) in [
        ("0 00000001 0 1", RXNE, RXNEIE),
        ("0 00000001 1 1", PE, LSIE),
        ("0 00000001 0 0 1", FE, LSIE),
        ("0 00000000 0 0 1", BRI, LSIE),
        ("0 00000001 0 1 0 00000001 0 1", ORE, LSIE),
    ] {
        let mut w = enabled(3 | PCE, 0);
        w.bench.set(reg::CR2, enable);
        w.send(1000, levels(frames));
        w.bench.at(1500);
        assert_ne!(w.sr() & flag, 0, "{flag:#x}");
        assert!(w.bench.requests(IRQ), "{flag:#x}");
        w.bench.read(reg::DR);
        w.bench.set(reg::SR, CLEARABLE);
        assert!(!w.bench.requests(IRQ), "{flag:#x}");
    }
    let mut w = enabled(0, M_E);
    w.bench.set(reg::CR2, LSIE);
    w.send(1000, levels("0 00000001 1 1"));
    w.bench.at(1300);
    assert!(w.bench.requests(IRQ), "ADDR_RCVD");
}

/// RM section 28.4.5, with the requests 11 and 12 of section 10.1.3.
#[test]
fn the_dma_reads_and_writes_uart_dr() {
    const DIR: u32 = 1 << 5;
    const MINC: u32 = 1 << 10;
    let mut w = wired();
    w.bench.or(0x4002_1038, 1).or(0x4002_1040, 1); // DMA, and SYSCFG
    for (address, value) in [
        (0x4001_0008, 0x3F << 16 | 12 << 8 | 11), // SYSCFG_CFGR3: channels 1 and 2
        (0x2000_0100, 0x0F55),
        (0x4002_000C, 2), // DMA channel 1: two bytes from UART_DR
        (0x4002_0010, UART1 + reg::DR),
        (0x4002_0014, 0x2000_0104),
        (0x4002_0008, MINC),
        (0x4002_0008, MINC | 1),
        (0x4002_0020, 2), // channel 2: two bytes to it
        (0x4002_0024, UART1 + reg::DR),
        (0x4002_0028, 0x2000_0100),
        (0x4002_001C, MINC | DIR),
        (0x4002_001C, MINC | DIR | 1),
    ] {
        w.bench.mcu.write(address, Size::Word, value).unwrap();
    }
    w.bench.at(100).set(reg::CR1, 3).set(reg::BRR, 1);
    w.bench.at(200).set(reg::CR3, DMAR | DMAT);
    w.send(300, levels("0 01100101 1 0 11110000 1"));
    w.bench.at(700);
    assert_eq!(w.bench.mcu.read(0x2000_0104, Size::Half), Ok(0x0FA6));
    let start = w.changes(200)[0].0;
    assert_eq!(w.sent(start, 20), "01010101010111100001");
    assert_eq!(w.sr(), IDLE);
}

// ---- what is refused, clocks and resets ----

/// No document says what these do to a frame.
#[test]
fn changes_during_a_frame_are_refused() {
    let mut w = enabled(3, 0);
    w.bench.set(reg::DR, 0x55);
    for (register, value) in [
        (reg::BRR, 2),
        (reg::BRRF, 1),
        (reg::CR1, 3 | MSBFIRST),
        (reg::CR1, 3 | SWAP),
        (reg::CR3, M_E),
    ] {
        assert!(w.bench.refused(register, value).contains("during a frame"), "{register:#x}");
    }
    let mut w = enabled(0, M_E | ADDR_MATCH);
    w.send(1000, levels("0 10101010 1 1"));
    w.bench.at(1050);
    // RM section 28.6.7.
    assert!(w.bench.refused(reg::RAR, 1).contains("UART_RAR"));
}

/// RM section 8.7.14: UART1EN in RCC_APBENR1.
#[test]
fn the_uart_needs_its_clock() {
    let mut w = enabled(3, 0);
    w.bench.mcu.write(APBENR1, Size::Word, 0).unwrap();
    assert!(w.bench.unreadable(reg::SR).contains("clock"));
    assert!(w.bench.refused(reg::DR, 0).contains("clock"));
}

/// A frame stands still without its clock, which is a finding.
#[test]
fn a_frame_goes_on_when_its_clock_is_back() {
    let mut w = enabled(3, 0);
    w.bench.mcu.sim.allow(FindingKind::ClockStopped);
    w.bench.set(reg::DR, 0x55).at(208);
    w.bench.mcu.write(APBENR1, Size::Word, 0).unwrap();
    assert_eq!(w.bench.mcu.sim.findings().len(), 1);
    w.bench.at(400);
    assert_eq!(w.changes(201), []);
    w.bench.mcu.write(APBENR1, Size::Word, UART1EN).unwrap();
    w.bench.at(800);
    assert_eq!(w.changes(201).len(), 9);
    assert_eq!(w.sr(), IDLE);
}

/// RM section 8.7.9: UART1RST in RCC_APBRSTR1.
#[test]
fn rcc_resets_the_uart() {
    let mut w = enabled(3 | SBK, 0);
    w.bench.mcu.write(APBRSTR1, Size::Word, UART1EN).unwrap();
    w.bench.mcu.write(APBRSTR1, Size::Word, 0).unwrap();
    for register in REGISTERS {
        assert_eq!(Some(w.bench.read(register.offset)), register.reset, "{}", register.name);
    }
    w.bench.at(210);
    assert!(w.changes(100).last().unwrap().1, "TX is high");
}
