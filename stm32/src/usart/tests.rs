//! USART tests, on a whole STM32C031 whose core sleeps while the test
//! reads and writes registers at chosen cycles, as a debugger would.
//!
//! USART2 runs at BRR = 16, the smallest allowed: 16 cycles per bit, one
//! cycle per sample. It sends on PA2 and receives on PA3 (AF1). Expected
//! cycle numbers are worked out by hand from the timing model in
//! `usart.rs`. A frame sent from cycle 1000 is first seen low at 1001,
//! which is sample 1 of its start bit.

use microsim_arm::mcu::Standalone;
use microsim_asm::thumb_asm;
use microsim_core::param::Param;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::sim::{Stop, Time};
use microsim_core::{ComponentFault, Fault, FindingKind};
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::Config;
use crate::stm32c031::device;
use crate::testing::in_u1;

const USART1: u32 = 0x4001_3800;
const USART2: u32 = 0x4000_4400;
const BIT: u64 = 16;
const IRQ_USART1: u32 = 27;
const IRQ_USART2: u32 = 28;

/// `peripheral` refusing something it does not model.
pub(super) fn refused<T>(peripheral: &str, what: &'static str) -> Result<T, Fault> {
    Err(in_u1(ComponentFault::Peripheral {
        peripheral: peripheral.into(),
        fault: PeripheralFault::Unmodelled { what },
    }))
}

pub(super) struct Bench {
    pub(super) mcu: Standalone,
    /// PA2, USART2_TX.
    tx: NetId,
    /// A sender outside the chip, on PA3 (USART2_RX).
    sender: DriverId,
    /// One on PA10 (USART1_RX).
    other: DriverId,
    usart: u32,
    irq: u32,
}

/// A C031 sleeping in a WFI loop, with GPIOA, USART1 and USART2 clocked,
/// PA2/PA3 on USART2 and PA9/PA10 on USART1. The sender holds PA3 and
/// PA10 high.
pub(super) fn bench() -> Bench {
    let mut mcu = Standalone::new(Config::new(device()).params(Param::Typical)).unwrap();
    let elf = thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            wfi
            b main
        "
    );
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    let w =
        |mcu: &mut Standalone, addr: u32, value: u32| mcu.write(addr, Size::Word, value).unwrap();
    w(&mut mcu, 0x4002_1034, 1); // IOPENR: GPIOA
    w(&mut mcu, 0x4002_103C, 1 << 17); // APBENR1: USART2
    w(&mut mcu, 0x4002_1040, 1 << 14); // APBENR2: USART1
    // PA2, PA3, PA9, PA10: AF1, alternate-function mode.
    w(&mut mcu, 0x5000_0020, 0x0000_1100);
    w(&mut mcu, 0x5000_0024, 0x0000_0110);
    let moder = mcu.read(0x5000_0000, Size::Word).unwrap();
    let moder = (moder & !(0xF << 4) & !(0xF << 18)) | 0xA << 4 | 0xA << 18;
    w(&mut mcu, 0x5000_0000, moder);
    let tx = mcu.pad("PA2").unwrap();
    let pa3 = mcu.pad("PA3").unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let sender = mcu.nets_mut().driver_add(pa3, bench, Electrical::PLACEHOLDER);
    mcu.drive(sender, Drive::High);
    let pa10 = mcu.pad("PA10").unwrap();
    let other = mcu.nets_mut().driver_add(pa10, bench, Electrical::PLACEHOLDER);
    mcu.drive(other, Drive::High);
    Bench { mcu, tx, sender, other, usart: USART2, irq: IRQ_USART2 }
}

/// [`bench`] for USART1, which has the full feature set, on PA9 and PA10.
pub(super) fn usart1_bench() -> Bench {
    let mut b = bench();
    (b.usart, b.irq) = (USART1, IRQ_USART1);
    (b.tx, b.sender) = (b.mcu.pad("PA9").unwrap(), b.other);
    b
}

impl Bench {
    /// Let the chip run up to `cycle`.
    pub(super) fn at(&mut self, cycle: u64) -> &mut Self {
        let time = self.mcu.time_of_cycle(cycle);
        assert_eq!(self.mcu.advance_to(time), Ok(Stop::Deadline));
        assert_eq!(self.mcu.cycles(), cycle, "the core sleeps, so it is exactly there");
        self
    }

    pub(super) fn write(&mut self, offset: u32, value: u32) -> Result<(), Fault> {
        self.mcu.write(self.usart + offset, Size::Word, value)
    }

    pub(super) fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.write(offset, value).unwrap();
        self
    }

    pub(super) fn read(&mut self, offset: u32) -> u32 {
        self.mcu.read(self.usart + offset, Size::Word).unwrap()
    }

    pub(super) fn isr(&mut self) -> u32 {
        self.read(reg::ISR)
    }

    /// Whether the USART's interrupt is requested at `cycle`.
    pub(super) fn requested(&self, cycle: u64) -> bool {
        self.mcu.chip.io.interrupts(cycle).low() >> self.irq & 1 != 0
    }

    /// The changes on a net after reset, in cycles.
    fn history(&self, net: NetId) -> Vec<(u64, Level)> {
        let clock = self.mcu.chip.clock();
        self.mcu
            .nets()
            .history(net)
            .iter()
            .skip(1)
            .map(|&(time, level)| (clock.edge_at_or_after(time), level))
            .collect()
    }

    /// The changes on PA2.
    pub(super) fn tx_history(&self) -> Vec<(u64, Level)> {
        self.history(self.tx)
    }

    /// Put a frame on PA3 starting at `start`, `bit` cycles per bit. With
    /// `stop` false the line stays low through the stop bit, and goes high
    /// a bit later.
    pub(super) fn send(&mut self, start: u64, byte: u8, stop: bool, bit: u64) {
        let at = |mcu: &Standalone, cycle: u64| mcu.time_of_cycle(cycle);
        let mut levels = vec![(start, false)];
        levels.extend((0..8).map(|index| (start + (index + 1) * bit, byte >> index & 1 != 0)));
        levels.push((start + 9 * bit, stop));
        if !stop {
            levels.push((start + 10 * bit, true));
        }
        for (cycle, high) in levels {
            let time = at(&self.mcu, cycle);
            self.mcu.driver_schedule(
                self.sender,
                if high { Drive::High } else { Drive::Low },
                time,
            );
        }
    }

    /// A short pulse of the opposite level on PA3 at `cycle`.
    pub(super) fn glitch(&mut self, cycle: u64, cycles: u64, low: bool) {
        let (during, after) =
            if low { (Drive::Low, Drive::High) } else { (Drive::High, Drive::Low) };
        let (from, to) = (self.mcu.time_of_cycle(cycle), self.mcu.time_of_cycle(cycle + cycles));
        self.mcu.driver_schedule(self.sender, during, from);
        self.mcu.driver_schedule(self.sender, after, to);
    }

    /// A frame on PA3 with its start bit at `start`: `bits` bits of `word`,
    /// LSB first, and a stop bit, of `bit` cycles each.
    fn word_send(&mut self, start: u64, word: u16, bits: u64, bit: u64) {
        let mut levels = vec![(start, false)];
        levels.extend((0..bits).map(|index| (start + (index + 1) * bit, word >> index & 1 != 0)));
        levels.push((start + (bits + 1) * bit, true));
        for (cycle, high) in levels {
            let time = self.mcu.time_of_cycle(cycle);
            self.mcu.driver_schedule(
                self.sender,
                if high { Drive::High } else { Drive::Low },
                time,
            );
        }
    }

    /// The levels of PA2 in the middle of each of `bits` bits of `bit` cycles
    /// from `start`, high as true.
    fn sent(&self, start: u64, bits: u64, bit: u64) -> Vec<bool> {
        let history = self.tx_history();
        let level = |cycle: u64| {
            let last = history.iter().rev().find(|&&(at, _)| at <= cycle);
            last.is_some_and(|&(_, level)| level == Level::High)
        };
        (0..bits).map(|index| level(start + index * bit + bit / 2)).collect()
    }

    /// BRR = 16, then UE with `cr1`, at `cycle`.
    pub(super) fn enable(&mut self, cycle: u64, cr1: u32) -> &mut Self {
        self.at(cycle).set(reg::BRR, 16).set(reg::CR1, UE | cr1)
    }
}

/// The edges of a frame sent with its start bit at `start`.
pub(super) fn frame(start: u64, byte: u8, bit: u64) -> Vec<(u64, Level)> {
    let mut edges = vec![(start, Level::Low)];
    let mut level = Level::Low;
    for index in 0..8 {
        let next = if byte >> index & 1 != 0 { Level::High } else { Level::Low };
        if next != level {
            edges.push((start + (index + 1) * bit, next));
            level = next;
        }
    }
    if level != Level::High {
        edges.push((start + 9 * bit, Level::High));
    }
    edges
}

// ---- transmitter ----

/// RM0490 rev 6 section 26.5.5: setting TE sends an idle frame first. A byte
/// written meanwhile waits in TDR, with TXE clear, and goes out after it.
#[test]
fn enabling_the_transmitter_sends_an_idle_frame_first() {
    let mut b = bench();
    b.enable(100, TE);
    assert_eq!(
        b.isr() & (TXE | TC | TEACK),
        TXE | TC | TEACK,
        "reset values, and TE taken into account"
    );
    b.at(101).set(reg::TDR, 0x55);
    assert_eq!(b.isr() & (TXE | TC), 0, "waiting behind the idle frame");
    // The idle frame is ten bits of high: 100 to 260.
    b.at(259);
    assert_eq!(b.isr() & TXE, 0);
    b.at(260);
    assert_eq!(b.isr() & (TXE | TC), TXE, "the byte has moved to the shift register");
    b.at(419);
    assert_eq!(b.isr() & TC, 0);
    b.at(420);
    assert_eq!(b.isr() & TC, TC, "the stop bit has ended");
    let mut expected = vec![(100, Level::High)];
    expected.extend(frame(260, 0x55, BIT));
    assert_eq!(b.tx_history(), expected);
}

/// The idle frame leaves TC alone, as it carries no data.
///
/// RM0490 rev 6 section 26.8.10: TC "is set by hardware when the transmission
/// of a frame containing data is complete and when TXE is set".
#[test]
fn the_idle_frame_does_not_set_tc() {
    let mut b = bench();
    b.enable(100, TE).set(reg::ICR, TC);
    b.at(400);
    assert_eq!(b.isr() & (TXE | TC), TXE);
}

/// A byte written while nothing is being sent goes straight to the shift
/// register, so it starts at the write and TXE stays set.
///
/// The next one waits for the end of the frame. RM0490 rev 6 section 26.8.10:
/// TXE "is set by hardware when the content of the USART_TDR register has been
/// transferred into the shift register".
#[test]
fn a_byte_written_while_idle_starts_at_once() {
    let mut b = bench();
    b.enable(100, TE);
    b.at(300).set(reg::TDR, u32::from(b'A'));
    assert_eq!(b.isr() & (TXE | TC), TXE);
    b.at(301).set(reg::TDR, u32::from(b'B'));
    assert_eq!(b.isr() & TXE, 0);
    b.at(460);
    assert_eq!(b.isr() & (TXE | TC), TXE);
    b.at(620);
    assert_eq!(b.isr() & TC, TC);
    let mut expected = vec![(100, Level::High)];
    expected.extend(frame(300, b'A', BIT));
    expected.extend(frame(460, b'B', BIT));
    // 'A' ends high and 'B' starts low at 460: one change.
    assert_eq!(b.tx_history(), expected);
}

/// With two stop bits, a frame of eight data bits is eleven bits long.
///
/// RM0490 rev 6 section 26.5.5 and figure 254: a start bit, the data bits, then
/// the stop bits set in USART_CR2 bits 13 and 12.
#[test]
fn two_stop_bits_make_frames_eleven_bits_long() {
    let mut b = bench();
    b.at(100).set(reg::CR2, 0b10 << 12).set(reg::BRR, 16).set(reg::CR1, UE | TE);
    b.at(300).set(reg::TDR, 0x00).set(reg::TDR, 0x00);
    b.at(700);
    let mut expected = vec![(100, Level::High)];
    expected.extend(frame(300, 0x00, BIT));
    expected.extend(frame(300 + 11 * BIT, 0x00, BIT));
    assert_eq!(b.tx_history(), expected);
}

/// TXE and TC request the interrupt from the edge after they are set, while
/// their enables are set.
///
/// RM0490 rev 6 section 26.8.10: TXE interrupts "if the TXEIE bit = 1", TC "if
/// TCIE = 1", and writing TCCF in USART_ICR clears TC.
#[test]
fn txe_and_tc_request_the_interrupt() {
    let mut b = bench();
    b.enable(100, TE | TXEIE);
    assert!(b.requested(101), "TXE has been set since reset");
    b.at(300).set(reg::TDR, 1).set(reg::TDR, 2);
    assert!(!b.requested(301), "TDR full");
    b.at(460);
    assert!(!b.requested(460) && b.requested(461), "from the edge after TXE is set");
    b.set(reg::CR1, UE | TE | TCIE);
    assert!(!b.requested(461));
    b.at(620);
    assert!(!b.requested(620) && b.requested(621));
    b.set(reg::ICR, TC);
    assert!(!b.requested(621));
    assert_eq!(b.isr() & TC, 0);
}

/// Disabling the transmitter hands PA2 back to the port, where in AF mode with
/// no pull it floats, and sets TC at once.
///
/// RM0490 rev 6 section 26.8.10: "If TE bit is reset and no transmission is on
/// going, the TC bit is set immediately."
#[test]
fn disabling_the_transmitter_releases_the_pin() {
    let mut b = bench();
    b.enable(100, TE);
    b.at(300).set(reg::TDR, 7);
    b.at(460).set(reg::ICR, TC);
    assert_eq!(b.isr() & TC, 0);
    b.at(500).set(reg::CR1, UE);
    assert_eq!(b.isr() & (TC | TEACK), TC);
    assert_eq!(b.tx_history().last(), Some(&(500, Level::Floating)));
}

/// Clearing TE alone while a frame or the idle frame is being sent is refused.
///
/// RM0490 rev 6 section 26.5.5: "The TE bit should not be reset during data
/// transmission", as it corrupts the data on the TX pin.
#[test]
fn the_transmitter_cannot_be_disabled_while_it_sends() {
    let mut b = bench();
    b.enable(100, TE);
    let refusal = refused("USART2", "disabling the USART transmitter while it is sending");
    assert_eq!(b.at(200).write(reg::CR1, UE), refusal, "during the idle frame");
    b.at(300).set(reg::TDR, 7);
    assert_eq!(b.at(310).write(reg::CR1, UE), refusal, "during a frame");
    assert_eq!(b.at(460).write(reg::CR1, UE), Ok(()));
}

/// RM0490 rev 6 section 26.8.1: with UE cleared, "the USART prescalers and
/// outputs are stopped immediately, and all current operations are discarded".
/// ST's HAL clears it during the idle frame, in
/// `HAL_UARTEx_SetTxFifoThreshold`.
#[test]
fn clearing_ue_discards_what_is_being_sent() {
    // The idle frame starts over, from 220 to 380, and holds the frame back.
    let mut b = bench();
    b.enable(100, TE).at(200).set(reg::CR1, TE);
    assert_eq!(b.isr(), TXE | TC);
    b.at(220).set(reg::CR1, UE | TE);
    b.at(230).set(reg::TDR, 0xFF);
    b.at(600);
    let idle_again = [
        (100, Level::High),
        (200, Level::Floating),
        (220, Level::High),
        (380, Level::Low),
        (396, Level::High),
    ];
    assert_eq!(b.tx_history(), idle_again);
    // The start bit is from 700 on. Neither the rest of that frame nor the one
    // in USART_TDR is sent, also with UE set again in the same cycle.
    b.at(700).set(reg::TDR, 0xFF).at(705).set(reg::TDR, 0xFF);
    b.at(710).set(reg::CR1, 0);
    assert_eq!(b.isr(), TXE | TC);
    b.set(reg::CR1, UE | TE);
    b.at(1500);
    let history = b.tx_history();
    assert_eq!(history[5], (700, Level::Low));
    assert_eq!(history.last(), Some(&(710, Level::High)));
    assert_eq!(b.isr() & (TXE | TC), TXE | TC);
}

// ---- receiver ----

/// A frame is read from samples 8, 9 and 10 of each bit, counted from the
/// first low sample, and delivered at sample 10 of the stop bit.
///
/// That is at 1001 + 9 * 16 + 9. RM0490 rev 6 section 26.5.6: "sampling for 1
/// stop bit is done on the 8th, 9th and 10th samples", and figure 258 puts the
/// data samples in the same places.
#[test]
fn a_frame_is_received_and_delivered_at_its_stop_bit() {
    let mut b = bench();
    b.enable(100, RE | RXNEIE);
    assert_eq!(b.isr() & (REACK | BUSY), REACK);
    b.send(1000, 0xA3, true, BIT);
    b.at(1009);
    assert_eq!(b.isr() & BUSY, 0, "sample 10 of the start bit is at 1010");
    b.at(1010);
    assert_eq!(b.isr() & BUSY, BUSY, "the start bit has been confirmed");
    b.at(1153);
    assert_eq!(b.isr() & RXNE, 0);
    b.at(1154);
    assert_eq!(b.isr() & (RXNE | BUSY | FE | NE | ORE), RXNE);
    assert!(!b.requested(1154) && b.requested(1155));
    assert_eq!(b.read(reg::RDR), 0xA3);
    assert_eq!(b.isr() & RXNE, 0, "reading RDR clears RXNE");
    assert!(!b.requested(1155));
}

// ---- frames ----

/// The bits of `word`, LSB first, `bits` of them.
fn bits_of(word: u16, bits: u64) -> Vec<bool> {
    (0..bits).map(|index| word >> index & 1 != 0).collect()
}

/// A frame with a start bit, its word of `bits` bits and a stop bit.
fn frame_of(word: u16, bits: u64) -> Vec<bool> {
    let mut frame = vec![false];
    frame.extend(bits_of(word, bits));
    frame.push(true);
    frame
}

/// M selects words of 7, 8 or 9 bits, and the idle frame is as long as a
/// frame: the byte's start bit follows it after 9, 10 or 11 bits.
///
/// RM0490 rev 6 section 26.8.1: M[1:0] 00 is 8 data bits, 01 is 9 and 10 is 7.
/// Section 26.5.3: an idle character is "a frame of all 1s".
#[test]
fn m_selects_words_of_seven_eight_or_nine_bits() {
    for (m, bits) in [(M1, 7), (0, 8), (M0, 9)] {
        let mut b = bench();
        b.enable(100, TE | m);
        b.at(101).set(reg::TDR, 0x1AA);
        let start = 100 + (bits + 2) * BIT;
        b.at(start + 2 * (bits + 2) * BIT);
        let edges = b.tx_history();
        assert_eq!(edges[1], (start, Level::Low), "M {m:#x}: {edges:?}");
        assert_eq!(b.sent(start, bits + 2, BIT), frame_of(0x1AA, bits), "M {m:#x}");
    }
}

/// With PCE, the word's highest bit is the parity bit, in place of TDR's: the
/// ones of the word are even, or odd with PS.
///
/// RM0490 rev 6 section 26.5.12, table 127: with M 01 and PCE, a frame has 8
/// data bits and the parity bit, and with M 10, 6 and the parity bit.
#[test]
fn the_transmitter_puts_the_parity_bit_in_place_of_the_highest() {
    // 8 bits and even parity: 0x55 has four ones, 0x54 three.
    // 6 bits and odd parity: 0x05 has two ones.
    // 7 bits and even parity, TDR's bit 7 overwritten: 0x81 has one one below
    // it.
    let cases = [
        (M0 | PCE, 0x055, 9, 0x055),
        (M0 | PCE, 0x054, 9, 0x154),
        (M1 | PCE | PS, 0x05, 7, 0x45),
        (PCE, 0x81, 8, 0x81),
        (PCE, 0x83, 8, 0x03),
    ];
    for (cr1, tdr, bits, word) in cases {
        let mut b = bench();
        b.enable(100, TE | cr1);
        b.at(101).set(reg::TDR, tdr);
        let start = 100 + (bits + 2) * BIT;
        b.at(start + 2 * (bits + 2) * BIT);
        assert_eq!(b.sent(start, bits + 2, BIT), frame_of(word, bits), "{cr1:#x} {tdr:#x}");
    }
}

/// The receiver takes words of 7 and 9 bits, and RDR holds the word.
///
/// RM0490 rev 6 section 26.8.1: M[1:0] 01 is 9 data bits and 10 is 7.
#[test]
fn the_receiver_takes_words_of_seven_and_nine_bits() {
    for (m, bits, word) in [(M1, 7, 0x5A), (M0, 9, 0x1A5)] {
        let mut b = bench();
        b.enable(100, RE | m);
        b.word_send(1000, word, bits, BIT);
        // Sample 10 of the stop bit.
        let decided = 1001 + (bits + 1) * BIT + 9;
        b.at(decided - 1);
        assert_eq!(b.isr() & RXNE, 0, "M {m:#x}");
        b.at(decided);
        assert_eq!(b.isr() & (RXNE | FE | NE | PE), RXNE, "M {m:#x}");
        assert_eq!(b.read(reg::RDR), u32::from(word), "M {m:#x}");
    }
}

/// A word whose ones are odd with even parity sets PE with RXNE, which
/// requests the interrupt with PEIE, and PECF clears it. RDR holds the word
/// with its parity bit.
///
/// RM0490 rev 6 section 26.5.12: "If the parity check fails, the PE flag is
/// set in the USART_ISR register and an interrupt is generated if PEIE is set
/// in the USART_CR1 register." Section 26.8.12: "When receiving with the
/// parity enabled, the value read in the MSB bit is the received parity bit."
#[test]
fn a_parity_error_sets_pe_with_rxne() {
    let mut b = bench();
    b.enable(100, RE | M0 | PCE | PEIE);
    // 0x55 with a parity bit of 0 is even.
    b.word_send(1000, 0x055, 9, BIT);
    b.at(1001 + 10 * BIT + 9);
    assert_eq!(b.isr() & (RXNE | PE), RXNE);
    assert!(!b.requested(1001 + 10 * BIT + 10));
    assert_eq!(b.read(reg::RDR), 0x055);
    // 0x55 with a parity bit of 1 is odd.
    b.word_send(2000, 0x155, 9, BIT);
    let decided = 2001 + 10 * BIT + 9;
    b.at(decided - 1);
    assert_eq!(b.isr() & (RXNE | PE), 0);
    b.at(decided);
    assert_eq!(b.isr() & (RXNE | PE), RXNE | PE);
    assert!(!b.requested(decided) && b.requested(decided + 1));
    assert_eq!(b.read(reg::RDR), 0x155);
    assert_eq!(b.isr() & PE, PE, "reading RDR leaves PE");
    b.set(reg::ICR, PE);
    assert_eq!(b.isr() & PE, 0);
    assert!(!b.requested(decided + 2));
}

/// IDLE rises where RXNE would for a frame that followed the last at once,
/// 1001 + 10 × 16 + 9 × 16 + 9 = 1314, with RX high there, and requests the
/// interrupt with IDLEIE. IDLECF clears it, and it does not rise again without
/// a frame, nor after the receiver is enabled.
///
/// RM0490 rev 6 section 26.5.6: an idle frame "is handled in the same way as
/// a data character reception except that an interrupt is generated if the
/// IDLEIE bit is set". Section 26.8.10: "The IDLE bit is not set again until
/// the RXNE bit has been set".
#[test]
fn idle_rises_a_frame_after_the_last_frame() {
    let mut b = bench();
    b.enable(100, RE | IDLEIE);
    b.at(900);
    assert_eq!(b.isr() & IDLE, 0, "no frame yet");
    b.send(1000, 0xA3, true, BIT);
    b.at(1154);
    assert_eq!(b.isr() & (RXNE | IDLE), RXNE);
    b.at(1313);
    assert_eq!(b.isr() & IDLE, 0);
    b.at(1314);
    assert_eq!(b.isr() & IDLE, IDLE);
    assert!(!b.requested(1314) && b.requested(1315));
    b.set(reg::ICR, IDLE);
    b.at(2000);
    assert_eq!(b.isr() & IDLE, 0, "not again without a frame");
}

/// A frame that follows the last at once holds IDLE back until a frame after
/// it.
#[test]
fn a_frame_back_to_back_holds_idle_back() {
    let mut b = bench();
    b.enable(100, RE);
    b.send(1000, 0xA3, true, BIT);
    b.send(1160, 0x5C, true, BIT);
    b.at(1314);
    assert_eq!(b.isr() & (RXNE | IDLE | ORE), RXNE | ORE);
    b.at(1473);
    assert_eq!(b.isr() & IDLE, 0);
    b.at(1474);
    assert_eq!(b.isr() & IDLE, IDLE);
}

/// PA0 and PA1 as USART2's CTS and RTS, with a driver of the bench on CTS
/// that holds it high.
fn with_flow_control(b: &mut Bench) -> DriverId {
    b.mcu.write(0x5000_0020, Size::Word, 0x0000_1111).unwrap(); // GPIOA_AFRL
    let moder = b.mcu.read(0x5000_0000, Size::Word).unwrap();
    b.mcu.write(0x5000_0000, Size::Word, moder & !0xF | 0xA).unwrap();
    let pa0 = b.mcu.pad("PA0").unwrap();
    let bench = b.mcu.sim.component_add("cts", None);
    b.mcu.sim.rails_set(bench, b.mcu.rails);
    let cts = b.mcu.nets_mut().driver_add(pa0, bench, Electrical::PLACEHOLDER);
    b.mcu.drive(cts, Drive::High);
    cts
}

/// With CTSE, a frame waits while CTS is high and starts at the first edge
/// that sees it low, and the change of CTS sets CTSIF, which requests the
/// interrupt with CTSIE. ISR's CTS is the inverse of the pin.
///
/// RM0490 rev 6 section 26.5.20: "If CTS is deasserted (tied low), then the
/// next data is transmitted [...] else the transmission does not occur", and
/// "the CTSIF status bit is automatically set by hardware as soon as the CTS
/// input toggles". DS13867 rev 4 table 13: USART2_CTS is PA0's AF1.
#[test]
fn with_ctse_a_frame_waits_for_cts_low() {
    let mut b = bench();
    let cts = with_flow_control(&mut b);
    b.at(90).set(reg::CR3, CTSE | CTSIE);
    b.enable(100, TE);
    // The idle frame does not wait.
    b.at(300).set(reg::TDR, 0x55);
    assert_eq!(b.isr() & (CTS | CTSIF | TXE), 0);
    b.at(400);
    assert_eq!(b.tx_history(), [(100, Level::High)], "the frame waits");
    let at = b.mcu.time_of_cycle(500);
    b.mcu.driver_schedule(cts, Drive::Low, at);
    b.at(501);
    assert_eq!(b.isr() & (CTS | CTSIF), CTS | CTSIF);
    assert!(b.requested(501));
    b.set(reg::ICR, CTSIF);
    assert!(!b.requested(502));
    b.at(1000);
    let mut expected = vec![(100, Level::High)];
    expected.extend(frame(501, 0x55, BIT));
    assert_eq!(b.tx_history(), expected);
}

/// With RTSE, RTS is low while the receiver is on and RDR empty, rises with
/// RXNE, and falls as RDR is read.
///
/// RM0490 rev 6 section 26.5.20: "RTS is deasserted (tied low) as long as the
/// USART receiver is ready to receive a new data. When the receive register is
/// full, RTS is asserted". DS13867 rev 4 table 13: USART2_RTS_DE_CK is PA1's
/// AF1.
#[test]
fn with_rtse_rts_rises_while_rdr_is_full() {
    let mut b = bench();
    with_flow_control(&mut b);
    let pa1 = b.mcu.pad("PA1").unwrap();
    b.at(90).set(reg::CR3, RTSE);
    b.enable(100, RE);
    b.send(1000, 0xA3, true, BIT);
    b.at(1153);
    assert_eq!(b.mcu.nets().level(pa1), Level::Low);
    b.at(1155);
    assert_eq!(b.mcu.nets().level(pa1), Level::High);
    assert_eq!(b.read(reg::RDR), 0xA3);
    b.at(1156);
    assert_eq!(b.mcu.nets().level(pa1), Level::Low);
    let what = "changing USART_CR3's RTSE or CTSE while UE is set";
    assert_eq!(b.write(reg::CR3, 0), refused("USART2", what));
}

/// M, PCE and PS may change only while UE is clear, and M = 11 is reserved.
///
/// RM0490 rev 6 section 26.8.1: M0, M1, PCE and PS each "can only be written
/// when the USART is disabled (UE = 0)". A write that clears UE with them, as
/// `HAL_UART_DeInit`'s of 0, leaves the USART disabled either way.
#[test]
fn the_frame_format_changes_only_while_the_usart_is_disabled() {
    let mut b = bench();
    b.enable(100, RE);
    let what = "changing USART_CR1's M, PCE or PS while UE is set";
    for bits in [M0, M1, PCE, PS] {
        assert_eq!(b.write(reg::CR1, UE | RE | bits), refused("USART2", what), "{bits:#x}");
    }
    assert_eq!(b.write(reg::CR1, RE | M0 | PCE), Ok(()));
    assert_eq!(b.write(reg::CR1, UE | RE | M0 | PCE), Ok(()));
    assert_eq!(b.write(reg::CR1, 0), Ok(()));
    assert_eq!(b.read(reg::CR1), 0);
}

/// A sender that lets go of the line in the middle of a frame leaves it
/// floating, which is a finding as the receiver samples noise on hardware.
#[test]
fn a_line_released_mid_frame_is_a_finding() {
    let mut b = bench();
    b.enable(100, RE);
    let (low, released) = (b.mcu.time_of_cycle(1000), b.mcu.time_of_cycle(1000 + 2 * BIT));
    b.mcu.driver_schedule(b.sender, Drive::Low, low);
    b.mcu.driver_schedule(b.sender, Drive::HighZ, released);
    let result = b.mcu.advance_to(b.mcu.time_of_cycle(1200));
    let Err(Fault::Component { fault: ComponentFault::Finding { kind, net, by, .. }, .. }) = result
    else {
        panic!("no finding")
    };
    // The receiver sees the signal the GPIO passes on, not the pin.
    let expected = (FindingKind::FloatingInput, Some("USART2_RX"), "a USART receiver");
    assert_eq!((kind, net.as_deref(), by), expected);
}

/// With two stop bits, a frame is delivered at the end of the first stop bit,
/// at 1001 + 10 * 16.
///
/// RM0490 rev 6 section 26.5.6: with two stop bits, RXNE "is set at the end
/// of the first stop bit".
#[test]
fn with_two_stop_bits_a_frame_is_delivered_at_the_end_of_the_first() {
    let mut b = bench();
    b.at(100).set(reg::CR2, 0b10 << 12);
    b.enable(100, RE);
    b.send(1000, 0x96, true, BIT);
    b.at(1160);
    assert_eq!(b.isr() & RXNE, 0);
    b.at(1161);
    assert_eq!(b.isr() & (RXNE | FE), RXNE);
    assert_eq!(b.read(reg::RDR), 0x96);
}

/// A byte that arrives while RXNE is still set is lost and sets ORE, and RDR
/// keeps the earlier one.
///
/// ORE requests the interrupt with RXNEIE. RM0490 rev 6 section 26.5.6: "the
/// RDR content is not lost", and "an interrupt is generated if either the
/// RXNEIE or the EIE bit is set".
#[test]
fn a_byte_arriving_before_the_last_is_read_overruns() {
    let mut b = bench();
    b.enable(100, RE);
    b.send(1000, 0x11, true, BIT);
    b.send(1000 + 10 * BIT, 0x22, true, BIT);
    b.at(1153 + 10 * BIT);
    assert_eq!(b.isr() & (RXNE | ORE), RXNE);
    b.at(1154 + 10 * BIT);
    assert_eq!(b.isr() & (RXNE | ORE), RXNE | ORE);
    assert_eq!(b.read(reg::RDR), 0x11);
    b.set(reg::CR1, UE | RE | RXNEIE);
    assert!(b.requested(1155 + 10 * BIT), "ORE with RXNEIE");
    b.set(reg::ICR, ORE);
    assert_eq!(b.isr() & ORE, 0);
    assert!(!b.requested(1155 + 10 * BIT));
}

/// A stop bit that votes low is a framing error, which requests the interrupt
/// with EIE.
///
/// RXFRQ throws the byte away. Not settled: RM0490 rev 6 section 26.8.4 has EIE
/// enable an interrupt when FE = 1, but section 26.5.6 says "no interrupt is
/// generated in case of single byte communication". The model follows the
/// register's description.
#[test]
fn a_missing_stop_bit_is_a_framing_error() {
    let mut b = bench();
    b.enable(100, RE).set(reg::CR3, EIE);
    b.send(1000, 0x5A, false, BIT);
    b.at(1154);
    assert_eq!(b.isr() & (RXNE | FE), RXNE | FE);
    assert!(b.requested(1155));
    b.set(reg::RQR, 1 << 3);
    assert_eq!(b.isr() & (RXNE | FE), FE);
    b.set(reg::ICR, FE);
    assert_eq!(b.isr() & FE, 0);
    assert!(!b.requested(1155));
    // The line went high again at 1160; the next frame is received.
    b.send(1200, 0x5A, true, BIT);
    b.at(1354);
    assert_eq!(b.isr() & (RXNE | FE), RXNE);
}

/// A low pulse too short to be a start bit is ignored, and the receiver looks
/// for the next one.
///
/// Fewer than two of samples 3, 5 and 7 are low. RM0490 rev 6 section 26.5.6:
/// "If the sequence is not complete, the start bit detection aborts and the
/// receiver returns to the idle state".
#[test]
fn a_glitch_is_not_a_start_bit() {
    let mut b = bench();
    b.enable(100, RE);
    b.glitch(1000, 3, true);
    b.at(1500);
    assert_eq!(b.isr() & (RXNE | NE | BUSY), 0);
    b.send(1600, 0x42, true, BIT);
    b.at(1754);
    assert_eq!(b.isr() & (RXNE | NE), RXNE);
    assert_eq!(b.read(reg::RDR), 0x42);
}

/// The start bit is checked twice, on samples 3, 5 and 7 and on 8, 9 and 10.
///
/// Here 3, 5 and 7 see the line high again, so it is not a start bit, even
/// though 8, 9 and 10 see it low. The fall at 1007 happened during the check,
/// so it does not start one either. With only sample 5 high, the start bit is
/// good and NE is set. RM0490 rev 6 section 26.5.6 and figure 256: the start
/// bit "is validated but the NE noise flag is set" when two of three are low.
#[test]
fn the_start_bit_is_checked_twice() {
    let mut b = bench();
    b.enable(100, RE);
    // Low from 1000, high from 1002 to 1007, low until 1200.
    b.glitch(1000, 2, true);
    b.glitch(1007, 193, true);
    b.at(1400);
    assert_eq!(b.isr() & (RXNE | FE | BUSY), 0);
    // A frame from 2000, sample 1 at 2001: sample 5 is at 2005 and sees a
    // pulse from 2004 to 2005.
    b.send(2000, 0x3C, true, BIT);
    b.glitch(2004, 1, false);
    b.at(2154);
    assert_eq!(b.isr() & (RXNE | NE | FE), RXNE | NE);
    assert_eq!(b.read(reg::RDR), 0x3C);
}

/// One of a bit's three samples out of step loses the vote, and NE is set with
/// RXNE.
///
/// RM0490 rev 6 table 128 gives the vote, and section 26.5.6 says "The NE bit
/// is set at the rising edge of the RXNE bit".
#[test]
fn a_disagreeing_sample_is_noise() {
    let mut b = bench();
    b.enable(100, RE);
    b.send(1000, 0x00, true, BIT);
    // Bit 3 is data bit 2, low; its samples 8, 9 and 10 are at 1056, 1057
    // and 1058. The pulse is high from 1057 to 1058, which only the sample
    // at 1058 sees.
    b.glitch(1057, 1, false);
    b.at(1154);
    assert_eq!(b.isr() & (RXNE | NE), RXNE | NE);
    assert_eq!(b.read(reg::RDR), 0x00);
    b.set(reg::ICR, NE);
    assert_eq!(b.isr() & NE, 0);
}

/// The sample points move by a fraction of a cycle each, so a sender 2 % slow
/// is still read correctly.
///
/// With BRR = 104, a sample is 6.5 cycles. RM0490 rev 6 table 130 tolerates
/// 3.33 % with BRR[3:0] other than 0000, oversampling by 16, M = 00 and ONEBIT
/// = 0.
#[test]
fn a_fractional_sample_period_tolerates_a_slow_sender() {
    let mut b = bench();
    b.at(100).set(reg::BRR, 104).set(reg::CR1, UE | RE);
    b.send(1000, 0xC5, true, 106);
    b.at(1001 + (16 * 9 + 9) * 104 / 16);
    assert_eq!(b.isr() & (RXNE | NE | FE), RXNE);
    assert_eq!(b.read(reg::RDR), 0xC5);
}

/// Clearing RE in the middle of a frame drops it.
///
/// 0x00 has no falling edge after its start bit for the receiver to take as a
/// new one.
#[test]
fn disabling_the_receiver_drops_the_frame_in_progress() {
    let mut b = bench();
    b.enable(100, RE);
    b.send(1000, 0x00, true, BIT);
    b.at(1050).set(reg::CR1, UE);
    b.at(1060).set(reg::CR1, UE | RE);
    b.at(1500);
    assert_eq!(b.isr() & (RXNE | BUSY), 0);
}

/// Clearing UE resets the flags to their reset values.
///
/// RM0490 rev 6 section 26.8.2: when UE is cleared "all the USART_ISR status
/// flags are reset".
#[test]
fn clearing_ue_resets_the_flags() {
    let mut b = bench();
    b.enable(100, RE).set(reg::CR3, EIE);
    b.send(1000, 0x5A, false, BIT);
    b.at(1200);
    assert_eq!(b.isr() & (RXNE | FE), RXNE | FE);
    b.set(reg::CR1, 0);
    assert_eq!(b.isr(), TXE | TC);
}

// ---- the full feature set ----

/// USART1 has the prescaler and REACK, and PRESC = 1 divides by 2.
///
/// That makes 32 cycles per bit at BRR = 16. RM0490 rev 6 table 124: USART1 has
/// the full feature set and USART2 the basic one. Table 125 gives the full one
/// the prescaler and section 26.8.14 the division factors.
#[test]
fn usart1_has_a_prescaler_and_reack() {
    let mut b = bench();
    b.usart = USART1;
    b.at(100).set(reg::PRESC, 1).set(reg::BRR, 16).set(reg::CR1, UE | TE | RE);
    assert_eq!(b.isr() & (TEACK | REACK), TEACK | REACK);
    // The idle frame takes 10 * 32 cycles, to 420.
    b.at(500).set(reg::TDR, 0x0F);
    b.at(1000);
    let pa9 = b.mcu.pad("PA9").unwrap();
    // 0x0F: four high bits from 532, four low from 660, stop at 788.
    assert_eq!(
        b.history(pa9),
        [
            (100, Level::High),
            (500, Level::Low),
            (532, Level::High),
            (660, Level::Low),
            (788, Level::High)
        ]
    );
}

// ---- what is refused ----

/// Settings without a model and misuse of the registers are refused.
///
/// RM0490 rev 6 section 26.5.7: "USARTDIV must be greater than or equal to 16".
/// Table 125: USART2, with the basic feature set, has no prescaler.
#[test]
fn unmodelled_settings_and_misuse_are_faults() {
    let mut b = bench();
    b.at(100);
    let mut refuses = |offset: u32, value: u32, what: &'static str| {
        assert_eq!(b.write(offset, value), refused("USART2", what), "{value:#x} at {offset:#x}");
    };
    refuses(reg::CR1, FIFOEN, "a reserved bit of USART_CR1 (this instance has no FIFOs)");
    refuses(reg::CR1, 1 << 15, "USART oversampling by 8 (OVER8)");
    refuses(reg::CR1, 1 << 1, "USART wake-up from Stop mode (UESM)");
    refuses(reg::CR1, M1 | M0, "a reserved USART word length (M1 and M0 set)");
    // BRR is 0, below 16.
    refuses(reg::CR1, UE | TE, "a USART with USARTDIV below 16 (RM0490 rev 6 section 26.5.7)");
    // DMA.
    refuses(
        reg::CR3,
        1 << 13,
        "this USART_CR3 setting (only EIE, DMAR, DMAT, RTSE, CTSE, CTSIE and the FIFOs' are \
         modelled)",
    );
    refuses(reg::CR2, 0b01 << 12, "USART 0.5 or 1.5 stop bits (smartcard mode)");
    // Break.
    refuses(
        reg::RQR,
        1 << 1,
        "this USART_RQR request (only RXFRQ, and TXFRQ with the FIFOs, are modelled)",
    );
    // USART2 has no prescaler.
    refuses(reg::PRESC, 1, "the prescaler of a USART with the basic feature set");
    refuses(reg::TDR, 1, "writing USART_TDR while the transmitter is disabled");
    b.set(reg::BRR, 16).set(reg::CR1, UE | TE);
    let refusal = refused("USART2", "changing USART_BRR while UE is set");
    assert_eq!(b.write(reg::BRR, 17), refusal);
    b.at(300).set(reg::TDR, 1).set(reg::TDR, 2);
    let refusal = refused("USART2", "writing USART_TDR while TXE is clear");
    assert_eq!(b.write(reg::TDR, 3), refusal);
    // Past the last register.
    let no_model = ComponentFault::Peripheral {
        peripheral: "USART2".into(),
        fault: PeripheralFault::NoModel { register: None, offset: 0x30 },
    };
    assert_eq!(b.mcu.write(USART2 + 0x30, Size::Word, 0), Err(in_u1(no_model)));
    b.at(1000).set(reg::CR1, 0);
    b.mcu.write(0x4002_103C, Size::Word, 0).unwrap();
    let refusal = refused("USART2", "a USART with its clock disabled in RCC");
    assert_eq!(b.mcu.read(USART2, Size::Word), refusal);
}

/// A byte or half-word write is the word that the APB bridge makes of it,
/// with its data in every lane, and a narrow read gives the lanes of its
/// address. A byte written to USART_TDR, as the DMA writes one, sends that
/// byte, and copies in reserved bits of USART_ICR are dropped.
///
/// Sources disagree, and no hardware test settles it: RM0490 rev 6 section
/// 26.8 says "The peripheral registers have to be accessed by words (32
/// bits)", and section 2.1 that "when a 16- or 8-bit access is performed on
/// an APB register, the access is transformed into a 32-bit access: the
/// bridge duplicates the 16- or 8-bit data to feed the 32-bit vector". The
/// model follows section 2.1.
#[test]
fn a_narrow_access_is_the_bridges_word() {
    let mut b = bench();
    assert_eq!(b.mcu.write(USART2 + reg::BRR, Size::Byte, 0x10), Ok(()));
    assert_eq!(b.read(reg::BRR), 0x1010, "bits 31:16 are reserved");
    assert_eq!(b.mcu.read(USART2 + reg::BRR + 1, Size::Byte), Ok(0x10));
    assert_eq!(b.mcu.read(USART2 + reg::BRR, Size::Half), Ok(0x1010));
    assert_eq!(b.mcu.write(USART2 + reg::ICR, Size::Byte, ORE), Ok(()));
    b.enable(100, TE).at(300);
    b.mcu.write(USART2 + reg::TDR, Size::Byte, 0xA5).unwrap();
    b.at(1000);
    let mut expected = vec![(100, Level::High)];
    expected.extend(frame(300, 0xA5, BIT));
    assert_eq!(b.tx_history(), expected);
}

// ---- clocks ----

const RCC_CR: u32 = 0x4002_1000;
const RCC_CFGR: u32 = 0x4002_1008;

/// The kernel clock is PCLK, so with the APB prescaler at 2 a bit lasts twice
/// as many HCLK cycles.
///
/// BRR = 16 makes bits of 32 cycles, and samples are two cycles apart. RM0490
/// rev 6 section 6.2: peripherals on the APB are clocked with PCLK, and USART2
/// is not among the exceptions.
#[test]
fn with_pclk_at_half_hclk_a_bit_lasts_twice_as_many_cycles() {
    let mut b = bench();
    b.at(50).mcu.write(RCC_CFGR, Size::Word, 0b100 << 12).unwrap();
    b.enable(100, TE | RE);
    b.at(101).set(reg::TDR, 0x55);
    // The idle frame is ten bits of 32 cycles: 100 to 420.
    b.at(420);
    assert_eq!(b.isr() & (TXE | TC), TXE);
    b.at(739);
    assert_eq!(b.isr() & TC, 0);
    b.at(740);
    assert_eq!(b.isr() & TC, TC);
    let mut expected = vec![(100, Level::High)];
    expected.extend(frame(420, 0x55, 2 * BIT));
    assert_eq!(b.tx_history(), expected);

    // Sample 10 of the stop bit: 1001 + 2 * (9 * 16 + 9).
    b.send(1000, 0xA3, true, 2 * BIT);
    b.at(1306);
    assert_eq!(b.isr() & RXNE, 0);
    b.at(1307);
    assert_eq!(b.isr() & (RXNE | FE | NE), RXNE);
    assert_eq!(b.read(reg::RDR), 0xA3);
}

/// USART1 on SYSCLK counts SYSCLK's cycles whatever the prescalers: BRR = 16
/// makes bits of 16 HCLK cycles with the APB prescaler at 2, and of 8 with
/// the AHB prescaler at 2 too.
///
/// RM0490 rev 6 section 6.4.20: USART1SEL 01 selects SYSCLK. Section 26.5.7:
/// the baud rate is usart_ker_ck_pres over USARTDIV.
#[test]
fn on_sysclk_usart1_counts_sysclk_whatever_the_prescalers() {
    for (cfgr, bit) in [(0b100 << 12, BIT), (0b1000 << 8 | 0b100 << 12, BIT / 2)] {
        let mut b = bench();
        b.mcu.write(0x4002_1040, Size::Word, 0).unwrap(); // RCC_APBENR2
        b.mcu.write(0x4002_1054, Size::Word, 0b01).unwrap(); // RCC_CCIPR USART1SEL
        b.mcu.write(0x4002_1040, Size::Word, 1 << 14).unwrap();
        b.at(50).mcu.write(RCC_CFGR, Size::Word, cfgr).unwrap();
        (b.usart, b.tx) = (USART1, b.mcu.pad("PA9").unwrap());
        b.enable(100, TE);
        b.at(101).set(reg::TDR, 0x55);
        let edges = b.tx_history();
        b.at(100 + 30 * bit);
        let edges: Vec<_> = b.tx_history().into_iter().skip(edges.len()).collect();
        let starts: Vec<_> = edges.iter().map(|&(cycle, _)| cycle).collect();
        // The idle frame of ten bits, then the byte's alternating bits.
        let lengths: Vec<_> = starts.windows(2).map(|pair| pair[1] - pair[0]).collect();
        assert_eq!(lengths, [bit; 9], "{cfgr:#x}: {edges:?}");
        assert_eq!(starts[0] - 100, 10 * bit, "{cfgr:#x}: the idle frame");
    }
}

/// USART1 on HSIKER counts HSI48 divided by HSIKERDIV: BRR = 16 makes bits of
/// 1 µs, 12 HCLK cycles, at the reset HSIKERDIV of 3, and of 4 at 1.
///
/// RM0490 rev 6 section 6.4.20: USART1SEL 10 selects HSIKER. Section 6.4.1:
/// HSIKERDIV divides HSI48 by 1 to 8, and resets to 3.
#[test]
fn on_hsiker_usart1_counts_hsi48_divided_by_hsikerdiv() {
    for (cr, bit) in [(0x0000_1540, 12), (0x0000_1500, 4)] {
        let mut b = bench();
        b.mcu.write(0x4002_1040, Size::Word, 0).unwrap(); // RCC_APBENR2
        b.mcu.write(RCC_CR, Size::Word, cr).unwrap();
        b.mcu.write(0x4002_1054, Size::Word, 0b10).unwrap(); // RCC_CCIPR USART1SEL
        b.mcu.write(0x4002_1040, Size::Word, 1 << 14).unwrap();
        (b.usart, b.tx) = (USART1, b.mcu.pad("PA9").unwrap());
        b.enable(100, TE);
        b.at(101).set(reg::TDR, 0x55);
        let edges = b.tx_history();
        b.at(100 + 30 * bit);
        let edges: Vec<_> = b.tx_history().into_iter().skip(edges.len()).collect();
        let starts: Vec<_> = edges.iter().map(|&(cycle, _)| cycle).collect();
        let lengths: Vec<_> = starts.windows(2).map(|pair| pair[1] - pair[0]).collect();
        assert_eq!(lengths, [bit; 9], "{cr:#x}: {edges:?}");
    }
}

/// USART1 on the LSE counts the LSE's cycles: BRR = 16 makes bits of 16 of
/// them, 2048 baud, the fastest that oversampling by 16 allows.
///
/// RM0490 rev 6 section 6.4.20: USART1SEL 11 selects the LSE. Section
/// 26.5.7: with oversampling by 16, baud = usart_ker_ck_pres / USARTDIV, and
/// USARTDIV "must be greater than or equal to 16".
#[test]
fn on_the_lse_usart1_counts_the_lses_cycles() {
    let mut b = bench();
    crate::testing::crystal_place(&mut b.mcu, ["PC14", "PC15"], 32_768, Time::from_ms(1));
    b.mcu.write(0x4002_105C, Size::Word, 1).unwrap(); // RCC_CSR1 LSEON
    // 2 ms at 12 MHz.
    b.at(24_000);
    b.mcu.write(0x4002_1040, Size::Word, 0).unwrap(); // RCC_APBENR2
    b.mcu.write(0x4002_1054, Size::Word, 0b11).unwrap(); // RCC_CCIPR USART1SEL
    b.mcu.write(0x4002_1040, Size::Word, 1 << 14).unwrap();
    (b.usart, b.tx) = (USART1, b.mcu.pad("PA9").unwrap());
    b.enable(24_001, TE).set(reg::TDR, 0x55);
    let start = b.mcu.now();
    // 20 bits of 488 µs.
    b.at(24_001 + 12 * 11_000);
    let history = b.mcu.nets().history(b.tx).iter();
    let edges: Vec<_> = history.filter(|&&(time, _)| time > start).map(|&(time, _)| time).collect();
    // 16 periods of 30 517 578.125 ps, to the picosecond.
    let lengths: Vec<_> = edges.windows(2).map(|pair| (pair[1] - pair[0]).as_ps()).collect();
    assert_eq!(lengths.len(), 9, "{edges:?}");
    assert!(lengths.iter().all(|&ps| ps.abs_diff(488_281_250) <= 1), "{lengths:?}");
}

/// USART1 on the LSE may be clocked only while LSEON and LSERDY are set, and
/// LSEON may not be cleared while it is.
///
/// RM0490 rev 6 section 6.4.20: USART1SEL 11 selects the LSE. Section 6.4.22:
/// LSERDY is set once the LSE is stable.
#[test]
fn usart1_on_the_lse_needs_lseon_and_lserdy() {
    let mut b = bench();
    crate::testing::crystal_place(&mut b.mcu, ["PC14", "PC15"], 32_768, Time::from_ms(1));
    b.mcu.write(0x4002_1040, Size::Word, 0).unwrap(); // RCC_APBENR2
    b.mcu.write(0x4002_1054, Size::Word, 0b11).unwrap(); // RCC_CCIPR USART1SEL
    let what = "a USART clocked in RCC on the LSE while LSEON is clear or LSERDY is not yet set";
    assert_eq!(b.mcu.write(0x4002_1040, Size::Word, 1 << 14), refused::<()>("RCC", what));
    b.mcu.write(0x4002_105C, Size::Word, 1).unwrap(); // RCC_CSR1 LSEON
    assert_eq!(b.mcu.write(0x4002_1040, Size::Word, 1 << 14), refused::<()>("RCC", what));
    b.at(24_000);
    assert_eq!(b.mcu.write(0x4002_1040, Size::Word, 1 << 14), Ok(()));
    let what = "clearing RCC_CSR1's LSEON while a USART on the LSE is clocked in RCC";
    assert_eq!(b.mcu.write(0x4002_105C, Size::Word, 0), refused::<()>("RCC", what));
}

/// While USART1 on HSIKER is clocked, HSIKERDIV may not change, and a
/// HSIKERDIV of 7, which does not divide 48 MHz into whole hertz, is refused.
///
/// RM0490 rev 6 section 6.4.1.
#[test]
fn hsikerdiv_stays_while_usart1_on_hsiker_is_clocked() {
    let mut b = bench();
    b.mcu.write(0x4002_1040, Size::Word, 0).unwrap(); // RCC_APBENR2
    b.mcu.write(0x4002_1054, Size::Word, 0b10).unwrap(); // RCC_CCIPR USART1SEL
    b.mcu.write(RCC_CR, Size::Word, 0x0000_15C0).unwrap();
    let what = "an HSIKER frequency that is not a whole number of hertz";
    assert_eq!(b.mcu.write(0x4002_1040, Size::Word, 1 << 14), refused::<()>("RCC", what));
    b.mcu.write(RCC_CR, Size::Word, 0x0000_1540).unwrap();
    b.mcu.write(0x4002_1040, Size::Word, 1 << 14).unwrap();
    let what = "a change of RCC_CR's HSIKERDIV while a USART or I2C on HSIKER is clocked in RCC";
    assert_eq!(b.mcu.write(RCC_CR, Size::Word, 0x0000_1500), refused::<()>("RCC", what));
}

/// RCC refuses a change of USART1's kernel clock while USART1 is clocked, as
/// the model takes it as UE is set.
#[test]
fn usart1sel_changes_only_while_usart1_is_not_clocked() {
    let mut b = bench();
    let what = "a change of the kernel clock of a USART or I2C in RCC_CCIPR while its clock is \
                enabled in RCC";
    assert_eq!(b.mcu.write(0x4002_1054, Size::Word, 0b01), refused::<()>("RCC", what));
}

/// With two stop bits, RXNE comes at the end of the first: 1001 + 10 * 32.
///
/// RM0490 rev 6 section 26.5.6: with two stop bits, RXNE "is set at the end
/// of the first stop bit".
#[test]
fn with_pclk_at_half_hclk_two_stop_bits_end_twice_as_late() {
    let mut b = bench();
    b.at(50).mcu.write(RCC_CFGR, Size::Word, 0b100 << 12).unwrap();
    b.at(100).set(reg::CR2, 0b10 << 12);
    b.enable(100, RE);
    b.send(1000, 0x96, true, 2 * BIT);
    b.at(1320);
    assert_eq!(b.isr() & RXNE, 0);
    b.at(1321);
    assert_eq!(b.isr() & (RXNE | FE), RXNE);
}

/// Samples fall on PCLK edges, and a fractional one is rounded down.
///
/// With BRR = 24, sample 10 of the start bit is 9 × 24 / 16 = 13.5, so 13 PCLK
/// cycles after sample 1, which is 26 HCLK cycles, not 27.
#[test]
fn samples_are_rounded_down_to_pclk_edges() {
    let mut b = bench();
    b.at(50).mcu.write(RCC_CFGR, Size::Word, 0b100 << 12).unwrap();
    b.at(100).set(reg::BRR, 24).set(reg::CR1, UE | RE);
    b.send(1000, 0x00, true, 48);
    b.at(1026);
    assert_eq!(b.isr() & BUSY, 0);
    b.at(1027);
    assert_eq!(b.isr() & BUSY, BUSY);
}

/// The APB prescaler may not change under an enabled USART, of either kind.
///
/// The model works out bit lengths from the prescaler.
#[test]
fn the_apb_prescaler_stays_while_a_usart_is_enabled() {
    let mut b = bench();
    b.enable(100, TE);
    b.usart = USART1;
    b.set(reg::BRR, 16).set(reg::CR1, UE | RE);
    let ppre = |b: &mut Bench, value: u32| b.mcu.write(RCC_CFGR, Size::Word, value << 12);
    let refusal =
        refused("RCC", "changing the APB prescaler while a peripheral counts PCLK cycles");
    assert_eq!(ppre(&mut b, 0b100), refusal);
    assert_eq!(ppre(&mut b, 0b000), Ok(()), "keeping it is fine");
    b.set(reg::CR1, UE | RE | RXNEIE);
    assert_eq!(ppre(&mut b, 0b100), refusal, "USART1 is still enabled");
    b.set(reg::CR1, 0);
    assert_eq!(ppre(&mut b, 0b100), refusal, "USART2 is still enabled");
    b.usart = USART2;
    b.at(400).set(reg::CR1, 0);
    assert_eq!(ppre(&mut b, 0b100), Ok(()));
}

/// When HCLK slows down in the middle of a frame, PCLK slows with it, and the
/// bits after the switch take longer.
///
/// The frame keeps its length in cycles. RM0490 rev 6 section 6.4.3: PCLK is
/// HCLK divided by the APB prescaler.
#[test]
fn a_clock_switch_mid_frame_stretches_the_bits() {
    let mut b = bench();
    b.enable(100, TE);
    b.at(300).set(reg::TDR, u32::from(b'A'));
    // HSIDIV = 8: 6 MHz from edge 380 on.
    b.at(380).mcu.write(RCC_CR, Size::Word, 0x0000_1940).unwrap();
    assert_eq!(b.mcu.chip.clock().hz(), 6_000_000);
    b.at(460);
    assert_eq!(b.isr() & TC, TC);
    let mut expected = vec![(100, Level::High)];
    expected.extend(frame(300, b'A', BIT));
    assert_eq!(b.tx_history(), expected);
    // The stop bit starts at edge 444, 64 cycles of 6 MHz after the switch.
    let stop = *b.mcu.nets().history(b.tx).last().unwrap();
    let switch = b.mcu.time_of_cycle(380);
    assert_eq!(stop, (switch + Time::from_ps(64_000_000 / 6), Level::High));
    assert_eq!(switch, Time::from_ps(380_000_000 / 12));
}

/// The one-sample-bit method is a fault.
///
/// ES0418 rev 6 section 2.12.5 and ES0568 rev 4 section 2.9.4: "When the
/// ONEBIT bit is set in the USART_CR3 register (one sample bit method is
/// used), the noise error (NE) flag must remain cleared. Instead, this flag
/// is set upon noise detection on the START bit." RM0490 rev 6 section
/// 26.8.4: ONEBIT is bit 11 of USART_CR3.
#[test]
fn onebit_is_a_fault() {
    let mut b = bench();
    b.at(100);
    assert_eq!(
        b.write(reg::CR3, 1 << 11),
        refused(
            "USART2",
            "this USART_CR3 setting (only EIE, DMAR, DMAT, RTSE, CTSE, CTSIE and the FIFOs' are \
         modelled)"
        )
    );
}
