//! The STM32G071's LPUART1, on a whole chip whose core sleeps while the test
//! reads and writes registers at chosen cycles, as a debugger would.
//!
//! HCLK and PCLK are 16 MHz, so a kernel cycle is an HCLK cycle. LPUART1 sends
//! on PA2 and receives on PA3 (AF6, DS12232 rev 5 table 13). Expected cycle
//! numbers are worked out by hand from the timing model in `usart.rs`. A frame
//! sent from cycle 1000 is first seen low at 1001.

use microsim_arm::mcu::Standalone;
use microsim_asm::thumb_asm;
use microsim_core::sim::Stop;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::{Component, ComponentFault, Fault, FindingKind};
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::stm32g071::{Config, device};

const LPUART1: u32 = 0x4000_8000;
/// RM0444 rev 6 table 61: vector 29, shared with USART3 and USART4.
const IRQ_LPUART1: u32 = 29;
/// LPUART_BRR for 4 kernel cycles a bit.
const BRR_4: u32 = 0x400;

/// The fault `fault` in U1, the G071 under test.
fn in_u1(fault: ComponentFault) -> Fault {
    let component = Component { reference: "U1".into(), value: Some("STM32G071RBT".into()) };
    Fault::Component { component, fault }
}

/// LPUART1 refusing something it does not model.
fn refused<T>(what: &'static str) -> Result<T, Fault> {
    Err(in_u1(ComponentFault::Peripheral {
        peripheral: "LPUART1".into(),
        fault: PeripheralFault::Unmodelled { what },
    }))
}

struct Bench {
    mcu: Standalone,
    /// PA2, LPUART1_TX.
    tx: NetId,
    /// A sender outside the chip, on PA3 (LPUART1_RX).
    sender: DriverId,
}

/// A G071 sleeping in a WFI loop, with GPIOA and LPUART1 clocked and PA2/PA3
/// on LPUART1. The sender holds PA3 high.
fn bench() -> Bench {
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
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
    // RM0444 rev 6 sections 5.4.13 and 5.4.15: IOPENR's GPIOA, APBENR1's
    // LPUART1.
    w(&mut mcu, 0x4002_1034, 1);
    w(&mut mcu, 0x4002_103C, 1 << 20);
    // PA2 and PA3: AF6, alternate-function mode.
    w(&mut mcu, 0x5000_0020, 0x0000_6600);
    let moder = mcu.read(0x5000_0000, Size::Word).unwrap();
    w(&mut mcu, 0x5000_0000, moder & !(0xF << 4) | 0xA << 4);
    let tx = mcu.pad("PA2").unwrap();
    let pa3 = mcu.pad("PA3").unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let sender = mcu.nets_mut().driver_add(pa3, bench, Electrical::PLACEHOLDER);
    mcu.drive(sender, Drive::High);
    Bench { mcu, tx, sender }
}

impl Bench {
    /// Let the chip run up to `cycle`.
    fn at(&mut self, cycle: u64) -> &mut Self {
        let time = self.mcu.time_of_cycle(cycle);
        assert_eq!(self.mcu.advance_to(time), Ok(Stop::Deadline));
        assert_eq!(self.mcu.cycles(), cycle, "the core sleeps, so it is exactly there");
        self
    }

    fn write(&mut self, offset: u32, value: u32) -> Result<(), Fault> {
        self.mcu.write(LPUART1 + offset, Size::Word, value)
    }

    fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.write(offset, value).unwrap();
        self
    }

    fn read(&mut self, offset: u32) -> u32 {
        self.mcu.read(LPUART1 + offset, Size::Word).unwrap()
    }

    fn isr(&mut self) -> u32 {
        self.read(reg::ISR)
    }

    /// Whether LPUART1's vector is requested at `cycle`.
    fn requested(&self, cycle: u64) -> bool {
        self.mcu.chip.io.interrupts(cycle).low() >> IRQ_LPUART1 & 1 != 0
    }

    /// The changes on PA2 after reset, in cycles.
    fn tx_history(&self) -> Vec<(u64, Level)> {
        let clock = self.mcu.chip.clock();
        let history = self.mcu.nets().history(self.tx).iter().skip(1);
        history.map(|&(time, level)| (clock.edge_at_or_after(time), level)).collect()
    }

    /// Drive PA3 to each level from its cycle on.
    fn drive(&mut self, levels: &[(u64, bool)]) {
        for &(cycle, high) in levels {
            let time = self.mcu.time_of_cycle(cycle);
            self.mcu.driver_schedule(
                self.sender,
                if high { Drive::High } else { Drive::Low },
                time,
            );
        }
    }

    /// Put a frame on PA3 starting at `start`, `bit` cycles a bit. With `stop`
    /// false the line stays low through the stop bit, and goes high a bit
    /// later.
    fn send(&mut self, start: u64, byte: u8, stop: bool, bit: u64) {
        let mut levels = vec![(start, false)];
        levels.extend((0..8).map(|index| (start + (index + 1) * bit, byte >> index & 1 != 0)));
        levels.push((start + 9 * bit, stop));
        if !stop {
            levels.push((start + 10 * bit, true));
        }
        self.drive(&levels);
    }

    /// LPUART_BRR = `brr`, then UE with `cr1`, at `cycle`.
    fn enable(&mut self, cycle: u64, brr: u32, cr1: u32) -> &mut Self {
        self.at(cycle).set(reg::BRR, brr).set(reg::CR1, UE | cr1)
    }
}

/// PA2's changes for a frame whose bits end `ends[n]` cycles after `start`,
/// for bits 1 to 9: the start bit, the data bits, then the stop bit.
fn frame(start: u64, byte: u8, ends: [u64; 9]) -> Vec<(u64, Level)> {
    let mut edges = vec![(start, Level::Low)];
    let mut level = Level::Low;
    for (index, end) in ends.into_iter().enumerate() {
        let high = index == 8 || byte >> index & 1 != 0;
        let next = if high { Level::High } else { Level::Low };
        if next != level {
            edges.push((start + end, next));
            level = next;
        }
    }
    edges
}

// ---- transmitter ----

/// A bit lasts LPUARTDIV × prescaler / 256 kernel cycles: 8 with LPUART_BRR
/// 0x400 and PRESC 0001, which divides by 2.
///
/// RM0444 rev 6 section 34.4.7: "Tx/Rx baud = 256 × lpuart_ckpres /
/// LPUARTDIV", and section 34.7.12. The idle frame is ten bits, 100 to 180.
#[test]
fn an_lpuart_bit_lasts_lpuartdiv_times_the_prescaler_over_256_cycles() {
    let mut b = bench();
    b.at(100).set(reg::PRESC, 1).set(reg::BRR, BRR_4).set(reg::CR1, UE | TE);
    assert_eq!(b.isr() & (TXE | TC | TEACK), TXE | TC | TEACK);
    b.at(101).set(reg::TDR, 0x55);
    b.at(179);
    assert_eq!(b.isr() & TXE, 0, "waiting behind the idle frame");
    b.at(180);
    assert_eq!(b.isr() & (TXE | TC), TXE);
    b.at(259);
    assert_eq!(b.isr() & TC, 0);
    b.at(260);
    assert_eq!(b.isr() & TC, TC);
    let mut expected = vec![(100, Level::High)];
    expected.extend(frame(180, 0x55, [8, 16, 24, 32, 40, 48, 56, 64, 72]));
    assert_eq!(b.tx_history(), expected);
}

/// A bench that writes 0x55 to TDR at 1000, with LPUART_BRR `brr` and PRESC
/// `presc`.
fn sent(brr: u32, presc: u32) -> Bench {
    let mut b = bench();
    b.at(100).set(reg::PRESC, presc).set(reg::BRR, brr).set(reg::CR1, UE | TE);
    b.at(1000).set(reg::TDR, 0x55);
    b
}

/// Fractional bits end ⌊(2n - 1) × LPUARTDIV / 512⌋ + ⌈⌊LPUARTDIV / 256⌋ / 2⌉
/// cycles after the start bit begins, for the end of the n-th bit.
///
/// RM0444 rev 6 section 34.4.7 gives only the baud rate. A revision B STM32G071
/// on a NUCLEO-G071RB, sending 0x55 from SRAM at 16 MHz, ends the bits at
/// these cycles with LPUART_BRR 0x2830 (40.1875 cycles a bit) and 0x2930
/// (41.1875), where ⌊n × LPUARTDIV / 256⌋ gives 40, 80, 120, 160, 200, 241,
/// 281, 321, 361 and 41, 82, 123, 164, 205, 247, 288, 329, 370 (ENG-1147,
/// 2026-12-24).
#[test]
fn fractional_bits_end_as_the_chip_ends_them() {
    for (brr, ends) in [
        (0x2830, [40, 80, 120, 160, 200, 241, 281, 321, 361]),
        (0x2930, [41, 82, 123, 165, 206, 247, 288, 329, 371]),
    ] {
        let mut b = sent(brr, 0);
        b.at(2000);
        let mut expected = vec![(100, Level::High)];
        expected.extend(frame(1000, 0x55, ends));
        assert_eq!(b.tx_history(), expected, "{brr:#x}");
    }
}

/// With the prescaler, the bits end as many kernel cycles later as it divides
/// by, after the ends of the prescaled clock's bits.
///
/// A revision B STM32G071 on a NUCLEO-G071RB, with LPUART_BRR 0x14C0 (20.75
/// cycles of the prescaled clock) and PRESC 0001 (divided by 2), and 0x0B70
/// (11.4375) with PRESC 0010 (by 4), ends the bits at these cycles (ENG-1147,
/// 2026-12-24).
#[test]
fn the_prescaler_stretches_fractional_bits() {
    for (brr, presc, ends) in [
        (0x14C0, 1, [40, 82, 122, 164, 206, 248, 288, 330, 372]),
        (0x0B70, 2, [44, 92, 136, 184, 228, 272, 320, 364, 412]),
    ] {
        let mut b = sent(brr, presc);
        b.at(2000);
        let mut expected = vec![(100, Level::High)];
        expected.extend(frame(1000, 0x55, ends));
        assert_eq!(b.tx_history(), expected, "{brr:#x}");
    }
}

/// The bit lengths run on into a frame sent back to back, and start again
/// after the line was idle, however briefly.
///
/// ES0418 rev 6 erratum 2.13.1: "The LPUART transmitter bit length sequence is
/// not reset between consecutive bytes". A revision B STM32G071 on a
/// NUCLEO-G071RB, with LPUART_BRR 0x2830, ends the second frame's bits 401 +
/// 40, 81, 121, 161, 201, 241, 282, 322 and 362 cycles after the first frame
/// begins, as the first frame's formula has them for bits 11 to 19. Its frames
/// after an idle line, written as TC rises or later, have the bits of the first
/// (ENG-1147, 2026-12-24).
#[test]
fn the_bit_lengths_run_on_through_frames_sent_back_to_back() {
    let mut b = sent(0x2830, 0);
    b.set(reg::TDR, 0x55);
    // The end of bit 20: ⌊39 × 0x2830 / 512⌋ + 20.
    b.at(1000 + 802);
    assert_eq!(b.isr() & TC, 0);
    b.at(1000 + 803);
    assert_eq!(b.isr() & TC, TC);
    // A third frame, written as TC rises, starts afresh.
    b.set(reg::TDR, 0x55);
    let mut expected = vec![(100, Level::High)];
    expected.extend(frame(1000, 0x55, [40, 80, 120, 160, 200, 241, 281, 321, 361]));
    expected.extend(frame(1401, 0x55, [40, 81, 121, 161, 201, 241, 282, 322, 362]));
    expected.extend(frame(1803, 0x55, [40, 80, 120, 160, 200, 241, 281, 321, 361]));
    b.at(3000);
    assert_eq!(b.tx_history(), expected);
}

/// LPUART_BRR takes 20 bits, and an LPUART with a value below 0x300 cannot
/// be enabled.
///
/// RM0444 rev 6 section 34.7.5: "It is forbidden to write values lower than
/// 0x300 in the LPUART_BRR register."
#[test]
fn lpuart_brr_takes_20_bits_and_no_less_than_0x300() {
    let mut b = bench();
    b.set(reg::BRR, 0xF_FFFF);
    assert_eq!(b.read(reg::BRR), 0xF_FFFF);
    b.set(reg::BRR, 0x2FF);
    let refusal = refused("an LPUART with LPUART_BRR below 0x300 (RM0444 rev 6 section 34.7.5)");
    assert_eq!(b.write(reg::CR1, UE | RE), refusal);
    assert_eq!(b.write(reg::CR1, UE | TE), refusal);
    b.set(reg::BRR, 0x300).set(reg::CR1, UE | TE | RE);
}

/// The transmitter cannot be enabled with LPUART_BRR between 0x300 and 0x400
/// and not a multiple of 0x100, where the bits jitter in a way the erratum does
/// not describe. The receiver can.
///
/// ES0418 rev 6 erratum 2.13.1: it "happens when the ratio between the LPUART
/// kernel clock and the baud rate programmed in the LPUART_BRR register
/// (BRR[15:0]) is not an integer, and is in the three to four range".
#[test]
fn the_transmitter_refuses_a_brr_that_erratum_2_13_1_affects() {
    let mut b = bench();
    b.set(reg::BRR, 0x369);
    let refusal = refused(
        "an LPUART transmitter with LPUART_BRR between 0x300 and 0x400 and not a multiple of \
         0x100 (errata ES0418 rev 6 2.13.1 and ES0587 rev 6 2.17.1)",
    );
    assert_eq!(b.write(reg::CR1, UE | TE), refusal);
    b.set(reg::CR1, UE | RE);
    assert_eq!(b.write(reg::CR1, UE | RE | TE), refusal);
    b.set(reg::CR1, 0).set(reg::BRR, 0x400).set(reg::CR1, UE | TE);
}

// ---- receiver ----

/// Each bit is sampled once, in its middle, and the frame is delivered at the
/// stop bit's sample, 1001 + ⌊19 × 4 / 2⌋ = 1039.
///
/// RM0444 rev 6 section 34.4.6: "The receiver samples each incoming bit as
/// close as possible to the middle of the bit-period. Only a single sample is
/// taken of each of the incoming bits." The LPUART has REACK (table 195 gives
/// it wake-up from low-power mode, section 34.7.8).
#[test]
fn a_frame_is_sampled_once_in_the_middle_of_each_bit() {
    let mut b = bench();
    b.enable(100, BRR_4, RE | RXNEIE);
    assert_eq!(b.isr() & (REACK | BUSY), REACK);
    b.send(1000, 0xA3, true, 4);
    b.at(1002);
    assert_eq!(b.isr() & BUSY, 0, "the start bit's sample is at 1003");
    b.at(1003);
    assert_eq!(b.isr() & BUSY, BUSY);
    b.at(1038);
    assert_eq!(b.isr() & RXNE, 0);
    b.at(1039);
    assert_eq!(b.isr() & (RXNE | BUSY | FE | NE | ORE), RXNE);
    assert!(!b.requested(1039) && b.requested(1040));
    assert_eq!(b.read(reg::RDR), 0xA3);
}

/// A word of 9 bits with parity is sampled in the middle of each bit, and a
/// parity error sets PE with RXNE at the stop bit's sample, 1001 + 21 × 2.
///
/// RM0444 rev 6 section 34.4.10, table 201: with M 01 and PCE, a frame has 8
/// data bits and the parity bit. Section 34.7.8: PE "is set by hardware when a
/// parity error occurs in receiver mode".
#[test]
fn a_word_of_nine_bits_with_a_parity_error_sets_pe() {
    let mut b = bench();
    b.enable(100, BRR_4, RE | M0 | PCE);
    // 0x55 with a parity bit of 1 is odd.
    let word = 0x155u16;
    let mut levels = vec![(1000, false)];
    levels.extend((0..9).map(|index| (1000 + (index + 1) * 4, word >> index & 1 != 0)));
    levels.push((1040, true));
    b.drive(&levels);
    b.at(1042);
    assert_eq!(b.isr() & (RXNE | PE), 0);
    b.at(1043);
    assert_eq!(b.isr() & (RXNE | PE | FE), RXNE | PE);
    assert_eq!(b.read(reg::RDR), 0x155);
}

/// A start bit that reads high at its middle sets NE and is discarded, and the
/// receiver waits for the next.
///
/// RM0444 rev 6 section 34.4.6: "If the start sample is at '1', then the noise
/// error flag (NE) is set, then the start bit is discarded and the receiver
/// waits for a new start bit." Not settled: section 34.7.8 says NE "appears at
/// the same time as the RXNE bit". The model follows section 34.4.6.
#[test]
fn a_start_bit_high_at_its_middle_sets_ne_and_is_discarded() {
    let mut b = bench();
    b.enable(100, BRR_4, RE);
    b.drive(&[(1000, false), (1002, true)]);
    b.at(1003);
    assert_eq!(b.isr() & (NE | RXNE | BUSY), NE);
    b.send(1100, 0x42, true, 4);
    b.at(1139);
    assert_eq!(b.isr() & (NE | RXNE), NE | RXNE);
    assert_eq!(b.read(reg::RDR), 0x42);
    b.set(reg::ICR, NE);
    assert_eq!(b.isr() & NE, 0);
}

/// A glitch in a data bit away from its middle goes unseen, and one at its
/// middle changes the bit. Neither sets NE.
///
/// Data bit 2, the frame's third bit after the start bit, is sampled at
/// 1015 in a frame from 1000, and at 1115 in one from 1100. RM0444 rev 6
/// section 34.4.6: "There is no noise detection for data."
#[test]
fn data_bits_have_no_noise_detection() {
    let mut b = bench();
    b.enable(100, BRR_4, RE);
    b.send(1000, 0xFF, true, 4);
    b.drive(&[(1013, false), (1014, true)]);
    b.at(1050);
    assert_eq!(b.isr() & (RXNE | NE), RXNE);
    assert_eq!(b.read(reg::RDR), 0xFF);
    b.send(1100, 0xFF, true, 4);
    b.drive(&[(1114, false), (1115, true)]);
    b.at(1150);
    assert_eq!(b.isr() & (RXNE | NE), RXNE);
    assert_eq!(b.read(reg::RDR), 0xFB);
}

/// A single sample decides each data bit and the stop bit, in the middle of
/// the bit: a glitch low for 30 cycles changes the bit only if it covers the
/// sample.
///
/// Sources disagree. RM0444 rev 6 section 34.4.6 says "Only a single sample is
/// taken of each of the incoming bits", and also "sampling for 1 stop bit is
/// done on the 8th, 9th and 10th samples". A revision B STM32G071 on a
/// NUCLEO-G071RB, sent 0xFF through PC0's pulls, reads data bit 3 as 0 and sets
/// FE for glitches that begin in these ranges of cycles after the start bit
/// (ENG-1147, 2026-12-24). They end at single samples ⌊9 × LPUARTDIV / 512⌋
/// and ⌊19 × LPUARTDIV / 512⌋ after it: 720 and 1520 for LPUART_BRR 0xA000,
/// 727 and 1536 for 0xA1C0. Three samples 10 cycles apart would make the
/// ranges 20 cycles wide.
#[test]
fn a_single_sample_decides_each_data_bit_and_the_stop_bit() {
    for (brr, bit_3, stop) in
        [(0xA000, [691, 720], [1491, 1520]), (0xA1C0, [698, 727], [1507, 1536])]
    {
        let cases = [
            (bit_3[0] - 1, 0xFF, 0),
            (bit_3[0], 0xF7, 0),
            (bit_3[1], 0xF7, 0),
            (bit_3[1] + 1, 0xFF, 0),
            (stop[0] - 1, 0xFF, 0),
            (stop[0], 0xFF, FE),
            (stop[1], 0xFF, FE),
            (stop[1] + 1, 0xFF, 0),
        ];
        for (glitch, byte, fe) in cases {
            let mut b = bench();
            b.enable(100, brr, RE);
            b.drive(&[(1000, false), (1160, true), (1000 + glitch, false), (1030 + glitch, true)]);
            b.at(3000);
            assert_eq!(b.isr() & (RXNE | FE), RXNE | fe, "{brr:#x} {glitch}");
            assert_eq!(b.read(reg::RDR), byte, "{brr:#x} {glitch}");
        }
    }
}

/// With two stop bits only the second is sampled, so a low first stop bit is
/// no framing error, and the frame is delivered at 1001 + ⌊21 × 4 / 2⌋ =
/// 1043.
///
/// RM0444 rev 6 section 34.4.6: "sampling for the 2 stop bits is done in the
/// middle of the second stop bit. The RXNE and FE flags are set just after
/// this sample", and "The first stop bit is not checked for framing error."
#[test]
fn with_two_stop_bits_only_the_second_is_sampled() {
    let mut b = bench();
    b.at(100).set(reg::CR2, 0b10 << 12);
    b.enable(100, BRR_4, RE);
    b.send(1000, 0x96, false, 4);
    b.at(1042);
    assert_eq!(b.isr() & RXNE, 0);
    b.at(1043);
    assert_eq!(b.isr() & (RXNE | FE), RXNE);
    assert_eq!(b.read(reg::RDR), 0x96);
}

/// A missing stop bit is a framing error.
///
/// RM0444 rev 6 section 34.4.6: "the FE bit is set by hardware; the invalid
/// data is transferred from the Shift register to the LPUART_RDR register."
#[test]
fn a_missing_stop_bit_is_a_framing_error() {
    let mut b = bench();
    b.enable(100, BRR_4, RE);
    b.send(1000, 0x5A, false, 4);
    b.at(1039);
    assert_eq!(b.isr() & (RXNE | FE), RXNE | FE);
    assert_eq!(b.read(reg::RDR), 0x5A);
}

// ---- registers ----

/// The LPUART has no GTPR or RTOR, and the bits of USART_CR1 and USART_ICR
/// for features it lacks are reserved.
///
/// RM0444 rev 6 section 34.7.13, table 204, and sections 34.7.2 and 34.7.9.
#[test]
fn the_lpuart_lacks_the_usarts_guard_time_and_receiver_timeout() {
    let mut b = bench();
    let no_register = |offset| {
        let fault = PeripheralFault::NoModel { register: None, offset };
        Err(in_u1(ComponentFault::Peripheral { peripheral: "LPUART1".into(), fault }))
    };
    assert_eq!(b.mcu.read(LPUART1 + reg::GTPR, Size::Word), no_register(reg::GTPR));
    assert_eq!(b.write(reg::RTOR, 0), no_register(reg::RTOR).map(|_: u32| ()));
    assert_eq!(b.write(reg::CR1, 1 << 15), refused("a reserved bit of LPUART_CR1"));
    // RTOCF, which USART_ICR has.
    assert_eq!(b.write(reg::ICR, 1 << 11), refused("a reserved bit of USART_ICR"));
}

/// A receiver without its clock is a finding, which names the LPUART.
///
/// RM0444 rev 6 section 5.4.15: LPUART1EN is bit 20 of RCC_APBENR1.
#[test]
fn an_lpuart_that_listens_without_its_clock_is_a_finding() {
    let mut b = bench();
    b.mcu.sim.allow(FindingKind::ClockStopped);
    b.at(100).set(reg::BRR, BRR_4).set(reg::CR1, UE | RE);
    b.mcu.write(0x4002_103C, Size::Word, 0).unwrap();
    let findings = b.mcu.sim.findings();
    assert_eq!(findings.len(), 1);
    assert_eq!((findings[0].kind, findings[0].by), (FindingKind::ClockStopped, "an LPUART"));
}
