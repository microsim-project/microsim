//! USART tests against the PY32F030 Reference Manual V1.6 ("RM"), on a whole
//! PY32F030 whose core sleeps while the test reads and writes registers at
//! chosen cycles, as a debugger would.
//!
//! USART1 runs at BRR = 16, the smallest allowed: 16 cycles per bit, one cycle
//! per sample. It sends on PA2 and receives on PA3 (AF1). Expected cycles are
//! worked out by hand from the timing in `usart.rs`. A frame sent from cycle
//! 1000 is first seen low at 1001, which is sample 1 of its start bit.

use microsim_asm::thumb_asm;
use microsim_core::FindingKind;
use microsim_core::peripheral::Size;
use microsim_core::sim::Stop;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::py32f030::{Config, Standalone, device};

const USART1: u32 = 0x4001_3800;
const IRQ_USART1: u32 = 27;
const BIT: u64 = 16;

struct Bench {
    mcu: Standalone,
    /// PA2, USART1_TX.
    tx: NetId,
    /// A sender outside the chip, on PA3 (USART1_RX).
    sender: DriverId,
}

/// A PY32F030 sleeping in a WFI loop, with GPIOA and USART1 clocked and PA2 and
/// PA3 on USART1. The sender holds PA3 high.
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
    for (addr, value) in [
        (0x4002_1034, 1),           // RCC_IOPENR: GPIOA
        (0x4002_1040, 1 << 14),     // RCC_APBENR2: USART1
        (0x5000_0020, 0x1100),      // GPIOA_AFRL: PA2 and PA3 in AF1
        (0x5000_0000, 0xEBFF_FFAF), // GPIOA_MODER: PA2 and PA3 alternate
    ] {
        mcu.write(addr, Size::Word, value).unwrap();
    }
    let (tx, pa3) = (mcu.pad("PA2").unwrap(), mcu.pad("PA3").unwrap());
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

    #[track_caller]
    fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.mcu.write(USART1 + offset, Size::Word, value).unwrap();
        self
    }

    /// The text of the fault that a write raises.
    #[track_caller]
    fn refused(&mut self, offset: u32, value: u32) -> String {
        self.mcu.write(USART1 + offset, Size::Word, value).unwrap_err().to_string()
    }

    fn read(&mut self, offset: u32) -> u32 {
        self.mcu.read(USART1 + offset, Size::Word).unwrap()
    }

    /// USART_SR, whose reading may be the first step of clearing a flag.
    fn sr(&mut self) -> u32 {
        self.read(reg::SR)
    }

    /// Whether USART1's interrupt is requested at `cycle`.
    fn requested(&self, cycle: u64) -> bool {
        self.mcu.chip.io.interrupts(cycle).low() >> IRQ_USART1 & 1 != 0
    }

    /// The changes on PA2 after reset, in cycles.
    fn tx_history(&self) -> Vec<(u64, Level)> {
        let clock = self.mcu.chip.clock();
        let history = self.mcu.nets().history(self.tx).iter().skip(1);
        history.map(|&(time, level)| (clock.edge_at_or_after(time), level)).collect()
    }

    /// Put a frame on PA3 from cycle `start`: a start bit, the low `bits` bits
    /// of `data` and a stop bit, high unless `stop` is false. The line is high
    /// after it.
    fn send(&mut self, start: u64, data: u16, bits: u64, stop: bool) {
        let mut levels = vec![false];
        levels.extend((0..bits).map(|index| data >> index & 1 != 0));
        levels.extend([stop, true]);
        for (index, high) in levels.into_iter().enumerate() {
            let time = self.mcu.time_of_cycle(start + index as u64 * BIT);
            self.mcu.driver_schedule(
                self.sender,
                if high { Drive::High } else { Drive::Low },
                time,
            );
        }
    }

    /// A pulse on PA3, low and then high again.
    fn low(&mut self, from: u64, to: u64) {
        let [from, to] = [from, to].map(|cycle| self.mcu.time_of_cycle(cycle));
        self.mcu.driver_schedule(self.sender, Drive::Low, from);
        self.mcu.driver_schedule(self.sender, Drive::High, to);
    }

    /// BRR = 16 and then UE with `cr1`, at `cycle`.
    fn enable(&mut self, cycle: u64, cr1: u32) -> &mut Self {
        self.at(cycle).set(reg::BRR, 16).set(reg::CR1, UE | cr1)
    }
}

/// The edges on TX of a frame from cycle `start` that carries `bits` bits.
fn frame(start: u64, data: u16, bits: u64) -> Vec<(u64, Level)> {
    let mut edges = vec![(start, Level::Low)];
    for index in 0..=bits {
        let high = index == bits || data >> index & 1 != 0;
        let level = if high { Level::High } else { Level::Low };
        if edges.last().unwrap().1 != level {
            edges.push((start + (index + 1) * BIT, level));
        }
    }
    edges
}

// ---- transmitter ----

/// RM section 26.3.2.5: "Setting the TE bit drives the USART to send an idle
/// frame before the first data frame." Section 26.3.2.3: data written meanwhile
/// waits, with TXE clear.
#[test]
fn enabling_the_transmitter_sends_an_idle_frame_first() {
    let mut b = bench();
    b.enable(100, TE);
    assert_eq!(b.sr(), TXE | TC);
    b.at(101).set(reg::DR, 0x55);
    assert_eq!(b.sr() & (TXE | TC), 0);
    // The idle frame is ten bits, from 100 to 260.
    b.at(259);
    assert_eq!(b.sr() & TXE, 0);
    b.at(260);
    assert_eq!(b.sr() & (TXE | TC), TXE);
    b.at(419);
    assert_eq!(b.sr() & TC, 0);
    b.at(420);
    assert_eq!(b.sr() & TC, TC);
    let mut expected = vec![(100, Level::High)];
    expected.extend(frame(260, 0x55, 8));
    assert_eq!(b.tx_history(), expected);
}

/// RM section 26.3.2.5 has an idle frame for "Setting the TE bit". Puya's HAL
/// for the PY32F040 clears and sets it before each transmission by DMA, also
/// just after HAL_UART_Init.
#[test]
fn toggling_te_during_the_idle_frame_starts_another() {
    let mut b = bench();
    b.enable(100, TE);
    b.sr();
    b.at(200).set(reg::CR1, UE).at(210).set(reg::CR1, UE | TE);
    b.set(reg::DR, 0x55).at(369);
    assert_eq!(b.sr() & TXE, 0);
    b.at(700);
    let mut expected = vec![(100, Level::High), (200, Level::Floating), (210, Level::High)];
    expected.extend(frame(370, 0x55, 8));
    assert_eq!(b.tx_history(), expected);
}

/// With data waiting it "will corrupt the data on the TX pin" (RM section
/// 26.3.2.1).
#[test]
fn te_stays_set_during_the_idle_frame_with_data_waiting() {
    let mut b = bench();
    b.enable(100, TE);
    b.set(reg::DR, 0x55).at(200);
    assert!(b.refused(reg::CR1, UE).contains("while it is sending"));
    let mut b = bench();
    b.enable(100, TE);
    b.at(200).set(reg::CR1, UE).at(1000);
    assert_eq!(b.tx_history(), [(100, Level::High), (200, Level::Floating)]);
}

/// RM section 26.3.2.3: "When no transmission is taking place, a write
/// instruction to the USART_DR register places the data in the shift register,
/// the data transmission starts, and the TXE bit is set." The next one "is
/// copied in the shift register at the end of the currently ongoing
/// transmission", and TC is set once "a frame is transmitted (after the stop
/// bit) and the TXE bit is set".
#[test]
fn data_written_while_idle_starts_at_once_and_the_next_follows_it() {
    let mut b = bench();
    b.enable(100, TE);
    b.at(300).sr();
    b.set(reg::DR, 0x41);
    assert_eq!(b.sr() & (TXE | TC), TXE);
    b.at(310).set(reg::DR, 0x42);
    assert_eq!(b.sr() & (TXE | TC), 0);
    b.at(460);
    assert_eq!(b.sr() & (TXE | TC), TXE);
    b.at(620);
    assert_eq!(b.sr() & (TXE | TC), TXE | TC);
    let mut expected = vec![(100, Level::High)];
    expected.extend(frame(300, 0x41, 8));
    expected.extend(frame(460, 0x42, 8));
    assert_eq!(b.tx_history(), expected);
}

/// RM section 26.3.2.3: with TXE set, "the next data can be written in the
/// USART_TDR register without overwriting the previous data". So with TXE
/// clear, it overwrites it.
#[test]
fn data_written_over_waiting_data_replaces_it() {
    let mut b = bench();
    b.enable(100, TE);
    b.at(110).set(reg::DR, 0x41).set(reg::DR, 0x42);
    b.at(600);
    let mut expected = vec![(100, Level::High)];
    expected.extend(frame(260, 0x42, 8));
    assert_eq!(b.tx_history(), expected);
}

/// RM section 26.5.5: STOP = 1 is 2 stop bits. Section 26.3.2.2: "An idle frame
/// transmission will include the stop bits."
#[test]
fn two_stop_bits_make_frames_of_eleven_bits() {
    let mut b = bench();
    b.set(reg::CR2, STOP).enable(100, TE);
    b.sr();
    b.set(reg::DR, 0x00).at(275);
    assert_eq!(b.sr() & TXE, 0);
    b.at(276);
    assert_eq!(b.sr() & TXE, TXE);
    b.at(276 + 175);
    assert_eq!(b.sr() & TC, 0);
    b.at(276 + 176);
    assert_eq!(b.sr() & TC, TC);
}

/// RM table 26-4: M = 1 is "SB—9 bit data—STB".
#[test]
fn with_m_set_nine_bits_are_sent() {
    let mut b = bench();
    b.enable(100, TE | M);
    b.at(300).set(reg::DR, 0x1A5);
    b.at(600);
    let mut expected = vec![(100, Level::High)];
    expected.extend(frame(300, 0x1A5, 9));
    assert_eq!(b.tx_history(), expected);
}

/// RM sections 26.3.7.4 and 26.3.7.5: for 0b0011_0101 "the parity bit will be 0
/// if even parity is selected" and "1 if odd parity is selected". Table 26-4:
/// it is the ninth bit with M = 1, and the eighth with M = 0. Section 26.3.7.6:
/// it takes the place of the most significant bit written.
#[test]
fn the_parity_bit_takes_the_place_of_the_most_significant_bit() {
    for (cr1, written, sent, bits) in [
        (PCE | M, 0x135, 0x035, 9),
        (PCE | PS | M, 0x035, 0x135, 9),
        (PCE, 0xB5, 0x35, 8),
        (PCE | PS, 0x35, 0xB5, 8),
    ] {
        let mut b = bench();
        b.enable(100, TE | cr1);
        b.at(300).set(reg::DR, written);
        b.at(600);
        let mut expected = vec![(100, Level::High)];
        expected.extend(frame(300, sent, bits));
        assert_eq!(b.tx_history(), expected, "{cr1:#x}");
    }
}

/// RM section 26.3.2.3: TC is cleared by "1. Read the USART_SR register once,
/// 2. Write the USART_DR register once", or "by writing '0' to it".
#[test]
fn tc_is_cleared_by_reading_sr_and_writing_dr_or_by_writing_0() {
    let mut b = bench();
    b.enable(100, TE);
    b.at(300).set(reg::DR, 0x55);
    assert_eq!(b.sr() & TC, TC, "SR was not read before the write");
    b.set(reg::DR, 0x55);
    assert_eq!(b.sr() & TC, 0);
    b.at(700).set(reg::SR, !TC);
    assert_eq!(b.sr() & (TXE | TC), TXE);
}

/// RM figure 26-17: TXE with TXEIE and TC with TCIE request the interrupt.
#[test]
fn txe_and_tc_request_the_interrupt_with_their_enables() {
    let mut b = bench();
    b.enable(100, TE);
    assert!(!b.requested(101));
    b.set(reg::CR1, UE | TE | TXEIE);
    assert!(b.requested(101));
    b.set(reg::CR1, UE | TE | TCIE);
    assert!(b.requested(101));
    b.sr();
    b.set(reg::DR, 0).at(420);
    assert!(!b.requested(420), "from the edge after the flag");
    assert!(b.requested(421));
}

/// RM section 26.3: "When the transmitter is disabled, the output pin returns
/// to its I/O port configuration." Section 26.3.2.1: "The TE bit should not be
/// reset during transmission of data."
#[test]
fn disabling_the_transmitter_releases_the_pin_but_not_while_it_sends() {
    let mut b = bench();
    b.enable(100, TE);
    b.at(300).set(reg::DR, 0x55).at(310);
    assert!(b.refused(reg::CR1, UE).contains("while it is sending"));
    let mut b = bench();
    b.enable(100, TE);
    b.at(300).set(reg::CR1, UE);
    b.at(302);
    assert_eq!(b.mcu.nets().level(b.tx), Level::Floating);
}

// ---- receiver ----

/// RM section 26.3.3.2: the data can be read when RXNE is set, and reading
/// USART_DR clears it. Section 26.3.3.8: 1 stop bit is sampled "on the 8th, 9th
/// and 10th samples". Sample 10 of bit 9 is at 1001 + 9 * 16 + 9.
#[test]
fn a_frame_is_received_at_its_stop_bit() {
    let mut b = bench();
    b.enable(100, RE | RXNEIE);
    b.send(1000, 0xA5, 8, true);
    b.at(1153);
    assert_eq!(b.sr() & RXNE, 0);
    b.at(1154);
    assert_eq!(b.sr() & (RXNE | ERRORS), RXNE);
    assert!(!b.requested(1154) && b.requested(1155));
    assert_eq!(b.read(reg::DR), 0xA5);
    assert_eq!(b.sr() & RXNE, 0);
}

/// RM section 26.3.3.8: with 2 stop bits, "The RXNE flag will be set at the end
/// of the first stop bit."
#[test]
fn with_two_stop_bits_a_frame_is_received_at_the_end_of_the_first() {
    let mut b = bench();
    b.set(reg::CR2, STOP).enable(100, RE);
    b.send(1000, 0xA5, 8, true);
    b.at(1160);
    assert_eq!(b.sr() & RXNE, 0);
    b.at(1161);
    assert_eq!(b.sr() & RXNE, RXNE);
}

/// RM table 26-4: M = 1 is "SB—9 bit data—STB". Section 26.5.2: with parity,
/// "the read MSB bit is the received parity bit".
#[test]
fn nine_bits_are_received_with_m_set() {
    let mut b = bench();
    b.enable(100, RE | M);
    b.send(1000, 0x1A5, 9, true);
    b.at(1170);
    assert_eq!(b.read(reg::DR), 0x1A5);
}

/// RM section 26.3.7.6: "If the parity check fails, the PE flag is set", and an
/// interrupt is requested with PEIE. Section 26.5.1, PE: it is cleared by
/// reading USART_SR and then USART_DR.
#[test]
fn a_wrong_parity_bit_sets_pe() {
    // 0x35 has four ones.
    for (cr1, data, wrong) in
        [(0, 0x35, false), (0, 0xB5, true), (PS, 0x35, true), (PS, 0xB5, false)]
    {
        let mut b = bench();
        b.enable(100, RE | PCE | PEIE | cr1);
        b.send(1000, data, 8, true);
        b.at(1154);
        assert_eq!(b.requested(1155), wrong, "{data:#x}");
        assert_eq!(b.sr() & (RXNE | PE), RXNE | if wrong { PE } else { 0 }, "{data:#x}");
        assert_eq!(b.read(reg::DR), u32::from(data));
        assert_eq!(b.sr() & (RXNE | PE), 0);
    }
}

/// RM section 26.3.3.5: on an overrun "The ORE bit is set. The RDR content will
/// not be lost", the interrupt is requested with RXNEIE, and reading USART_SR
/// and then USART_DR resets it.
#[test]
fn a_frame_that_finds_rxne_set_overruns() {
    let mut b = bench();
    b.enable(100, RE | RXNEIE);
    b.send(1000, 0x11, 8, true);
    b.send(1200, 0x22, 8, true);
    b.at(1400);
    assert_eq!(b.sr() & (RXNE | ERRORS), RXNE | ORE);
    assert_eq!(b.read(reg::DR), 0x11);
    assert_eq!(b.sr() & (RXNE | ERRORS), 0);
    assert!(!b.requested(1401));
}

/// RM section 26.3.3.5: an ORE with RXNE = 0 "can also happen when new data is
/// received during the read sequence (between the USART_SR register read access
/// and the USART_DR read access)".
#[test]
fn an_overrun_between_the_reads_of_sr_and_dr_stays() {
    let mut b = bench();
    b.enable(100, RE | RXNEIE);
    b.send(1000, 0x11, 8, true);
    b.send(1200, 0x22, 8, true);
    b.at(1300);
    assert_eq!(b.sr() & (RXNE | ORE), RXNE);
    b.at(1400);
    assert_eq!(b.read(reg::DR), 0x11);
    assert_eq!(b.sr() & (RXNE | ORE), ORE);
    assert!(b.requested(1401));
}

/// RM section 26.3.3.7: "A framing error is detected when the stop bit is not
/// recognized", and the data is transferred all the same. Section 26.3.3.3: a
/// break character is one too.
#[test]
fn a_missing_stop_bit_sets_fe() {
    let mut b = bench();
    b.enable(100, RE);
    b.send(1000, 0x00, 8, false);
    b.at(1200);
    assert_eq!(b.sr() & (RXNE | ERRORS), RXNE | FE);
    assert_eq!(b.read(reg::DR), 0);
    assert_eq!(b.sr() & (RXNE | ERRORS), 0);
}

/// RM section 26.5.1, FE: with "both a frame error and an overload error", the
/// hardware will "only set the ORE flag".
#[test]
fn an_overrun_with_a_missing_stop_bit_sets_only_ore() {
    let mut b = bench();
    b.enable(100, RE);
    b.send(1000, 0x11, 8, true);
    b.send(1200, 0x22, 8, false);
    b.at(1400);
    assert_eq!(b.sr() & (RXNE | ERRORS), RXNE | ORE);
}

/// RM table 26-1: samples 101 are a 1 that is "Not Valid", with NE set.
///
/// The low cycle at 1128 falls on sample 9 of bit 7, 1001 + 7 * 16 + 8.
#[test]
fn a_sample_out_of_step_sets_ne() {
    let mut b = bench();
    b.enable(100, RE);
    b.send(1000, 0xFF, 8, true);
    b.low(1120, 1121);
    b.at(1200);
    assert_eq!(b.sr() & (RXNE | ERRORS), RXNE | NE);
    assert_eq!(b.read(reg::DR), 0xFF);
    assert_eq!(b.sr() & (RXNE | ERRORS), 0);
}

/// RM section 26.3.3.1: a start bit needs two of samples 3, 5 and 7 and two of
/// 8, 9 and 10 at 0. Otherwise "the receiver will return to the idle state".
#[test]
fn a_short_pulse_is_not_a_start_bit() {
    let mut b = bench();
    b.enable(100, RE);
    // Low for samples 1 to 7.
    b.low(1000, 1007);
    b.send(1100, 0x5A, 8, true);
    b.at(1300);
    assert_eq!(b.sr() & (RXNE | ERRORS), RXNE);
    assert_eq!(b.read(reg::DR), 0x5A);
}

/// RM section 26.3.3.2: "If the RE bit is cleared on reception, the reception
/// of the current byte is lost."
#[test]
fn disabling_the_receiver_loses_the_frame() {
    let mut b = bench();
    b.enable(100, RE);
    b.send(1000, 0x5A, 8, true);
    b.at(1050).set(reg::CR1, UE);
    b.at(1300);
    assert_eq!(b.sr() & RXNE, 0);
}

/// A receiver on a line that nobody drives reads noise on hardware.
#[test]
fn a_line_released_during_a_frame_is_a_finding() {
    let mut b = bench();
    b.enable(100, RE);
    b.low(1000, 2000);
    let time = b.mcu.time_of_cycle(1040);
    b.mcu.driver_schedule(b.sender, Drive::HighZ, time);
    b.mcu.sim.allow(FindingKind::FloatingInput);
    b.at(1200);
    assert!(!b.mcu.sim.findings().is_empty());
}

// ---- registers and clocks ----

/// RM section 26.5.1: RXNE is RC_W0. The HAL clears a flag by writing the
/// complement, which sets ABRRQ as well.
#[test]
fn writing_0_to_rxne_clears_it() {
    let mut b = bench();
    b.enable(100, RE);
    b.send(1000, 0x5A, 8, true);
    b.at(1200).set(reg::SR, !RXNE);
    assert_eq!(b.sr(), TXE | TC);
}

/// RM section 26.3.4: "Tx / Rx baud = fCK / (16 * USARTDIV)", with USARTDIV =
/// 27.75 for USART_BRR = 0x1BC. PCLK is half of HCLK here, so a bit lasts 2 *
/// 16 * 27.75 = 888 cycles.
#[test]
fn a_bit_lasts_brr_cycles_of_pclk() {
    let mut b = bench();
    b.mcu.write(0x4002_1008, Size::Word, 0b100 << 12).unwrap(); // PPRE: 2
    b.set(reg::BRR, 0x1BC).set(reg::CR1, UE | TE).set(reg::DR, 0x55);
    b.at(20 * 888);
    let edges = b.tx_history();
    let low = edges.iter().position(|&(_, level)| level == Level::Low).unwrap();
    assert_eq!(edges[low + 1].0 - edges[low].0, 888);
}

/// RM section 26.3.4: "do not change the value of the baud rate register while
/// communication is in progress".
#[test]
fn the_baud_rate_and_the_format_change_only_between_frames() {
    let mut b = bench();
    b.enable(100, TE);
    for (offset, value) in [(reg::BRR, 32), (reg::CR1, UE | TE | M), (reg::CR2, STOP)] {
        assert!(b.refused(offset, value).contains("while one is under way"), "{offset:#x}");
    }
    let mut b = bench();
    b.enable(100, TE);
    b.at(300).set(reg::BRR, 32).set(reg::CR2, STOP).set(reg::CR1, UE | TE | M);
}

/// RM section 26.3.10.3 and figure 26-17: with DMAR, EIE gives FE, NE and ORE
/// an interrupt. The frame sets RXNE all the same.
#[test]
fn with_dmar_an_error_requests_the_interrupt() {
    for (cr3, requested) in [(EIE, false), (DMAR, false), (EIE | DMAR, true)] {
        let mut b = bench();
        b.set(reg::CR3, cr3).enable(100, RE);
        b.send(1000, 0xFF, 8, false);
        b.at(1200);
        assert_eq!(b.requested(1200), requested, "{cr3:#x}");
        assert_eq!(b.sr() & (RXNE | FE), RXNE | FE);
    }
}

/// RM section 26.3.1: "An Idle character is interpreted as an entire frame of
/// '1's". Section 26.5.1: IDLE is set when the line is idle, and reading
/// USART_SR and then USART_DR clears it. RM0490 rev 6 section 26.8.9, of ST's
/// USART: "The IDLE bit is not set again until the RXFNE bit has been set".
#[test]
fn idle_is_set_once_after_a_frame_of_high_that_follows_a_character() {
    let mut b = bench();
    b.enable(100, RE | IDLEIE);
    // The line is idle, but no character came before.
    assert_eq!(b.at(1000).sr() & IDLE, 0);
    b.send(1000, 0x41, 8, true);
    // The character ends at 1160, and ten bits later the idle frame.
    assert_eq!(b.at(1319).sr() & (IDLE | RXNE), RXNE);
    assert_eq!(b.at(1320).sr() & (IDLE | RXNE), IDLE | RXNE);
    assert!(!b.requested(1320));
    assert!(b.requested(1321));
    b.read(reg::DR);
    assert_eq!(b.sr() & IDLE, 0);
    assert_eq!(b.at(3000).sr() & IDLE, 0);
    b.send(3000, 0x42, 8, true);
    assert_eq!(b.at(3319).sr() & IDLE, 0);
    assert_eq!(b.at(3320).sr() & IDLE, IDLE);
}

/// RM section 26.3.1: the number of ones of an idle frame "includes the number
/// of stop bits", so a gap that is a cycle shorter is no idle frame, and one of
/// ten bits is, with a character right after it.
#[test]
fn idle_needs_a_whole_frame_of_high_between_two_characters() {
    for (gap, idle) in [(10 * BIT - 1, 0), (10 * BIT, IDLE)] {
        let mut b = bench();
        b.enable(100, RE);
        b.send(1000, 0x41, 8, true);
        b.at(1160 + gap / 2).read(reg::DR);
        b.send(1160 + gap, 0x42, 8, true);
        b.at(1160 + gap + 9 * BIT + 11);
        assert_eq!(b.sr() & (IDLE | RXNE), idle | RXNE, "a gap of {gap}");
    }
}

/// A break ends with the line going high, from where an idle frame counts.
#[test]
fn a_line_that_stays_low_is_not_idle() {
    let mut b = bench();
    b.enable(100, RE);
    b.low(1000, 2000);
    assert_eq!(b.at(2159).sr() & (IDLE | FE), FE);
    assert_eq!(b.at(2160).sr() & (IDLE | FE), IDLE | FE);
}

// ---- flow control ----

/// The bench with CTS on PA0, which the returned driver holds high, and RTS on
/// PA1 (AF1).
fn flow_bench() -> (Bench, DriverId) {
    let mut b = bench();
    let pa0 = b.mcu.pad("PA0").unwrap();
    let peer = b.mcu.sim.component_add("peer", None);
    b.mcu.sim.rails_set(peer, b.mcu.rails);
    let cts = b.mcu.nets_mut().driver_add(pa0, peer, Electrical::PLACEHOLDER);
    b.mcu.drive(cts, Drive::High);
    b.mcu.write(0x5000_0020, Size::Word, 0x1111).unwrap(); // GPIOA_AFRL
    b.mcu.write(0x5000_0000, Size::Word, 0xEBFF_FFAA).unwrap(); // GPIOA_MODER
    (b, cts)
}

/// RM section 26.3.11.2: "If nCTS is valid (pulled to a low level), the next
/// data is sent ..., otherwise the next frame of data is not sent. If the nCTS
/// is invalidated during transmission, the transmission stops after the current
/// transmission is completed."
#[test]
fn with_ctse_a_frame_starts_only_while_cts_is_low() {
    let (mut b, cts) = flow_bench();
    b.set(reg::CR3, CTSE);
    b.enable(100, TE);
    b.at(300).set(reg::DR, 0x41);
    assert_eq!(b.at(500).sr() & (TXE | TC), TC, "the data waits");
    b.mcu.drive(cts, Drive::Low);
    b.at(510).set(reg::DR, 0x42);
    // CTS goes high in the first frame.
    b.mcu.drive(cts, Drive::High);
    assert_eq!(b.at(900).sr() & TXE, 0);
    b.mcu.drive(cts, Drive::Low);
    b.at(1100);
    let mut expected = vec![(100, Level::High)];
    expected.extend(frame(500, 0x41, 8));
    expected.extend(frame(900, 0x42, 8));
    assert_eq!(b.tx_history(), expected);
}

/// RM section 26.3.11.2: "When CTSE = 1, as long as the nCTS input changes
/// state, the hardware automatically sets the CTSIF status bit", and CTSIE
/// makes it an interrupt. Section 26.5.1: "Software writes 0 to clear".
#[test]
fn a_change_of_cts_sets_its_flag_with_ctse() {
    let (mut b, cts) = flow_bench();
    b.enable(100, 0);
    b.mcu.drive(cts, Drive::Low);
    assert_eq!(b.at(200).sr() & CTS, 0, "without CTSE");
    b.set(reg::CR3, CTSE | CTSIE);
    assert_eq!(b.at(300).sr() & CTS, 0);
    for level in [Drive::High, Drive::Low] {
        b.mcu.drive(cts, level);
        let now = b.mcu.cycles();
        assert_eq!(b.at(now + 10).sr() & CTS, CTS);
        assert!(b.requested(now + 10));
        b.set(reg::SR, !CTS);
        assert_eq!(b.sr() & CTS, 0);
        assert!(!b.requested(now + 10));
    }
}

/// Nothing says whether data goes out while CTS floats.
#[test]
fn a_cts_that_floats_is_a_finding() {
    let (mut b, cts) = flow_bench();
    b.mcu.drive(cts, Drive::HighZ);
    b.set(reg::CR3, CTSE);
    b.enable(100, TE);
    b.set(reg::DR, 0x41);
    let time = b.mcu.time_of_cycle(400);
    assert!(b.mcu.advance_to(time).unwrap_err().to_string().contains("a USART's CTS"));
}

/// RM section 26.3.11.1: "nRTS becomes active (connected low) as soon as the
/// USART receiver is ready to receive new data. When data arrives in the
/// receive register, nRTS is released". Figure 26-15: it goes low again as the
/// data is read.
#[test]
fn with_rtse_rts_is_low_while_the_receiver_can_take_data() {
    let (mut b, _) = flow_bench();
    let pa1 = b.mcu.pad("PA1").unwrap();
    b.set(reg::CR3, RTSE);
    let rts = |b: &Bench| b.mcu.nets().level(pa1);
    assert_eq!(rts(&b), Level::Floating);
    b.enable(100, 0);
    assert_eq!(rts(b.at(110)), Level::High);
    b.set(reg::CR1, UE | RE);
    assert_eq!(rts(b.at(120)), Level::Low);
    b.send(1000, 0x41, 8, true);
    // RXNE, at sample 10 of the stop bit.
    assert_eq!((b.at(1153).sr() & RXNE, rts(&b)), (0, Level::Low));
    assert_eq!((b.at(1155).sr() & RXNE, rts(&b)), (RXNE, Level::High));
    b.at(1500).read(reg::DR);
    assert_eq!(rts(b.at(1501)), Level::Low);
}

// ---- break ----

/// RM section 26.3.1: a break is "'0's for a frame period (including the stop
/// bit period...). At the end of the break frame, the transmitter inserts 1 or
/// 2 stop bits." Section 26.3.2.4: it goes out "after completing the current
/// character transmission", and the hardware resets SBK.
#[test]
fn a_break_is_a_frame_of_low_after_the_current_frame() {
    for (cr1, cr2, low, stop) in [(0, 0, 10, 1), (M, 0, 11, 1), (0, STOP, 11, 2)] {
        let mut b = bench();
        b.set(reg::CR2, cr2).enable(100, TE | cr1);
        b.at(400).set(reg::DR, 0xFF);
        b.at(410).set(reg::CR1, UE | TE | cr1 | SBK);
        // The frame lasts as long as the break.
        let start = 400 + low * BIT;
        let end = start + (low + stop) * BIT;
        assert_eq!(b.at(end - 1).read(reg::CR1) & SBK, SBK);
        assert_eq!(b.sr() & TC, TC, "of the frame before");
        assert_eq!(b.at(end).read(reg::CR1) & SBK, 0);
        b.at(end + 500);
        let edges = b.tx_history().split_off(3);
        // With M, the ninth bit of 0xFF is low.
        let edges = &edges[if cr1 == M { 2 } else { 0 }..];
        assert_eq!(edges, [(start, Level::Low), (start + low * BIT, Level::High)]);
    }
}

/// RM0490 rev 6 section 26.8.8, of ST's USART: to send a break after the data
/// that waits, "the software must wait for the TXE flag assertion before
/// setting the SBKRQ bit".
#[test]
fn a_break_goes_before_data_that_waits() {
    let mut b = bench();
    b.enable(100, TE);
    b.at(300).set(reg::DR, 0x41).set(reg::CR1, UE | TE | SBK);
    b.at(310).set(reg::DR, 0x42);
    b.at(1000);
    let mut expected = vec![(100, Level::High)];
    expected.extend(frame(300, 0x41, 8));
    expected.extend([(460, Level::Low), (620, Level::High)]);
    expected.extend(frame(636, 0x42, 8));
    assert_eq!(b.tx_history(), expected);
}

/// RM section 26.3.2.4: "If software resets the SBK bit before starting to
/// transmit the break frame, the break symbol will not be sent."
#[test]
fn a_break_can_be_called_off_before_it_starts() {
    let mut b = bench();
    b.enable(100, TE);
    b.at(300).set(reg::DR, 0x41).set(reg::CR1, UE | TE | SBK);
    b.at(400).set(reg::CR1, UE | TE);
    b.at(1000);
    let mut expected = vec![(100, Level::High)];
    expected.extend(frame(300, 0x41, 8));
    assert_eq!(b.tx_history(), expected);
}

// ---- mute mode ----

/// RM section 26.3.7.1: "It wakes up when an Idle frame is detected. Then the
/// RWU bit is cleared by hardware but the IDLE bit is not set". Section 26.3.7:
/// in mute mode "None of the reception status bits can be set."
#[test]
fn an_idle_line_ends_mute_mode_with_wake_clear() {
    let mut b = bench();
    b.enable(100, RE);
    b.send(200, 0x41, 8, true);
    // After the idle line that follows it, which would end mute mode at once.
    assert_eq!(b.at(550).sr() & IDLE, IDLE);
    b.read(reg::DR);
    b.set(reg::CR1, UE | RE | RWU);
    // A character without a stop bit.
    b.send(600, 0x42, 8, false);
    b.send(760 + BIT, 0x43, 8, true);
    assert_eq!(b.at(1000).sr() & (RXNE | ERRORS), 0);
    // The last character ends at 936.
    assert_eq!(b.at(1095).read(reg::CR1) & RWU, RWU);
    assert_eq!(b.at(1096).read(reg::CR1) & RWU, 0);
    assert_eq!(b.sr() & IDLE, 0);
    b.send(1200, 0x44, 8, true);
    assert_eq!(b.at(1400).sr() & (RXNE | ERRORS), RXNE);
    assert_eq!(b.read(reg::DR), 0x44);
}

/// RM section 26.3.7.2: a byte is an address "if their MSB is a '1'", which is
/// compared in the "4 LSBs" with ADD. A match clears RWU, and "The RXNE bit
/// will be set when this matching address byte is received". Another sets RWU.
/// Section 26.3.7.3: the parity bit does not count as the MSB.
#[test]
fn an_address_starts_and_ends_mute_mode_with_wake_set() {
    // The address mark for 8 bits, 9 bits, and 9 with even parity.
    for (cr1, bits, mark) in [(0, 8, 0x80), (M, 9, 0x100), (M | PCE, 9, 0x80)] {
        let mut b = bench();
        b.set(reg::CR2, 0x3).enable(100, RE | WAKE | RWU | cr1);
        let mut start = 200;
        let mut hears = |b: &mut Bench, data: u16| {
            let odd = data.count_ones() & 1 != 0;
            let data = if cr1 & PCE != 0 && odd { data | 0x100 } else { data };
            b.send(start, data, bits, true);
            start += 300;
            let received = b.at(start - 1).sr() & (RXNE | ERRORS | IDLE);
            let muted = b.read(reg::CR1) & RWU != 0;
            assert!(received == 0 || b.read(reg::DR) == u32::from(data));
            (received & !IDLE, muted)
        };
        assert_eq!(hears(&mut b, 0x03), (0, true), "data");
        assert_eq!(hears(&mut b, mark | 0x02), (0, true), "another's address");
        assert_eq!(hears(&mut b, mark | 0x03), (RXNE, false), "its address");
        assert_eq!(hears(&mut b, 0x07), (RXNE, false), "its data");
        assert_eq!(hears(&mut b, mark | 0x02), (0, true), "another's address");
        assert_eq!(hears(&mut b, 0x07), (0, true), "another's data");
    }
}

/// RM section 26.3.7.2: "When the receive buffer contains no data (RXNE = 0 in
/// USART_SR), the RWU bit can be written to 0 or 1. Otherwise, the write
/// operation is ignored."
#[test]
fn rwu_keeps_its_value_while_rxne_is_set_with_wake() {
    let mut b = bench();
    b.enable(100, RE | WAKE);
    b.send(200, 0x41, 8, true);
    b.at(400).set(reg::CR1, UE | RE | WAKE | RWU);
    assert_eq!(b.read(reg::CR1) & RWU, 0);
    b.read(reg::DR);
    b.set(reg::CR1, UE | RE | WAKE | RWU);
    assert_eq!(b.read(reg::CR1) & RWU, RWU);
}

// ---- half-duplex ----

/// The bench in half-duplex mode, with PA2 an open-drain output, and a driver
/// on it, which the board also pulls up if `pulled`.
fn half_duplex(pulled: bool) -> (Bench, DriverId) {
    let mut b = bench();
    let peer = b.mcu.sim.component_add("peer", None);
    b.mcu.sim.rails_set(peer, b.mcu.rails);
    let tx = b.tx;
    let [pull, line] =
        [0; 2].map(|_| b.mcu.nets_mut().driver_add(tx, peer, Electrical::PLACEHOLDER));
    if pulled {
        b.mcu.drive(pull, Drive::PullUp);
    }
    b.mcu.write(0x5000_0004, Size::Word, 1 << 2).unwrap(); // GPIOA_OTYPER
    b.set(reg::CR3, HDSEL);
    (b, line)
}

/// RM section 26.3.9: "The TX pin is always released when no data is
/// transmitted." PA2 in push-pull mode, to tell a high level from a release.
#[test]
fn in_half_duplex_mode_tx_is_released_between_frames() {
    let mut b = bench();
    b.set(reg::CR3, HDSEL);
    b.enable(100, TE);
    b.at(300).set(reg::DR, 0x41);
    b.at(700);
    let mut expected = frame(300, 0x41, 8);
    expected.push((460, Level::Floating));
    assert_eq!(b.tx_history(), expected);
}

/// RM section 26.3.9: "the TX and RX lines are internally connected", and "The
/// RX pin is no longer used". So the receiver hears the transmitter too, unless
/// software clears RE.
#[test]
fn in_half_duplex_mode_the_receiver_listens_to_the_pin_of_tx() {
    let (mut b, line) = half_duplex(true);
    b.enable(100, TE | RE);
    // A frame on PA3 is not received.
    b.send(300, 0x55, 8, true);
    assert_eq!(b.at(500).sr() & RXNE, 0);
    b.set(reg::DR, 0x41);
    assert_eq!(b.at(700).sr() & (RXNE | ERRORS), RXNE);
    assert_eq!(b.read(reg::DR), 0x41);
    // The other end of the line answers.
    b.sender = line;
    b.send(1000, 0x42, 8, true);
    assert_eq!(b.at(1200).sr() & (RXNE | ERRORS), RXNE);
    assert_eq!(b.read(reg::DR), 0x42);
    b.set(reg::CR1, UE | TE);
    b.mcu.drive(line, Drive::HighZ);
    b.at(1300).set(reg::DR, 0x43);
    assert_eq!(b.at(1500).sr() & RXNE, 0);
}

/// RM section 26.3.9: the line needs "an external pull-up".
#[test]
fn a_half_duplex_line_without_a_pull_up_is_a_finding() {
    let (mut b, line) = half_duplex(false);
    b.enable(100, RE);
    b.mcu.drive(line, Drive::Low);
    let time = b.mcu.time_of_cycle(400);
    let text = b.mcu.advance_to(time).unwrap_err().to_string();
    assert!(text.contains("a USART receiver"), "{text}");
}

/// RM section 26.4 and the register descriptions: what has no model is refused
/// by name.
#[test]
fn what_is_not_modelled_is_refused() {
    for (offset, value, what) in [
        (reg::CR1, SBK, "SBK"),
        (reg::CR1, RWU, "RWU"),
        (reg::CR1, 1 << 15, "reserved"),
        (reg::CR2, 1 << 12, "reserved"),
        (reg::CR3, 1 << 14, "ABRMOD"),
        (reg::DR, 0, "transmitter is disabled"),
        (reg::CR1, UE | TE, "USARTDIV below 1"),
    ] {
        let text = bench().refused(offset, value);
        assert!(text.contains("USART1") && text.contains(what), "{text}");
    }
}

/// RM section 8.6.16: USART1EN gates its clock.
#[test]
fn a_usart_without_its_clock_is_a_fault() {
    let mut b = bench();
    b.mcu.write(0x4002_1040, Size::Word, 0).unwrap();
    assert!(b.refused(reg::BRR, 16).contains("clock disabled"));
    assert!(b.refused(reg::CR1, UE).contains("clock disabled"));
}

/// No document says what a register does without its clock. `HAL_UART_DeInit`
/// of Puya's HAL 1.5.0 clears the control registers, whether or not the clock
/// has ever been on.
#[test]
fn control_registers_at_0_read_as_0_without_the_clock() {
    let mut b = bench();
    b.mcu.write(0x4002_1040, Size::Word, 0).unwrap();
    for register in [reg::CR1, reg::CR2, reg::CR3] {
        assert_eq!(b.read(register), 0);
        b.set(register, 0);
    }
}

/// RM section 11.3.4: a byte write "will be converted to an APB word write
/// operation" with the byte in every lane.
#[test]
fn a_byte_written_to_dr_is_sent() {
    let mut b = bench();
    b.enable(100, TE).at(300);
    b.mcu.write(USART1 + reg::DR, Size::Byte, 0x41).unwrap();
    b.at(600);
    let mut expected = vec![(100, Level::High)];
    expected.extend(frame(300, 0x41, 8));
    assert_eq!(b.tx_history(), expected);
}

mod f031;
mod f032;
mod f040;
mod gate;
mod l090;
mod modes;
