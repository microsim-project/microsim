//! Tests of the STM32F411's USART against RM0383 rev 4 chapter 19 and its
//! errata, ES0287 rev 6, on a whole chip whose core sleeps while the test reads
//! and writes registers at chosen cycles, as a debugger would. The PY32's tests
//! have what the two series share in more detail.
//!
//! USART2 runs at BRR = 16, the smallest allowed: 16 cycles per bit, one cycle
//! per sample. It sends on PA2 and receives on PA3 (AF7). A frame sent from
//! cycle 1000 is first seen low at 1001, which is sample 1 of its start bit.

use microsim_asm::thumb_asm;
use microsim_core::sim::Stop;
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::stm32f411::{Config, Standalone, device};
use crate::testing::boot0_low;

const USART1: u32 = 0x4001_1000;
const USART2: u32 = 0x4000_4400;
const RCC_CFGR: u32 = 0x4002_3808;
const RCC_AHB1ENR: u32 = 0x4002_3830;
const RCC_APB1ENR: u32 = 0x4002_3840;
const RCC_APB2ENR: u32 = 0x4002_3844;
const GPIOA_MODER: u32 = 0x4002_0000;
const GPIOA_AFRL: u32 = 0x4002_0020;
const GPIOA_AFRH: u32 = 0x4002_0024;

/// The vectors of USART1 and USART2, RM0383 rev 4 table 37.
const IRQ_USART1: u32 = 37;
const IRQ_USART2: u32 = 38;
const BIT: u64 = 16;

struct Bench {
    mcu: Standalone,
    /// The USART under test, and its TX.
    usart: u32,
    tx: NetId,
    /// A sender outside the chip, on PA3 (USART2_RX).
    sender: DriverId,
}

/// The F411 sleeping in a WFI loop, with port A, USART1 and USART2 clocked, and
/// PA0 to PA4 on USART2 as CTS, RTS, TX, RX and CK. The sender holds PA3 high.
fn bench() -> Bench {
    let mut mcu = boot0_low(Config::new(device()).skip_start_up()).unwrap();
    let elf = thumb_asm!(
        cpu = "cortex-m4",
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
        (RCC_AHB1ENR, 1),
        (RCC_APB1ENR, 1 << 17),
        (RCC_APB2ENR, 1 << 4),
        (GPIOA_AFRL, 0x7_7777),
        // USART1_TX on PA9.
        (GPIOA_AFRH, 0x70),
        (GPIOA_MODER, 0xA808_02AA),
    ] {
        mcu.write(addr, Size::Word, value).unwrap();
    }
    let tx = mcu.pad("PA2").unwrap();
    let sender = driver(&mut mcu, "PA3", Drive::High);
    Bench { mcu, usart: USART2, tx, sender }
}

/// A driver of a part outside the chip on `pin`, which drives `drive`.
fn driver(mcu: &mut Standalone, pin: &str, drive: Drive) -> DriverId {
    let part = mcu.sim.component_add("part", None);
    mcu.sim.rails_set(part, mcu.rails);
    let net = mcu.pad(pin).unwrap();
    let driver = mcu.nets_mut().driver_add(net, part, Electrical::PLACEHOLDER);
    mcu.drive(driver, drive);
    driver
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
        self.mcu.write(self.usart + offset, Size::Word, value).unwrap();
        self
    }

    /// The text of the fault that a write raises.
    #[track_caller]
    fn refused(&mut self, offset: u32, value: u32) -> String {
        self.mcu.write(self.usart + offset, Size::Word, value).unwrap_err().to_string()
    }

    fn read(&mut self, offset: u32) -> u32 {
        self.mcu.read(self.usart + offset, Size::Word).unwrap()
    }

    fn sr(&mut self) -> u32 {
        self.read(reg::SR)
    }

    /// BRR = 16 and then UE with `cr1`, at `cycle`.
    fn enable(&mut self, cycle: u64, cr1: u32) -> &mut Self {
        self.at(cycle).set(reg::BRR, 16).set(reg::CR1, UE | cr1)
    }

    /// Whether interrupt `irq` is requested at `cycle`.
    fn requested(&self, irq: u32, cycle: u64) -> bool {
        self.mcu.chip.io.interrupts(cycle).low() >> irq & 1 != 0
    }

    /// The level of `pin` now.
    fn level(&self, pin: &str) -> Level {
        self.mcu.nets().level(self.mcu.pad(pin).unwrap())
    }

    /// The changes on TX after cycle 200, in cycles.
    fn sent(&self) -> Vec<(u64, Level)> {
        self.changes(self.tx)
    }

    fn changes(&self, net: NetId) -> Vec<(u64, Level)> {
        let clock = self.mcu.chip.clock();
        let history = self.mcu.nets().history(net).iter();
        history
            .map(|&(time, level)| (clock.edge_at_or_after(time), level))
            .filter(|&(cycle, _)| cycle > 200)
            .collect()
    }

    /// Put a frame on PA3 from cycle `start`: a start bit, the low `bits` bits
    /// of `data` and a stop bit, high unless `stop` is false.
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

    /// PA3 high within a bit that is low.
    fn high(&mut self, from: u64, to: u64) {
        let [from, to] = [from, to].map(|cycle| self.mcu.time_of_cycle(cycle));
        self.mcu.driver_schedule(self.sender, Drive::High, from);
        self.mcu.driver_schedule(self.sender, Drive::Low, to);
    }

    /// A pulse on PA3, low and then high again.
    fn low(&mut self, from: u64, to: u64) {
        let [from, to] = [from, to].map(|cycle| self.mcu.time_of_cycle(cycle));
        self.mcu.driver_schedule(self.sender, Drive::Low, from);
        self.mcu.driver_schedule(self.sender, Drive::High, to);
    }
}

/// The edges on TX of a frame from cycle `start` that carries `bits` bits of
/// `bit` cycles.
fn frame(start: u64, data: u16, bits: u64, bit: u64) -> Vec<(u64, Level)> {
    let mut edges = vec![(start, Level::Low)];
    for index in 0..=bits {
        let high = index == bits || data >> index & 1 != 0;
        let level = if high { Level::High } else { Level::Low };
        if edges.last().unwrap().1 != level {
            edges.push((start + (index + 1) * bit, level));
        }
    }
    edges
}

/// Sections 19.6.3 to 19.6.7: the registers but USART_SR and USART_DR reset to
/// 0. Section 19.6.1 gives USART_SR 0x00C0_0000, and TXE and TC as its bits 7
/// and 6, the bits above 9 being reserved.
#[test]
fn the_registers_reset_with_txe_and_tc_set() {
    let mut b = bench();
    assert_eq!(b.sr(), TXE | TC);
    for offset in [reg::BRR, reg::CR1, reg::CR2, reg::CR3, reg::GTPR] {
        assert_eq!(b.read(offset), 0, "{offset:#x}");
    }
}

/// Section 19.6.4: "When TE is set, there is a 1 bit-time delay before the
/// transmission starts." Section 19.3.2: "An idle frame is sent after the TE
/// bit is enabled", which has the 10 bits of a frame. Data that waits follows
/// it.
#[test]
fn the_first_frame_starts_eleven_bits_after_te() {
    let mut b = bench();
    b.enable(100, TE).set(reg::DR, 0x41);
    assert_eq!(b.at(275).sr() & TXE, 0);
    b.at(500);
    assert_eq!(b.sent(), frame(100 + 11 * BIT, 0x41, 8, BIT));
}

/// Section 19.3.2: data written while nothing is sent goes "directly in the
/// shift register", and data written during a frame follows it. TC is set after
/// the last. TCIE and TXEIE request vector 38, USART2's.
#[test]
fn frames_follow_each_other_and_the_last_sets_tc() {
    let mut b = bench();
    b.enable(100, TE).at(300);
    b.sr();
    b.set(reg::DR, 0x41);
    assert_eq!(b.sr() & (TXE | TC), TXE);
    b.set(reg::DR, 0x7E).set(reg::CR1, UE | TE | TCIE);
    assert_eq!(b.at(619).sr() & (TXE | TC), TXE);
    assert!(!b.requested(IRQ_USART2, 619));
    assert_eq!(b.at(620).sr() & (TXE | TC), TXE | TC);
    assert!(b.requested(IRQ_USART2, 621));
    let mut expected = frame(300, 0x41, 8, BIT);
    expected.extend(frame(460, 0x7E, 8, BIT));
    assert_eq!(b.sent(), expected);
}

/// Table 85: 9 bits with M, and with PCE the parity bit in place of the most
/// significant. Section 19.3.7: 0x35 has "4 bits set => parity bit is 0 if even
/// parity is selected" and 1 if odd.
#[test]
fn a_frame_has_nine_bits_and_parity_as_cr1_says() {
    for (cr1, data, sent, bits) in [
        (M, 0x135, 0x135, 9),
        (M | PCE, 0x135, 0x035, 9),
        (M | PCE | PS, 0x035, 0x135, 9),
        (PCE, 0xB5, 0x35, 8),
    ] {
        let mut b = bench();
        b.enable(100, TE | cr1).at(300).set(reg::DR, data).at(600);
        assert_eq!(b.sent(), frame(300, sent, bits, BIT), "{cr1:#x}");
    }
}

/// Section 19.3.4, equation 1: a bit lasts 8 x (2 - OVER8) x USARTDIV periods
/// of fCK. Its examples: USART_BRR 0x1BC is 27.75, and with OVER8 0x1B6 is
/// 27.75 too.
#[test]
fn a_bit_lasts_as_equation_1_has_it() {
    for (brr, cr1, bit) in [(0x1BC, 0, 444), (0x1B6, OVER8, 222), (0x10, OVER8, 8)] {
        let mut b = bench();
        b.at(100).set(reg::BRR, brr).set(reg::CR1, UE | TE | cr1);
        b.at(6000).set(reg::DR, 0x55).at(11_000);
        assert_eq!(b.sent(), frame(6000, 0x55, 8, bit), "{brr:#x}");
    }
}

/// Table 1 has USART1 on APB2 and USART2 on APB1, and section 6.3.3 gives each
/// bus a prescaler. PCLK1 is HCLK / 2 here, and PCLK2 HCLK / 4.
#[test]
fn each_usart_counts_the_pclk_of_its_bus() {
    for (usart, pin, bit) in [(USART1, "PA9", 64), (USART2, "PA2", 32)] {
        let mut b = bench();
        b.mcu.write(RCC_CFGR, Size::Word, 0b101 << 13 | 0b100 << 10).unwrap();
        (b.usart, b.tx) = (usart, b.mcu.pad(pin).unwrap());
        b.enable(100, TE).at(1000).set(reg::DR, 0x55).at(2000);
        assert_eq!(b.sent(), frame(1000, 0x55, 8, bit), "{pin}");
    }
}

/// Table 37: USART1 has vector 37.
#[test]
fn usart1_requests_its_own_vector() {
    let mut b = bench();
    b.usart = USART1;
    b.enable(100, TE | TXEIE).at(110);
    assert!(b.requested(IRQ_USART1, 110) && !b.requested(IRQ_USART2, 110));
}

/// Section 19.3.3: a character is in USART_DR with RXNE set, and reading
/// USART_DR clears it. RXNEIE makes it an interrupt. On an STM32F411RET6, RXNE
/// rises 10.0 to 10.07 bits after the edge of the start bit, at the end of the
/// stop bit.
#[test]
fn a_character_is_received_at_the_end_of_its_stop_bit() {
    let mut b = bench();
    b.enable(100, RE | RXNEIE);
    b.send(1000, 0xA6, 8, true);
    // 10 bits after sample 1 of the start bit, 1001.
    assert_eq!(b.at(1160).sr() & RXNE, 0);
    assert_eq!(b.at(1161).sr() & (RXNE | ERRORS), RXNE);
    assert!(b.requested(IRQ_USART2, 1162));
    assert_eq!(b.read(reg::DR), 0xA6);
    assert_eq!(b.sr() & RXNE, 0);
}

/// Section 19.6.1: a stop bit that is low sets FE, a wrong parity bit PE, and a
/// character that finds RXNE set ORE. Reading USART_SR and then USART_DR clears
/// them.
#[test]
fn the_errors_of_a_character_are_flagged_until_sr_and_dr_are_read() {
    let mut b = bench();
    b.enable(100, RE | PCE);
    for (start, data, stop, flags) in
        [(1000, 0x35, true, 0), (2000, 0xB5, true, PE), (3000, 0x35, false, FE)]
    {
        b.send(start, data, 8, stop);
        assert_eq!(b.at(start + 500).sr() & (RXNE | ERRORS), RXNE | flags, "{start}");
        assert_eq!(b.read(reg::DR), u32::from(data));
        assert_eq!(b.sr() & (RXNE | ERRORS), 0);
    }
    b.send(4000, 0x35, 8, true);
    b.send(4200, 0x00, 8, true);
    assert_eq!(b.at(4500).sr() & (RXNE | ERRORS), RXNE | ORE);
    assert_eq!(b.read(reg::DR), 0x35, "the first character is kept");
}

/// Section 19.6.1: "The IDLE bit is not set again until the RXNE bit has been
/// set itself".
#[test]
fn idle_is_set_once_after_a_frame_of_high() {
    let mut b = bench();
    b.enable(100, RE);
    b.send(1000, 0x41, 8, true);
    assert_eq!(b.at(1319).sr() & IDLE, 0);
    assert_eq!(b.at(1320).sr() & IDLE, IDLE);
    b.read(reg::DR);
    assert_eq!(b.at(3000).sr() & IDLE, 0);
}

/// Table 72: a bit whose samples 8, 9 and 10 differ sets NF, and has the value
/// of the majority. With ONEBIT, "the NF bit is never set" (section 19.3.3).
///
/// That section also has "a single sample in the center" with ONEBIT, but an
/// STM32F411RET6 takes the majority then too. Sample 1 of the first data bit is
/// 1017.
#[test]
fn onebit_sets_no_noise_flag_and_leaves_a_bit_the_majority_of_its_samples() {
    let received = |cr3: u32, from: u64, to: u64| {
        let mut b = bench();
        b.set(reg::CR3, cr3).enable(100, RE);
        b.send(1000, 0xFF, 8, true);
        b.low(from, to);
        (b.at(1200).sr() & (RXNE | ERRORS), b.read(reg::DR))
    };
    for (cr3, noise) in [(0, NE), (ONEBIT, 0)] {
        // Low for sample 9, 1025, alone, and then for samples 8 and 9.
        assert_eq!(received(cr3, 1024, 1025), (RXNE | noise, 0xFF));
        assert_eq!(received(cr3, 1023, 1025), (RXNE | noise, 0xFE));
    }
}

/// With OVER8, a start bit with one of its samples 2 to 6 high is received with
/// NF set, and one whose samples 5 and 6 are high is none. Any other with noise
/// is a fault.
///
/// Section 19.3.3 describes the start bit for 16 samples only. An STM32F411RET6
/// showed the first two with 8.
#[test]
fn with_over8_a_start_bit_may_have_one_high_sample() {
    // BRR 0x20 is a USARTDIV of 2, so 16 cycles a bit and 2 a sample.
    let received = |from: u64, to: u64| {
        let mut b = bench();
        b.at(100).set(reg::BRR, 0x20).set(reg::CR1, UE | OVER8 | RE);
        b.send(1000, 0xFF, 8, true);
        b.high(from, to);
        let time = b.mcu.time_of_cycle(1400);
        b.mcu.advance_to(time).map(|_| b.sr() & (RXNE | ERRORS))
    };
    // Sample k is at 1001 + 2 (k - 1).
    for k in 2..=6 {
        let at = 1001 + 2 * (k - 1);
        assert_eq!(received(at - 1, at + 1), Ok(RXNE | NE), "sample {k}");
    }
    // High for samples 5 and 6.
    assert_eq!(received(1008, 1014), Ok(0));
    assert!(received(1002, 1006).unwrap_err().to_string().contains("OVER8"));
}

/// Section 19.6.6: "The ONEBIT feature applies only to data bits. It does not
/// apply to START bit", which still needs its samples.
#[test]
fn onebit_does_not_apply_to_the_start_bit() {
    let mut b = bench();
    b.set(reg::CR3, ONEBIT).enable(100, RE);
    // Low for samples 8 to 10 alone.
    b.low(1000, 1001);
    b.low(1007, 1010);
    assert_eq!(b.at(1300).sr() & RXNE, 0);
}

/// ES0287 section 2.10.2: PE "may be cleared while transmitting by reading the
/// USART_SR register to check the TXE or TC flags and writing data to the data
/// register". Section 19.6.1 has FE cleared by a read of USART_DR only.
#[test]
fn writing_dr_after_reading_sr_clears_pe_but_not_fe() {
    let mut b = bench();
    b.enable(100, TE | RE | PCE);
    b.send(1000, 0xB5, 8, false);
    assert_eq!(b.at(1300).sr() & ERRORS, PE | FE);
    b.set(reg::DR, 0x41);
    assert_eq!(b.sr() & ERRORS, FE);
}

/// ES0287 section 2.10.3: "when the USART receiver recognizes a valid address
/// with a parity error, it exits from Mute mode without setting the Parity
/// Error flag". Data after it is checked.
#[test]
fn an_address_that_ends_mute_mode_sets_no_parity_error() {
    let mut b = bench();
    b.set(reg::CR2, 0x3).enable(100, RE | M | PCE | WAKE | RWU);
    // 0x83 has three ones, so even parity wants the ninth bit set.
    b.send(1000, 0x083, 9, true);
    assert_eq!(b.at(1300).sr() & (RXNE | ERRORS), RXNE);
    assert_eq!(b.read(reg::CR1) & RWU, 0);
    b.read(reg::DR);
    b.send(2000, 0x001, 9, true);
    assert_eq!(b.at(2300).sr() & (RXNE | ERRORS), RXNE | PE);
}

/// ES0287 section 2.10.9: "The RTS line is driven low as soon as the RTSE bit
/// is set, even if the USART is disabled (UE = 0) or if the receiver is
/// disabled (RE = 0)". Section 19.3.14: it is high while the receive register
/// is full.
#[test]
fn rts_is_low_from_rtse_on_and_high_while_rxne_is_set() {
    let mut b = bench();
    assert_eq!(b.level("PA1"), Level::Floating);
    b.set(reg::CR3, RTSE);
    assert_eq!(b.at(10).level("PA1"), Level::Low);
    b.enable(100, RE);
    b.send(1000, 0x41, 8, true);
    assert_eq!(b.at(1300).level("PA1"), Level::High);
    b.read(reg::DR);
    assert_eq!(b.at(1301).level("PA1"), Level::Low);
}

/// ES0287 section 2.10.5: if new data is sent while the last was not read, "the
/// RTS signal goes back to low level at the end of this new data".
///
/// ORE and RTS rise as the last data bit ends, a bit before RXNE. On an
/// STM32F411RET6, RTS rose 8.1 to 9.1 bits after the edge of the start bit, ORE
/// 8.3 to 9.2, and RTS fell 9.2 to 10.2 after that of the lost character.
#[test]
fn rts_and_ore_rise_before_the_stop_bit_and_rts_falls_after_an_overrun() {
    let mut b = bench();
    b.set(reg::CR3, RTSE).enable(100, RE);
    b.send(1000, 0x41, 8, true);
    assert_eq!(b.at(1144).level("PA1"), Level::Low);
    assert_eq!(b.at(1146).level("PA1"), Level::High);
    assert_eq!(b.sr() & RXNE, 0);
    b.send(1200, 0x42, 8, true);
    assert_eq!(b.at(1344).sr() & (RXNE | ORE), RXNE);
    assert_eq!(b.at(1346).sr() & (RXNE | ORE), RXNE | ORE);
    assert_eq!(b.at(1360).level("PA1"), Level::High);
    assert_eq!(b.at(1362).level("PA1"), Level::Low);
    b.read(reg::DR);
    b.send(1500, 0x43, 8, true);
    assert_eq!(b.at(1700).level("PA1"), Level::High, "the next character fills it again");
}

/// The character that finds USART_DR full as its last data bit ends is lost,
/// also if USART_DR is read before its stop bit ends.
#[test]
fn reading_dr_in_the_stop_bit_does_not_save_the_lost_character() {
    let mut b = bench();
    b.enable(100, RE);
    b.send(1000, 0x41, 8, true);
    b.send(1200, 0x42, 8, true);
    assert_eq!(b.at(1350).sr() & (RXNE | ORE), RXNE | ORE);
    assert_eq!(b.read(reg::DR), 0x41);
    assert_eq!(b.at(1400).sr() & (RXNE | ORE), 0);
}

/// Section 19.3.14: with CTSE, data waits until CTS is low, and "the
/// transmitter does not check the CTS input state to send a break".
#[test]
fn a_break_does_not_wait_for_cts_as_data_does() {
    let mut b = bench();
    let cts = driver(&mut b.mcu, "PA0", Drive::High);
    b.set(reg::CR3, CTSE).enable(100, TE).at(300).set(reg::DR, 0x41);
    b.at(500).set(reg::CR1, UE | TE | SBK).at(1000);
    // Section 19.3.2: "10 low bits followed by the configured number of stop
    // bits".
    let mut expected = vec![(500, Level::Low), (660, Level::High)];
    assert_eq!(b.sent(), expected);
    assert_eq!(b.read(reg::CR1) & SBK, 0);
    assert_eq!(b.sr() & TXE, 0, "the data still waits");
    b.mcu.drive(cts, Drive::Low);
    b.at(1300);
    expected.extend(frame(1000, 0x41, 8, BIT));
    assert_eq!(b.sent(), expected);
}

/// ES0287 section 2.10.7: TC is not set after a data if CTSE is set, a break is
/// requested before the end of the data, and CTS is "de-asserted before the
/// end" of it.
#[test]
fn a_break_request_with_cts_high_keeps_tc_clear() {
    for (deasserted, tc) in [(true, 0), (false, TC)] {
        let mut b = bench();
        let cts = driver(&mut b.mcu, "PA0", Drive::Low);
        b.set(reg::CR3, CTSE).enable(100, TE).at(300);
        b.sr();
        b.set(reg::DR, 0x41);
        b.at(350).set(reg::CR1, UE | TE | SBK);
        if deasserted {
            b.mcu.drive(cts, Drive::High);
        }
        assert_eq!(b.at(900).sr() & TC, tc, "CTS high: {deasserted}");
    }
}

/// Section 19.3.10: with HDSEL, "the TX pin is always released when no data is
/// transmitted".
#[test]
fn in_half_duplex_mode_tx_is_released_between_frames() {
    let mut b = bench();
    b.set(reg::CR3, HDSEL).enable(100, TE).at(300).set(reg::DR, 0x41).at(700);
    let mut expected = frame(300, 0x41, 8, BIT);
    expected.push((460, Level::Floating));
    assert_eq!(b.sent(), expected);
}

/// Section 19.3.9 and figure 179: CK has a pulse in each data bit, and with
/// CPHA and CPOL clear it rises in the middle of the bit.
#[test]
fn in_synchronous_mode_ck_has_a_pulse_in_each_data_bit() {
    let mut b = bench();
    let ck = b.mcu.pad("PA4").unwrap();
    b.set(reg::CR2, CLKEN | LBCL).enable(100, TE).at(300).set(reg::DR, 0x55).at(600);
    let rises = (0..8).map(|bit| 316 + bit * BIT + 8);
    let expected: Vec<_> =
        rises.flat_map(|rise| [(rise, Level::High), (rise + 8, Level::Low)]).collect();
    assert_eq!(b.changes(ck), expected);
}

/// Section 19.6.7: USART_GTPR has the guard time and the prescaler, for the
/// smartcard and IrDA modes.
#[test]
fn gtpr_keeps_its_16_bits() {
    let mut b = bench();
    b.set(reg::GTPR, 0xFFFF_1203);
    assert_eq!(b.read(reg::GTPR), 0x1203);
}

/// Sections 19.3.8, 19.3.11 and 19.3.12, and the reserved bits of sections
/// 19.6.4 to 19.6.6.
#[test]
fn what_is_not_modelled_is_refused() {
    for (offset, value, what) in [
        (reg::CR1, 1 << 14, "reserved"),
        (reg::CR1, 1 << 16, "reserved"),
        (reg::CR2, 1 << 14, "LINEN"),
        (reg::CR2, 1 << 5, "LBDL"),
        (reg::CR2, 0b01 << 12, "smartcard"),
        (reg::CR2, 0b11 << 12, "smartcard"),
        (reg::CR2, 1 << 7, "reserved"),
        (reg::CR3, 1 << 5, "SCEN"),
        (reg::CR3, 1 << 1, "IREN"),
        (reg::CR3, 1 << 12, "reserved"),
    ] {
        let text = bench().refused(offset, value);
        assert!(text.contains("USART2") && text.contains(what), "{text}");
    }
}

/// Section 19.6.3: with OVER8, "the DIV_Fraction3 bit ... must be kept
/// cleared".
#[test]
fn over8_refuses_bit_3_of_brr_and_changes_only_while_ue_is_clear() {
    let mut b = bench();
    b.set(reg::BRR, 0x18);
    assert!(b.refused(reg::CR1, UE | TE | OVER8).contains("bit 3 of USART_BRR"));
    let mut b = bench();
    b.enable(100, 0);
    assert!(b.refused(reg::CR1, UE | OVER8).contains("OVER8"));
}

/// Section 19.6 has the registers "accessed by half-words (16 bits) or words
/// (32 bits)", and section 2.1.7 the bridge make a narrower access one of a
/// word. An STM32F411RET6 sends a byte written to USART_DR.
#[test]
fn usart_dr_takes_a_byte() {
    for size in [Size::Byte, Size::Half] {
        let mut b = bench();
        b.enable(100, TE).at(300);
        b.mcu.write(USART2 + reg::DR, size, 0x41).unwrap();
        b.at(600);
        assert_eq!(b.sent(), frame(300, 0x41, 8, BIT));
    }
}

/// On an STM32F411RET6, a byte written to USART_CR1 lands in both of its bytes:
/// 0x20 written to the upper one gives 0x2020.
#[test]
fn a_byte_written_to_a_control_register_is_repeated() {
    for at in [0, 1] {
        let mut b = bench();
        b.mcu.write(USART2 + reg::CR1 + at, Size::Byte, 0x20).unwrap();
        assert_eq!(b.read(reg::CR1), 0x2020, "byte {at}");
        assert_eq!(b.mcu.read(USART2 + reg::CR1 + 1, Size::Byte), Ok(0x20));
        b.mcu.write(USART2 + reg::CR1 + at, Size::Byte, 0).unwrap();
        assert_eq!(b.read(reg::CR1), 0);
    }
}

/// Section 6.3.11: USART2EN gates its clock.
#[test]
fn a_usart_without_its_clock_is_a_fault() {
    let mut b = bench();
    b.mcu.write(RCC_APB1ENR, Size::Word, 0).unwrap();
    assert!(b.refused(reg::CR1, 0).contains("clock disabled"));
}
