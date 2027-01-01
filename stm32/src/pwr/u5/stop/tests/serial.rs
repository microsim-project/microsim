//! Tests of the U(S)ARTs and LPUART1 at work in Stop mode: RM0456 rev 7
//! sections 11.4.24, 66.5.22 and 67.4.15.

use microsim_core::{ComponentId, Lines};

use super::*;
use crate::usart::{FIFOEN, IDLEIE, RE, RXFF, RXFFIE, RXFTIE, RXNE, RXNEIE, TCIE, TE, UE, UESM};

const BRR: u32 = 0x0C;
const ISR: u32 = 0x1C;
const RDR: u32 = 0x24;
const TDR: u32 = 0x28;
/// USART1's and LPUART1's vectors, 61 and 66, table 186.
const USART1_IRQ: u32 = 1 << (61 - 32);
const LPUART1_IRQ: u32 = 1 << (66 - 64);
/// RCC_CR's HSIKERON and MSIKERON.
const HSIKERON: u32 = 1 << 9;
const MSIKERON: u32 = 1 << 1;
/// DS14216 rev 5 table 82: tsu(HSI16), typical.
pub(super) const HSI16_START_UP: Time = Time::from_ns(2500);

/// The kernel clocks a serial peripheral may have in Stop mode.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Clock {
    Lse,
    Hsi16,
    Msik,
}

pub(super) struct Serial {
    pub b: Bench,
    pub base: u32,
    part: ComponentId,
    sender: DriverId,
    pub bit: Time,
}

/// USART1, or LPUART1 with `low_power`, on `clock`, with RX held high from
/// outside, `cr1` besides UE and UESM, and `baud` bits a second.
///
/// PA9 and PA10 are USART1's (AF7), and PA2 and PA3 LPUART1's (AF8).
/// LPUART1AMEN is set.
pub(super) fn serial(low_power: bool, clock: Clock, baud: u64, cr1: u32) -> Serial {
    let mut b = bench();
    let hz = match clock {
        Clock::Lse => {
            lse_start(&mut b.mcu);
            LSE_HZ
        }
        Clock::Hsi16 => {
            b.modify(RCC + rcc::CR, 0, HSION);
            16_000_000
        }
        Clock::Msik => {
            b.modify(RCC + rcc::CR, 0, MSIKON);
            4_000_000
        }
    };
    b.after(Time::from_us(50));
    let (base, pins, rx) =
        if low_power { (LPUART1, [2, 3], "PA3") } else { (USART1, [9, 10], "PA10") };
    if low_power {
        let sel = [(Clock::Lse, 3), (Clock::Hsi16, 2), (Clock::Msik, 4)];
        let sel = sel.iter().find(|sel| sel.0 == clock).unwrap().1;
        b.modify(RCC + rcc::CCIPR3, 0b111, sel).modify(RCC + APB3ENR, 0, 1 << 6);
        b.modify(RCC + rcc::SRDAMR, 0, 1 << 6);
    } else {
        let sel = if clock == Clock::Lse { 0b11 } else { 0b10 };
        b.modify(RCC + rcc::CCIPR1, 0b11, sel).modify(RCC + APB2ENR, 0, USART1EN);
    }
    for pin in pins {
        let (afr, shift) = (GPIOA + 0x20 + pin / 8 * 4, pin % 8 * 4);
        b.modify(afr, 0xF << shift, if low_power { 8 } else { 7 } << shift);
        b.modify(GPIOA, 0b11 << (2 * pin), 0b10 << (2 * pin));
    }
    let part = b.mcu.sim.component_add("sender", None);
    b.mcu.sim.rails_set(part, b.mcu.rails);
    let net = b.mcu.pad(rx).unwrap();
    let sender = b.mcu.nets_mut().driver_add(net, part, Electrical::PLACEHOLDER);
    b.mcu.drive(sender, Drive::High);
    let brr = if low_power { 256 * hz / baud } else { hz / baud };
    b.set(base + BRR, u32::try_from(brr).unwrap()).set(base, UE | UESM | cr1);
    b.set(ISER1, USART1_IRQ).set(ISER2, LPUART1_IRQ);
    // The idle frame of TE.
    let bit = Time::from_ps(1_000_000_000_000 / baud);
    b.after(bit * 12);
    Serial { b, base, part, sender, bit }
}

impl Serial {
    /// Send a frame of `byte` to it, and return when that began. It ends with
    /// the middle of the stop bit.
    fn send(&mut self, byte: u8) -> Time {
        let began = self.b.mcu.sim.now();
        self.b.mcu.drive(self.sender, Drive::Low);
        self.b.after(self.bit);
        for index in 0..8 {
            let high = byte >> index & 1 != 0;
            self.b.mcu.drive(self.sender, if high { Drive::High } else { Drive::Low });
            self.b.after(self.bit);
        }
        self.b.mcu.drive(self.sender, Drive::High);
        self.b.after(Time::from_ps(self.bit.as_ps() / 4));
        began
    }

    /// Have the sender send `bytes` without a pause between them, from now on.
    /// Its edges come on time while the core waits for the end of the wake-up,
    /// which those of the bench do not.
    pub fn frames<const N: usize>(&mut self, bytes: [u8; N]) {
        let (sender, bit) = (self.sender, self.bit);
        self.b.mcu.sim.build(self.part).spawn(move |cx| async move {
            for byte in bytes {
                for index in 0..10 {
                    let high = (u32::from(byte) << 1 | 1 << 9) >> index & 1 != 0;
                    cx.drive(sender, if high { Drive::High } else { Drive::Low });
                    cx.delay(bit).await;
                }
            }
        });
    }
}

/// A byte that arrives in Stop mode wakes the chip with RXNE's interrupt, on
/// each clock that is available there, and in Stop 2 LPUART1 takes one too.
///
/// RM0456 rev 7 section 66.5.22: "If an interrupt is generated, the device
/// wakes up from Stop mode." Table 116 has USART1 in Stop 0 and Stop 1, and
/// LPUART1 in Stop 2 too.
#[test]
fn a_byte_received_in_stop_mode_wakes_the_chip() {
    let cases = [
        (false, Clock::Lse, 1200, 0),
        (false, Clock::Hsi16, 9600, 1),
        (true, Clock::Lse, 9600, 2),
        (true, Clock::Hsi16, 9600, 2),
        (true, Clock::Msik, 9600, 1),
    ];
    for (low_power, clock, baud, lpms) in cases {
        let mut s = serial(low_power, clock, baud, RE | RXNEIE);
        s.b.stop(lpms);
        s.send(0xA5);
        assert!(s.b.stopped(), "{clock:?} at {lpms}");
        s.b.after(s.bit * 2 + Time::from_us(50));
        assert!(!s.b.stopped(), "{clock:?} at {lpms}");
        assert_eq!(s.b.read(s.base + RDR), 0xA5, "{clock:?} at {lpms}");
        // No NE, FE or PE.
        assert_eq!(s.b.read(s.base + ISR) & 0b111, 0);
    }
}

/// The HSI16 starts as RX falls, so the frame is sampled late by its start-up
/// time, and RXNE rises as much later. HSIKERON keeps it on.
///
/// RM0456 rev 7 section 11.4.24: "there is no need to wait for the oscillator
/// wake-up time when the peripheral requests its kernel clock". It stops again
/// after a glitch.
#[test]
fn the_kernel_clock_starts_with_the_start_bit() {
    let woken = |keron, has_glitch: bool| {
        let mut s = serial(false, Clock::Hsi16, 9600, RE | RXNEIE);
        s.b.modify(RCC + rcc::CR, 0, keron).stop(0);
        if has_glitch {
            s.b.mcu.drive(s.sender, Drive::Low);
            s.b.after(Time::from_us(10)).mcu.drive(s.sender, Drive::High);
            s.b.after(Time::from_ms(3));
        }
        let began = s.send(0xA5);
        s.b.after(s.bit + Time::from_us(50));
        s.b.went(Level::Low) - began
    };
    for has_glitch in [false, true] {
        let late = woken(0, has_glitch) - woken(HSIKERON, has_glitch);
        // Within a cycle of the HSI16 and two of MSIS.
        assert!(late > HSI16_START_UP - Time::from_ns(600), "{late:?}");
        assert!(late < HSI16_START_UP + Time::from_ns(600), "{late:?}");
    }
}

/// At a baud rate whose bits are shorter than about four times the start-up of
/// the HSI16, a frame is misread without HSIKERON.
///
/// RM0456 rev 7 section 66.5.22 limits the baud rate by the wake-up time. A
/// quarter of a megabaud has bits of 4 µs, and tsu(HSI16) is 2.5 µs.
#[test]
fn a_fast_frame_needs_the_oscillator_kept_on() {
    for (keron, right) in [(0, false), (HSIKERON, true)] {
        let mut s = serial(false, Clock::Hsi16, 250_000, RE | RXNEIE);
        s.b.modify(RCC + rcc::CR, 0, keron).stop(0);
        s.send(0x55);
        s.b.after(Time::from_us(100));
        assert_eq!(s.b.read(USART1 + RDR) == 0x55, right);
    }
    // MSIKERON is the same for MSIK.
    let mut s = serial(true, Clock::Msik, 250_000, RE | RXNEIE);
    s.b.modify(RCC + rcc::CR, 0, MSIKERON).stop(2);
    s.send(0x55);
    s.b.after(Time::from_us(100));
    assert_eq!(s.b.read(LPUART1 + RDR), 0x55);
}

/// A glitch on RX is no start bit. The chip sleeps on, and takes the next
/// frame.
///
/// RM0456 rev 7 section 66.5.6: the receiver "returns to the idle state (no
/// flag is set), where it waits for a falling edge".
#[test]
fn a_glitch_does_not_wake_the_chip() {
    // Shorter than the start-up, and longer.
    for low in [Time::from_us(1), Time::from_us(10)] {
        let mut s = serial(false, Clock::Hsi16, 9600, RE | RXNEIE);
        s.b.stop(0);
        s.b.mcu.drive(s.sender, Drive::Low);
        s.b.after(low).mcu.drive(s.sender, Drive::High);
        s.b.after(Time::from_ms(3));
        assert!(s.b.stopped());
        s.send(0x3C);
        s.b.after(s.bit * 2);
        assert!(!s.b.stopped());
        assert_eq!(s.b.read(USART1 + RDR), 0x3C);
    }
}

/// A frame that is going out goes on in Stop mode, and TC wakes the chip after
/// it.
///
/// RM0456 rev 7 table 682: "transfers in asynchronous and SPI master modes are
/// functional".
#[test]
fn a_frame_goes_out_in_stop_mode_and_tc_wakes_the_chip() {
    for clock in [Clock::Lse, Clock::Hsi16] {
        let mut s = serial(false, clock, 1024, TE);
        s.b.set(USART1 + TDR, 0x55).modify(USART1, 0, TCIE);
        let start = s.b.mcu.sim.now();
        s.b.stop(0);
        s.b.after(s.bit * 9);
        assert!(s.b.stopped());
        s.b.after(s.bit * 2);
        assert!(!s.b.stopped(), "{clock:?}");
        let history = s.b.mcu.nets().history(s.b.mcu.pad("PA9").unwrap());
        let edges: Vec<_> = history.iter().map(|&(at, _)| at).filter(|&at| at >= start).collect();
        assert_eq!(edges.len(), 10);
        // The start bit begins at the write, between two edges of the clock.
        for pair in edges[1..].windows(2) {
            let bit = pair[1] - pair[0];
            assert!(bit.as_ps().abs_diff(s.bit.as_ps()) <= 62_500, "{clock:?}: {bit:?}");
        }
    }
}

/// TC wakes the chip on a kernel clock far slower than the chip's too: the
/// clock runs until the interrupt is requested.
///
/// RM0456 rev 7 section 11.4.24: the clock is on until the peripheral no longer
/// requests it.
#[test]
fn tc_wakes_the_chip_from_a_slow_kernel_clock() {
    let mut s = serial(true, Clock::Msik, 9600, TE);
    // MSIK at 400 kHz, and MSIS at 24 MHz, on which the chip wakes.
    let clock = 1 << 6;
    s.b.set(LPUART1, 0).modify(RCC + APB3ENR, clock, 0).ranges(1, 12);
    s.b.after(Time::from_us(50)).modify(RCC + APB3ENR, 0, clock);
    s.b.set(LPUART1 + BRR, 256 * 400_000 / 9600).set(LPUART1, UE | UESM | TE);
    s.b.after(s.bit * 12);
    s.b.set(LPUART1 + TDR, 0x55).modify(LPUART1, 0, TCIE).stop(2);
    s.b.after(s.bit * 12);
    assert!(!s.b.stopped());
}

/// A frame that arrives while the chip wakes is received whole, as is one that
/// began before the chip went into Stop mode.
///
/// RM0456 rev 7 section 66.5.22: the USART "is able to transfer data" in the
/// mode, and section 11.4.24 has its clock on until it no longer asks for it.
#[test]
fn a_frame_across_an_end_of_stop_mode_is_received_whole() {
    for (low_power, clock) in [(false, Clock::Hsi16), (true, Clock::Msik)] {
        let mut s = serial(low_power, clock, 500_000, RE | RXNEIE);
        s.b.modify(RCC + rcc::CR, 0, HSIKERON | MSIKERON);
        s.b.modify(RCC + rcc::CFGR1, 0, STOPKERWUCK).stop(0);
        // Two frames of 20 µs. The first wakes the chip, which takes 17 µs.
        s.frames([0x55, 0xA6]);
        s.b.after(Time::from_us(18));
        assert!(s.b.stopped());
        s.b.after(Time::from_us(19));
        assert!(!s.b.stopped());
        assert_eq!(s.b.read(s.base + RDR), 0x55, "{clock:?}");
        s.b.after(Time::from_us(5));
        assert_eq!(s.b.read(s.base + RDR), 0xA6, "{clock:?}");
        assert_eq!(s.b.read(s.base + ISR) & 0b1111, 0, "{clock:?}");
    }

    // The HSI16 starts again with the wake-up, in 2.5 µs. The second frame
    // begins before that is over, and after it.
    for baud in [125_000, 100_000] {
        let mut s = serial(false, Clock::Hsi16, baud, RE | RXNEIE);
        s.b.modify(RCC + rcc::CFGR1, 0, STOPKERWUCK).stop(0);
        s.frames([0x55, 0xA6]);
        s.b.after(s.bit * 10 + Time::from_us(17));
        assert_eq!(s.b.read(USART1 + RDR), 0x55, "{baud}");
        s.b.after(s.bit * 11 - Time::from_us(17));
        assert_eq!(s.b.read(USART1 + RDR), 0xA6, "{baud}");
        assert_eq!(s.b.read(USART1 + ISR) & 0b1111, 0, "{baud}");
    }

    let mut s = serial(false, Clock::Hsi16, 9600, RE | RXNEIE);
    s.b.mcu.drive(s.sender, Drive::Low);
    s.b.stop(0);
    // Into the first data bit, and 0xFF.
    s.b.after(s.bit - Time::from_us(100)).mcu.drive(s.sender, Drive::High);
    s.b.after(s.bit * 10);
    assert!(!s.b.stopped());
    assert_eq!(s.b.read(USART1 + RDR), 0xFF);
}

/// UESM changes nothing about when a frame is received in Run mode.
///
/// RM0456 rev 7 section 66.8.1 has UESM for Stop mode only.
#[test]
fn uesm_does_not_change_reception_in_run_mode() {
    let took = |uesm| {
        let mut s = serial(false, Clock::Lse, 1200, RE);
        s.b.set(USART1, 0).set(USART1, UE | RE | uesm).after(s.bit * 2);
        s.send(0x5A);
        let mut steps = 0;
        while s.b.read(USART1 + ISR) & 1 << 5 == 0 {
            s.b.after(Time::from_us(1));
            steps += 1;
        }
        steps
    };
    assert_eq!(took(UESM), took(0));
}

/// An idle frame wakes the chip, on a clock that stays on.
///
/// RM0456 rev 7 section 66.5.6, and section 11.4.24 on HSIKERON.
#[test]
fn an_idle_line_wakes_the_chip_on_a_clock_that_stays_on() {
    for clock in [Clock::Lse, Clock::Hsi16] {
        let mut s = serial(false, clock, 1200, RE | IDLEIE);
        s.b.modify(RCC + rcc::CR, 0, HSIKERON).stop(1);
        s.send(0x5A);
        s.b.after(s.bit * 9);
        assert!(s.b.stopped());
        s.b.after(s.bit * 2);
        assert!(!s.b.stopped());
        assert_eq!(s.b.read(USART1 + ISR) & 1 << 4, 1 << 4);
    }
}

/// After the wake-up a USART receives on while its oscillator runs, and one
/// whose oscillator is off then is a fault as the next frame begins.
///
/// RM0456 rev 7 section 11.8.6: STOPKERWUCK has the HSI16 on after Stop mode.
/// The manual has a request for the clock in Stop mode only.
#[test]
fn a_frame_after_the_wake_up_needs_the_oscillator() {
    let mut s = serial(false, Clock::Hsi16, 9600, RE | RXNEIE);
    s.b.modify(RCC + rcc::CFGR1, 0, STOPKERWUCK).stop(0);
    for byte in [0x12, 0x34, 0x56] {
        s.send(byte);
        s.b.after(Time::from_ps(s.bit.as_ps() * 3 / 4) + Time::from_us(1));
        assert_eq!(s.b.read(USART1 + RDR), u32::from(byte));
    }
    // The wake-up has MSIK on instead of the HSI16, or the HSI16 instead of it.
    for (low_power, clock, after) in
        [(false, Clock::Hsi16, 0), (true, Clock::Msik, STOPWUCK | STOPKERWUCK)]
    {
        let mut s = serial(low_power, clock, 9600, RE | RXNEIE);
        s.b.modify(RCC + rcc::CFGR1, 0, after).stop(0);
        s.send(0x12);
        s.b.after(s.bit * 2);
        assert_eq!(s.b.read(s.base + RDR), 0x12);
        s.b.mcu.drive(s.sender, Drive::Low);
        let what = "a peripheral that works in Stop mode asking for its kernel clock after it \
                    while that is off (RCC_CR)";
        assert_eq!(s.b.run(s.bit), refusal(what), "{clock:?}");
    }
}

/// A Stop mode in which the USART would not work is refused: on PCLK, in Stop
/// 2, with LPUART1AMEN clear, and on MSIK at 48 MHz. So is one without UESM.
///
/// RM0456 rev 7 table 116, and sections 11.6 and 66.8.1.
#[test]
fn a_usart_that_cannot_work_in_stop_mode_refuses_it() {
    let mut b = bench();
    b.modify(RCC + APB2ENR, 0, USART1EN).set(USART1 + BRR, 417).set(USART1, UE | UESM | RE);
    let what = "Stop mode with a peripheral that is to work there on PCLK or SYSCLK (RCC_CCIPR), \
                which stop";
    assert_eq!(b.sleep(0), refusal(what));

    for (low_power, lpms) in [(false, 2), (true, 3)] {
        let mut s = serial(low_power, Clock::Hsi16, 9600, RE);
        let what = "a Stop mode in which a peripheral has no function that is to work there: Stop \
                    3, and Stop 2 but for LPUART1, SPI3, I2C3 and ADF1";
        assert_eq!(s.b.sleep(lpms), refusal(what));
    }

    let mut s = serial(true, Clock::Hsi16, 9600, RE);
    s.b.set(RCC + rcc::SRDAMR, 0);
    let what = "Stop mode with a peripheral of the SmartRun domain that is to work there and its \
                AMEN bit in RCC_SRDAMR clear";
    assert_eq!(s.b.sleep(0), refusal(what));

    let mut b = bench();
    b.range(1).ranges(4, 0).set(RCC + rcc::CCIPR3, 0b100).modify(RCC + APB3ENR, 0, 1 << 6);
    b.set(RCC + rcc::SRDAMR, 1 << 6).set(LPUART1 + BRR, 5000 << 8).set(LPUART1, UE | UESM);
    let what = "Stop mode with a peripheral that is to work there on MSIK at 48 MHz, which the \
                wake-up slows down to 24 MHz";
    assert_eq!(b.sleep(2), refusal(what));

    let mut s = serial(false, Clock::Hsi16, 9600, RE);
    s.b.set(USART1, 0).set(USART1, UE | RE);
    let what = "Stop mode with a U(S)ART, an SPI, an I2C or a DMA at work, which may ask for its \
                clock there";
    assert_eq!(s.b.sleep(0), refusal_of("PWR", what));

    let mut s = serial(false, Clock::Hsi16, 9600, RE | IDLEIE);
    let what = "Stop mode with IDLEIE of a U(S)ART set and its kernel clock on only while it asks \
                for it";
    assert_eq!(s.b.sleep(0), refusal(what));
}

/// A reset of the USART in RCC takes back that it asks for its clock.
///
/// RM0456 rev 7 section 11.8.29, USART1RST.
#[test]
fn a_reset_of_the_usart_ends_its_work_in_stop_mode() {
    let mut s = serial(false, Clock::Hsi16, 9600, RE);
    s.b.modify(RCC + 0x7C, 0, USART1EN).modify(RCC + 0x7C, USART1EN, 0);
    // Stop 2 refuses a USART that is to work there.
    s.b.stop(2).press();
}

/// With the FIFOs on, a full RXFIFO wakes the chip with its eighth word and
/// without RXFF, and RXFT's threshold with its own.
///
/// RM0456 rev 7 table 683, note 3: "In Stop mode, USART_RDR is not clocked. As
/// a result, this register is not written and once n data are received and
/// written in the RXFIFO, the RXFF interrupt is asserted (RXFF flag is not
/// set)."
#[test]
fn a_full_rxfifo_wakes_the_chip() {
    for (cr1, cr3, words) in [(RXFFIE, 0, 8), (0, RXFTIE | 1 << 25, 2)] {
        for (low_power, lpms) in [(false, 1), (true, 2)] {
            let mut s = serial(low_power, Clock::Hsi16, 9600, 0);
            let base = s.base;
            s.b.set(base, 0).set(base + 0x08, cr3).set(base, UE | UESM | RE | FIFOEN | cr1);
            s.b.stop(lpms);
            for n in 0..words - 1 {
                s.send(n);
                s.b.after(s.bit);
                assert!(s.b.stopped(), "word {n}");
            }
            s.send(words - 1);
            s.b.after(s.bit);
            assert!(!s.b.stopped());
            assert_eq!(s.b.read(base + ISR) & (RXNE | RXFF), RXNE);
            // RXFF's request ends with the first access.
            let requests = s.b.mcu.chip.io.interrupts(s.b.mcu.cycles());
            let requested = *requests != Lines::default();
            assert_eq!(requested, cr1 == 0, "RXFT is still set");
            let received: Vec<_> = (0..words).map(|_| s.b.read(base + RDR)).collect();
            assert_eq!(received, (0..u32::from(words)).collect::<Vec<_>>());
        }
    }
}
