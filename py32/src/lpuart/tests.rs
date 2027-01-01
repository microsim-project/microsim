//! Tests of the LPUART against the PY32F032 Reference Manual (Chinese) V0.3
//! ("RM") chapter 29, on a whole PY32F032. What it shares with the STM32G0's is
//! tested in `microsim-stm32`.

use microsim_asm::thumb_asm;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::sim::{Stop, Time};
use microsim_loader::{EM_ARM, elf_parse};
use microsim_stm32::usart::{
    CTSE, DMAR, DMAT, NE, PCE, PE, PEIE, RE, RTSE, RXNE, RXNEIE, TE, UE, UESM,
};

use super::*;
use crate::py32f032::{Config, device};
use crate::testing::{Bench, LSE_PADS, crystal_add};

mod l090;
mod modes;

const LPUART1: u32 = 0x4000_8000;
/// RM section 12.1.3.
const IRQ: u32 = 29;
const RCC_CFGR: u32 = 0x4002_1008;
const RCC_APBENR1: u32 = 0x4002_103C;
const RCC_CCIPR: u32 = 0x4002_1054;
const RCC_BDCR: u32 = 0x4002_105C;
const RCC_CSR: u32 = 0x4002_1060;
const PWR_CR1: u32 = 0x4000_7000;
const EXTI_IMR: u32 = 0x4002_1818;
const EXTI_EMR: u32 = 0x4002_181C;
/// VR_MODE for the deep low-power regulator, which Stop mode needs: section
/// 6.4.1.
const VR_MODE_DLPR: u32 = 0b10 << 9;
const LPUART1EN: u32 = 1 << 20;
const PWREN: u32 = 1 << 28;
/// LPUART_BRR for 4 cycles a bit, and for 9600 baud from 32.768 kHz (RM table
/// 29-1).
const BRR_4: u32 = 0x400;
const BRR_9600: u32 = 0x369;
const BAUD_9600: Time = Time::from_ns(104_167);

/// RCC_CCIPR's LPUART1SEL: section 8.7.17.
#[derive(Clone, Copy, Debug)]
enum Clock {
    Pclk,
    Sysclk,
    Lsi,
    Lse,
}

/// Waits for the word at 0x20000000, goes into Stop mode, and drives PA5 high
/// once it is awake.
const STOPS: &[u8] = thumb_asm!(
    "
        .word 0x20000800, main
        .thumb_func
    main:
        cpsid i
        ldr r0, =0xE000E100   @ NVIC_ISER
        ldr r1, =0x20000000   @ LPUART1
        str r1, [r0]
        ldr r0, =0xE000ED10   @ SCR
        movs r2, #4           @ SLEEPDEEP
        str r2, [r0]
        ldr r0, =0x50000018   @ GPIOA_BSRR
        movs r2, #0x20        @ PA5
    1:
        ldr r3, [r1]
        cmp r3, #0
        beq 1b
        wfi
        str r2, [r0]
        b .
        .ltorg
    "
);

struct Wired {
    bench: Bench,
    tx: NetId,
    rts: NetId,
    /// Drivers outside the chip, on RX and CTS.
    sender: DriverId,
    cts: DriverId,
}

/// LPUART1 on PA4 (TX), PA2 (RX), PA0 (CTS) and PA1 (RTS), all AF6 (PY32F032
/// Datasheet V0.11 table 3-3), clocked by `clock`, with PA5 an output.
fn wired(clock: Clock) -> Wired {
    let mut b = Bench::with(Config::new(device()), LPUART1).enable(0x4002_1034, 1);
    for (address, value) in [
        (0x5000_0020, 0x0006_0666), // GPIOA_AFRL
        (0x5000_0000, 0xEBFF_F6EA), // GPIOA_MODER
        (RCC_APBENR1, PWREN),
        (RCC_CCIPR, (clock as u32) << 11),
    ] {
        b.mcu.write(address, Size::Word, value).unwrap();
    }
    b.or(PWR_CR1, 1 << 8 | VR_MODE_DLPR); // DBP too
    match clock {
        Clock::Pclk | Clock::Sysclk => {}
        Clock::Lsi => b.mcu.write(RCC_CSR, Size::Word, 1).unwrap(),
        Clock::Lse => {
            let ends = LSE_PADS.map(|pad| b.mcu.pad(pad).unwrap());
            let start_up = Some(Time::from_us(100));
            crystal_add(&mut b.mcu.sim, ends, b.mcu.rails.gnd, 32_768, start_up);
            b.mcu.write(RCC_BDCR, Size::Word, 1).unwrap();
        }
    }
    let ready = b.mcu.cycles() + 10_000;
    b.at(ready).or(RCC_APBENR1, LPUART1EN);
    let [tx, rx, cts, rts] = ["PA4", "PA2", "PA0", "PA1"].map(|pad| b.mcu.pad(pad).unwrap());
    let outside = b.mcu.sim.component_add("bench", None);
    b.mcu.sim.rails_set(outside, b.mcu.rails);
    let [sender, cts] =
        [rx, cts].map(|net| b.mcu.nets_mut().driver_add(net, outside, Electrical::PLACEHOLDER));
    b.mcu.drive(sender, Drive::High);
    b.mcu.drive(cts, Drive::High);
    Wired { bench: b, tx, rts, sender, cts }
}

impl Wired {
    /// Put a frame of `data` on RX, each bit for `bit`, from `start`.
    fn send(&mut self, data: u16, bits: u32, start: Time, bit: Time) {
        let levels = (0..bits).map(|index| data >> index & 1 != 0);
        for (index, high) in (0..).zip([false].into_iter().chain(levels).chain([true])) {
            let drive = if high { Drive::High } else { Drive::Low };
            let time = start + Time::from_ps(bit.as_ps() * index);
            self.bench.mcu.driver_schedule(self.sender, drive, time);
        }
    }

    /// The times at which TX changed from `start` on.
    fn changes(&self, start: Time) -> Vec<Time> {
        let history = self.bench.mcu.nets().history(self.tx).iter();
        history.map(|&(time, _)| time).filter(|&time| time >= start).collect()
    }

    fn now(&self) -> Time {
        self.bench.mcu.sim.now()
    }

    #[track_caller]
    fn after(&mut self, time: Time) -> &mut Self {
        let end = self.now() + time;
        assert_eq!(self.bench.mcu.advance_to(end), Ok(Stop::Deadline));
        self
    }

    /// Load [`STOPS`], and have it go into Stop mode.
    fn stop(&mut self) {
        self.firmware_load();
        self.after(Time::from_us(50));
        self.bench.mcu.write(0x2000_0000, Size::Word, 1).unwrap();
        self.after(Time::from_us(20));
        assert!(!self.is_awake(), "nothing woke the chip");
    }

    fn firmware_load(&mut self) {
        self.bench.mcu.load(&elf_parse(STOPS, EM_ARM).unwrap()).unwrap();
        self.bench.mcu.write(0x2000_0000, Size::Word, 0).unwrap();
    }

    fn is_awake(&self) -> bool {
        self.bench.mcu.nets().level(self.bench.mcu.pad("PA5").unwrap()) == Level::High
    }
}

/// RM section 29.4.
#[test]
fn the_registers_have_their_reset_values() {
    let mut w = wired(Clock::Pclk);
    for register in REGISTERS {
        assert_eq!(Some(w.bench.read(register.offset)), register.reset, "{}", register.name);
    }
}

/// RM section 29.4: reserved bits, and features without a model.
#[test]
fn what_is_not_modelled_is_refused() {
    let mut w = wired(Clock::Pclk);
    for (register, value, fault) in [
        (reg::CR1, 1 << 15, "reserved"),
        (reg::CR1, 1 << 29, "reserved"),
        (reg::CR2, 1 << 20, "TXOE_ALWAYS_ON"),
        (reg::CR2, 1 << 14, "reserved"),
        (reg::CR3, 1 << 23, "reserved"),
        (reg::CR3, 0b01 << 20, "WUS"),
        (reg::RQR, 1 << 3, "reserved"),
        (reg::RQR, 1 << 4, "reserved"),
        (reg::ICR, 1 << 5, "reserved"),
    ] {
        let text = w.bench.refused(register, value);
        let text = text.replace("USART_CR", "LPUART_CR").replace("USART_RQR", "LPUART_RQR");
        assert!(text.contains(fault), "{register:#x} at {value:#x}: {text}");
    }
}

/// RM section 29.4.4: a divisor below 0x300 is forbidden.
#[test]
fn a_divisor_below_0x300_is_refused() {
    let mut w = wired(Clock::Pclk);
    w.bench.set(reg::BRR, 0x2FF);
    assert!(w.bench.refused(reg::CR1, UE | RE).contains("0x300"));
}

/// RM section 29.2.6: a bit lasts LPUART_BRR / 256 cycles of the clock that
/// RCC_CCIPR selects, which SYSCLK is without the AHB prescaler.
#[test]
fn a_bit_follows_the_selected_clock() {
    let ns = Time::from_ns;
    for (clock, bit) in [(Clock::Pclk, ns(4 * 500)), (Clock::Sysclk, ns(4 * 125))] {
        let mut w = wired(clock);
        // RCC_CFGR: HCLK is SYSCLK / 2, and PCLK is HCLK / 2.
        w.bench.or(RCC_CFGR, 0b1000 << 8 | 0b100 << 12);
        w.bench.set(reg::BRR, BRR_4).set(reg::CR1, UE | TE | RE);
        w.after(Time::from_us(50));
        w.bench.set(reg::TDR, 0x55);
        let start = w.now();
        w.send(0xA6, 8, start + ns(100), bit);
        w.after(Time::from_us(50));
        let changes = w.changes(start);
        assert_eq!(changes.len(), 10, "{clock:?}");
        for pair in changes.windows(2) {
            assert_eq!(pair[1] - pair[0], bit, "{clock:?}");
        }
        assert_eq!(w.bench.read(reg::RDR), 0xA6, "{clock:?}");
        assert_eq!(w.bench.read(reg::ISR) & NE, 0);
    }
}

/// RM table 29-1: 9600 baud from 32.768 kHz.
#[test]
fn the_lsi_and_the_lse_give_9600_baud() {
    for clock in [Clock::Lsi, Clock::Lse] {
        let mut w = wired(clock);
        w.bench.set(reg::BRR, BRR_9600).set(reg::CR1, UE | TE | RE);
        w.after(Time::from_ms(2));
        w.bench.set(reg::TDR, 0x55);
        let start = w.now();
        w.send(0xA6, 8, start, BAUD_9600);
        w.after(Time::from_ms(2));
        let changes = w.changes(start);
        assert_eq!(changes.len(), 10, "{clock:?}");
        let nine_bits = (changes[9] - changes[0]).as_ps();
        assert!(nine_bits.abs_diff(9 * BAUD_9600.as_ps()) < 31_000_000, "{clock:?}: {nine_bits}");
        assert_eq!(w.bench.read(reg::RDR), 0xA6, "{clock:?}");
    }
}

/// RM section 29.2.12: RTS is low while a frame can come, and data waits for
/// CTS.
#[test]
fn cts_and_rts_control_the_flow() {
    let mut w = wired(Clock::Pclk);
    w.bench.set(reg::BRR, BRR_4).set(reg::CR3, CTSE | RTSE).set(reg::CR1, UE | TE | RE);
    w.after(Time::from_us(50));
    assert_eq!(w.bench.mcu.nets().level(w.rts), Level::Low);
    w.bench.set(reg::TDR, 0x55);
    let start = w.now();
    w.send(0xA6, 8, start, Time::from_ns(500));
    w.after(Time::from_us(50));
    assert_eq!(w.changes(start), []);
    assert_eq!(w.bench.mcu.nets().level(w.rts), Level::High);
    w.bench.mcu.drive(w.cts, Drive::Low);
    w.after(Time::from_us(50));
    assert_eq!(w.changes(start).len(), 10);
}

/// RM section 29.2.11, with the requests 13 and 14 of section 10.1.3, and the
/// interrupt of section 12.1.3.
#[test]
fn the_dma_and_the_interrupt_serve_it() {
    const DIR: u32 = 1 << 5;
    let mut w = wired(Clock::Pclk);
    w.bench.or(0x4002_1038, 1).or(0x4002_1040, 1); // DMA, and SYSCFG
    for (address, value) in [
        (0x4001_0008, 0x3F << 16 | 14 << 8 | 13), // SYSCFG_CFGR3: channels 1 and 2
        (0x2000_0100, 0x55),
        (0x4002_000C, 1), // DMA channel 1: one byte from LPUART_RDR
        (0x4002_0010, LPUART1 + reg::RDR),
        (0x4002_0014, 0x2000_0104),
        (0x4002_0008, 1),
        (0x4002_0020, 1), // channel 2: one byte to LPUART_TDR
        (0x4002_0024, LPUART1 + reg::TDR),
        (0x4002_0028, 0x2000_0100),
        (0x4002_001C, DIR),
        (0x4002_001C, DIR | 1),
    ] {
        w.bench.mcu.write(address, Size::Word, value).unwrap();
    }
    w.bench.set(reg::BRR, BRR_4).set(reg::CR3, DMAR | DMAT).set(reg::CR1, UE | TE | RE);
    let start = w.now() + Time::from_us(1);
    w.send(0xA6, 8, start, Time::from_ns(500));
    w.after(Time::from_us(50));
    assert_eq!(w.bench.mcu.read(0x2000_0104, Size::Byte), Ok(0xA6));
    assert_eq!(w.changes(start).len(), 10);
    assert!(!w.bench.requests(IRQ));
    w.bench.set(reg::CR3, 0).set(reg::CR1, UE | TE | RE | RXNEIE);
    let start = w.now();
    w.send(0x5A, 8, start, Time::from_ns(500));
    w.after(Time::from_us(50));
    assert!(w.bench.requests(IRQ));
}

/// RM sections 29.2.5.4 and 29.2.13, and table 29-5: with UESM a frame that
/// arrives in Stop mode wakes the chip through RXNE, and its data is there.
#[test]
fn a_frame_wakes_the_chip_from_stop_mode() {
    for clock in [Clock::Lsi, Clock::Lse] {
        let mut w = wired(clock);
        w.bench.set(reg::BRR, BRR_9600).set(reg::CR1, UE | UESM | RE | RXNEIE);
        w.stop();
        let start = w.now() + Time::from_ms(5);
        w.send(0xA6, 8, start, BAUD_9600);
        w.after(Time::from_us(5_900));
        assert!(!w.is_awake(), "{clock:?}: it wakes with the stop bit");
        w.after(Time::from_us(200));
        assert!(w.is_awake(), "{clock:?}");
        assert_eq!(w.bench.read(reg::ISR) & (RXNE | NE), RXNE);
        assert_eq!(w.bench.read(reg::RDR), 0xA6, "{clock:?}");
    }
}

/// RM table 12-6 has the line direct: EXTI_EMR has its request send an event.
#[test]
fn a_frame_ends_a_wfe_through_the_event_mask() {
    let mut w = wired(Clock::Lsi);
    w.bench.set(reg::BRR, BRR_9600).set(reg::CR1, UE | UESM | RE | RXNEIE);
    w.bench.mcu.write(EXTI_IMR, Size::Word, 0).unwrap();
    w.bench.mcu.write(EXTI_EMR, Size::Word, 1 << LINE).unwrap();
    w.stop();
    let start = w.now() + Time::from_ms(1);
    w.send(0xA6, 8, start, BAUD_9600);
    w.after(Time::from_us(2_100));
    assert_eq!(w.bench.read(reg::RDR), 0xA6);
}

/// RM table 29-5: a parity error is no wake-up.
#[test]
fn a_parity_error_alone_does_not_wake_the_chip() {
    let mut w = wired(Clock::Lsi);
    w.bench.set(reg::BRR, BRR_9600).set(reg::CR1, UE | UESM | RE | PCE | PEIE);
    w.stop();
    let start = w.now() + Time::from_ms(1);
    w.send(0x01, 8, start, BAUD_9600);
    w.after(Time::from_ms(4));
    assert!(!w.is_awake());
    assert_eq!(w.bench.read(reg::ISR) & (RXNE | PE), RXNE | PE);
}

/// RM sections 29.2.13.1 and 29.4.1: what has to be so before Stop mode.
#[test]
fn stop_mode_needs_a_quiet_lpuart_on_a_low_speed_clock() {
    let on = UE | UESM | RE | TE | RXNEIE;
    for (clock, cr3, sends, masked, fault) in [
        (Clock::Pclk, 0, false, false, "PCLK or SYSCLK"),
        (Clock::Sysclk, 0, false, false, "PCLK or SYSCLK"),
        (Clock::Lsi, DMAR, false, false, "DMAR"),
        (Clock::Lsi, 0, true, false, "during a frame"),
        (Clock::Lsi, 0, false, true, "line of EXTI masked"),
    ] {
        let mut w = wired(clock);
        w.bench.set(reg::BRR, BRR_9600).set(reg::CR3, cr3).set(reg::CR1, on);
        w.after(Time::from_ms(2));
        if sends {
            w.bench.set(reg::TDR, 0x55);
        }
        if masked {
            w.bench.mcu.write(EXTI_IMR, Size::Word, 0).unwrap();
            w.bench.mcu.write(EXTI_EMR, Size::Word, 0).unwrap();
        }
        w.firmware_load();
        w.bench.mcu.write(0x2000_0000, Size::Word, 1).unwrap();
        let end = w.now() + Time::from_us(100);
        let text = w.bench.mcu.advance_to(end).unwrap_err().to_string();
        assert!(text.contains(fault), "{text}");
    }
}
