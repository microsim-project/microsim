//! SYSCFG_ITLINEx tests, on a whole STM32C031 whose core sleeps while the test
//! reads and writes registers, as a debugger would. Each source is made to
//! request its interrupt as firmware would, and the NVIC leaves it pending,
//! as no line is enabled there.
//!
//! RM0490 rev 6 sections 9.1.4 to 9.1.30. A bit is taken to be set while its
//! source requests the line, with its flag and the flag's interrupt enable
//! both set. The manual says only "set by hardware when there is
//! corresponding interrupt request pending", which could also mean the flag
//! alone. No hardware test settles which.

use microsim_arm::mcu::Standalone;
use microsim_asm::thumb_asm;
use microsim_core::sim::Stop;
use microsim_core::sim::net::{Drive, Electrical};
use microsim_core::{ComponentFault, Fault};
use microsim_loader::{EM_ARM, parse_elf};

use super::*;
use crate::stm32c031::{Config, device};
use crate::testing::in_u1;
use crate::{dma, exti, i2c, rtc, spi, timer, usart, wwdg};

const SYSCFG: u32 = 0x4001_0000;
const RCC_IOPENR: u32 = 0x4002_1034;
const RCC_AHBENR: u32 = 0x4002_1038;
const RCC_APBENR1: u32 = 0x4002_103C;
const RCC_APBENR2: u32 = 0x4002_1040;
const RCC_CSR1: u32 = 0x4002_105C;
const GPIOB: u32 = 0x5000_0400;

// Bases from RM0490 rev 6 table 7.
const TIM1: u32 = 0x4001_2C00;
const TIM3: u32 = 0x4000_0400;
const TIM14: u32 = 0x4000_2000;
const TIM16: u32 = 0x4001_4400;
const TIM17: u32 = 0x4001_4800;
const USART1: u32 = 0x4001_3800;
const USART2: u32 = 0x4000_4400;
const SPI1: u32 = 0x4001_3000;
const I2C1: u32 = 0x4000_5400;
const DMA1: u32 = 0x4002_0000;
const WWDG: u32 = 0x4000_2C00;
const RTC: u32 = 0x4000_2800;
const EXTI: u32 = 0x4002_1800;

/// Sleeps in a WFI loop.
const SLEEP: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        wfi
        b main
    "
);

struct Bench {
    mcu: Standalone,
}

/// A C031 with SYSCFG and every peripheral of the tests clocked: DMA1 in
/// RCC_AHBENR, TIM3, RTC, WWDG, USART2 and I2C1 in RCC_APBENR1, and SYSCFG,
/// TIM1, SPI1, USART1, TIM14, TIM16 and TIM17 in RCC_APBENR2 (RM0490 rev 6
/// sections 6.4.13 to 6.4.15).
fn bench() -> Bench {
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
    mcu.load(&parse_elf(SLEEP, EM_ARM).unwrap()).unwrap();
    let mut b = Bench { mcu };
    b.set(RCC_AHBENR, 1);
    b.set(RCC_APBENR1, 1 << 1 | 1 << 10 | 1 << 11 | 1 << 17 | 1 << 21);
    b.set(RCC_APBENR2, 1 | 1 << 11 | 1 << 12 | 1 << 14 | 1 << 15 | 1 << 17 | 1 << 18);
    b
}

impl Bench {
    fn read(&mut self, addr: u32) -> u32 {
        self.mcu.read(addr, Size::Word).unwrap()
    }

    fn write(&mut self, addr: u32, value: u32) -> &mut Self {
        self.mcu.write(addr, Size::Word, value).unwrap();
        self
    }

    /// Set `bits` of the register at `addr`.
    fn set(&mut self, addr: u32, bits: u32) -> &mut Self {
        let value = self.read(addr);
        self.write(addr, value | bits)
    }

    /// Let the chip run for `cycles`.
    fn run(&mut self, cycles: u64) -> &mut Self {
        let time = self.mcu.time_of_cycle(self.mcu.cycles() + cycles);
        assert_eq!(self.mcu.advance_to(time), Ok(Stop::Deadline));
        self
    }

    /// SYSCFG_ITLINEx of interrupt line `line`.
    fn itline(&mut self, line: u32) -> Result<u32, Fault> {
        self.mcu.read(SYSCFG + reg::ITLINE0 + 4 * line, Size::Word)
    }

    /// Set the update flag UIF of the timer at `base` with UG, with its
    /// interrupt enabled if `enabled`.
    fn update(&mut self, base: u32, enabled: bool) -> &mut Self {
        self.write(base + timer::reg::DIER, if enabled { timer::UIE } else { 0 });
        self.write(base + timer::reg::EGR, timer::UG).run(10)
    }
}

/// A timer's update requests the timer's line, which its ITLINE shows at bit
/// 0: TIM3, TIM14, TIM16 and TIM17.
///
/// RM0490 rev 6 sections 9.1.20, 9.1.21, 9.1.23 and 9.1.24.
#[test]
fn a_timer_update_shows_in_the_timer_line() {
    for (base, line) in [(TIM3, 16), (TIM14, 19), (TIM16, 21), (TIM17, 22)] {
        let mut b = bench();
        assert_eq!(b.itline(line), Ok(0), "line {line}");
        b.update(base, true);
        assert_eq!(b.itline(line), Ok(1), "line {line}");
    }
}

/// TIM1's capture/compare flags request line 14, which ITLINE14 shows at bit
/// 0 as TIM1_CC.
///
/// RM0490 rev 6 section 9.1.18.
#[test]
fn a_tim1_compare_shows_in_itline14() {
    let mut b = bench();
    assert_eq!(b.itline(14), Ok(0));
    b.write(TIM1 + timer::reg::DIER, timer::CC1IE);
    b.write(TIM1 + timer::reg::EGR, timer::CC1G).run(10);
    assert_eq!(b.itline(14), Ok(1));
}

/// A bit needs the source's interrupt enable as well as its flag, and clears
/// with the flag.
///
/// RM0490 rev 6 section 9.1.4: "cleared by resetting the interrupt source
/// flags in the peripheral registers".
#[test]
fn a_bit_needs_the_flag_and_its_enable_and_clears_with_the_flag() {
    let mut b = bench();
    b.update(TIM3, false);
    assert_eq!(b.read(TIM3 + timer::reg::SR) & timer::UIF, timer::UIF);
    assert_eq!(b.itline(16), Ok(0), "UIF without UIE");
    b.write(TIM3 + timer::reg::DIER, timer::UIE).run(10);
    assert_eq!(b.itline(16), Ok(1));
    b.write(TIM3 + timer::reg::SR, 0).run(10);
    assert_eq!(b.itline(16), Ok(0), "UIF cleared");
}

/// A USART's empty transmit buffer, with TXEIE, requests its line, which its
/// ITLINE shows at bit 0: USART1 and USART2.
///
/// RM0490 rev 6 sections 9.1.29 and 9.1.30.
#[test]
fn a_usart_shows_in_its_line() {
    for (base, line) in [(USART1, 27), (USART2, 28)] {
        let mut b = bench();
        b.write(base + usart::reg::BRR, 104);
        b.write(base + usart::reg::CR1, usart::UE | usart::TE).run(10);
        assert_eq!(b.itline(line), Ok(0), "line {line}");
        b.write(base + usart::reg::CR1, usart::UE | usart::TE | usart::TXEIE).run(10);
        assert_eq!(b.itline(line), Ok(1), "line {line}");
    }
}

/// SPI1's empty transmit buffer, with TXEIE, requests line 25, which
/// ITLINE25 shows at bit 0.
///
/// RM0490 rev 6 section 9.1.27.
#[test]
fn spi1_shows_in_itline25() {
    let mut b = bench();
    let cr1 = spi::MSTR | spi::SSM | spi::SSI | spi::SPE;
    b.write(SPI1 + spi::reg::CR1, cr1).run(10);
    assert_eq!(b.itline(25), Ok(0));
    b.set(SPI1 + spi::reg::CR2, spi::TXEIE).run(10);
    assert_eq!(b.itline(25), Ok(1));
}

/// I2C1's NACK, with NACKIE, requests line 23, which ITLINE23 shows at bit 0:
/// here an address nobody acknowledges on a bus with pull-ups on PB6 and PB7.
///
/// RM0490 rev 6 section 9.1.25.
#[test]
fn i2c1_shows_in_itline23() {
    let mut b = bench();
    let bench = b.mcu.sim.add_component("bench", None);
    b.mcu.sim.set_rails(bench, b.mcu.rails);
    for pin in ["PB6", "PB7"] {
        let net = b.mcu.pin(pin).unwrap();
        let driver = b.mcu.nets_mut().add_driver(net, bench, Electrical::PLACEHOLDER);
        b.mcu.drive(driver, Drive::PullUp);
    }
    // PB6 and PB7 open-drain at AF6, I2C1's SCL and SDA (DS13867 rev 4 table
    // 14).
    b.write(RCC_IOPENR, 0b10);
    let moder = b.read(GPIOB);
    b.write(GPIOB, moder & !(0xF << 12) | 0b1010 << 12);
    b.write(GPIOB + 0x04, 0b11 << 6).write(GPIOB + 0x20, 0x66 << 24);
    b.write(I2C1 + i2c::reg::TIMINGR, 0x2042_1213);
    b.write(I2C1 + i2c::reg::CR1, i2c::PE | i2c::NACKIE).run(10);
    assert_eq!(b.itline(23), Ok(0));
    b.write(I2C1 + i2c::reg::CR2, 0x21 << 1 | 1 << 16 | i2c::AUTOEND | i2c::START);
    let nacked = (0..1000).any(|_| b.run(100).read(I2C1 + i2c::reg::ISR) & i2c::NACKF != 0);
    assert!(nacked, "the address is not acknowledged");
    b.run(10);
    assert_eq!(b.itline(23), Ok(1));
}

/// DMA1 channel 1's transfer complete, with TCIE, requests line 9, which
/// ITLINE9 shows at bit 0: here a memory-to-memory transfer of a byte.
///
/// RM0490 rev 6 section 9.1.13.
#[test]
fn dma1_channel_1_shows_in_itline9() {
    let mut b = bench();
    assert_eq!(b.itline(9), Ok(0));
    b.write(DMA1 + dma::reg::CPAR, 0x2000_0100).write(DMA1 + dma::reg::CMAR, 0x2000_0200);
    b.write(DMA1 + dma::reg::CNDTR, 1);
    b.write(DMA1 + dma::reg::CCR, dma::MEM2MEM | dma::TCIE | dma::EN).run(10);
    assert_eq!(b.itline(9), Ok(1));
}

/// The WWDG's early wakeup flag, with EWI, requests line 0, which ITLINE0
/// shows at bit 0: here as the counter reaches 0x40, a step of PCLK / 4096
/// after it is started at 0x41.
///
/// RM0490 rev 6 sections 9.1.4 and 23.5.3.
#[test]
fn the_wwdg_shows_in_itline0() {
    let mut b = bench();
    b.write(WWDG + wwdg::reg::CFR, wwdg::EWI | 0x7F);
    b.write(WWDG + wwdg::reg::CR, wwdg::WDGA | 0x41).run(4000);
    assert_eq!(b.itline(0), Ok(0));
    b.run(200);
    assert_eq!(b.itline(0), Ok(1));
}

/// The RTC's alarm A, with ALRAIE, requests line 2, which ITLINE2 shows at
/// bit 1: here with every field masked, so that it matches each second, and
/// a second of four LSI edges.
///
/// RM0490 rev 6 sections 9.1.6 and 24.6.14.
#[test]
fn the_rtc_alarm_shows_at_bit_1_of_itline2() {
    let mut b = bench();
    // RTCSEL at the LSI, and RTCEN (RM0490 rev 6 section 6.4.25).
    b.write(RCC_CSR1, 0b10 << 8 | 1 << 15);
    b.write(RTC + rtc::reg::WPR, rtc::KEY1).write(RTC + rtc::reg::WPR, rtc::KEY2);
    b.write(RTC + rtc::reg::ICSR, rtc::INIT).run(3000);
    // PREDIV_A = 0 and PREDIV_S = 3, and the calendar at its reset value,
    // 00:00:00 on Monday 1 January 2000 (section 24.6.2).
    b.write(RTC + rtc::reg::PRER, 3);
    b.write(RTC + rtc::reg::TR, 0).write(RTC + rtc::reg::DR, 0x0000_2101);
    b.write(RTC + rtc::reg::ICSR, 0);
    let masked = rtc::MSK1 | rtc::MSK2 | rtc::MSK3 | rtc::MSK4;
    b.write(RTC + rtc::reg::ALRMAR, masked);
    b.write(RTC + rtc::reg::CR, rtc::ALRAE | rtc::ALRAIE);
    assert_eq!(b.itline(2), Ok(0));
    b.run(20 * 375);
    assert_eq!(b.read(RTC + rtc::reg::SR) & rtc::ALRAF, rtc::ALRAF);
    assert_eq!(b.itline(2), Ok(1 << 1));
}

/// The sources of lines 3, 4, 11 and 12 cannot request them in the model:
/// FLASH and RCC refuse their interrupt enables, the DMAMUX's overrun flags
/// never rise, and the ADC has no model. Their ITLINEs read 0.
///
/// RM0490 rev 6 sections 9.1.7, 9.1.8, 9.1.15 and 9.1.16.
#[test]
fn the_lines_whose_sources_cannot_request_them_read_0() {
    let mut b = bench();
    for line in [3, 4, 11, 12] {
        assert_eq!(b.itline(line), Ok(0), "line {line}");
    }
}

/// The STM32C031 has no ITLINE register of a line without a source, which its
/// description leaves out: a read of one faults.
///
/// RM0490 rev 6 sections 9.1.4 to 9.1.30 give ITLINE1, 8, 15, 20, 24 and 26
/// only for other parts of the series, and no ITLINE17 or ITLINE18.
#[test]
fn an_itline_that_the_chip_lacks_faults() {
    let mut b = bench();
    for line in [1, 8, 15, 17, 18, 20, 24, 26, 29, 31] {
        assert!(b.itline(line).is_err(), "line {line}");
    }
}

/// The ITLINE registers are read-only.
///
/// RM0490 rev 6 section 9.1.4: "All bits in those registers are read only".
#[test]
fn a_write_to_an_itline_is_refused() {
    let mut b = bench();
    let fault = ComponentFault::Peripheral {
        peripheral: "SYSCFG".into(),
        fault: PeripheralFault::Unmodelled {
            what: "a write to SYSCFG_ITLINEx, which is read-only",
        },
    };
    assert_eq!(b.mcu.write(SYSCFG + reg::ITLINE0, Size::Word, 0), Err(in_u1(fault)));
}

/// Each pending EXTI line shows in the ITLINE of its group: EXTI0 and 1 at
/// bits 0 and 1 of ITLINE5, EXTI2 and 3 at bits 0 and 1 of ITLINE6, and
/// EXTI4 to 15 at bits 0 to 11 of ITLINE7. Here lines 1, 3, 4 and 15 are made
/// pending by EXTI_SWIER1, with EXTI_IMR1 unmasking them.
///
/// RM0490 rev 6 sections 9.1.9 to 9.1.11, and 14.5.3.
#[test]
fn each_pending_exti_line_shows_in_the_itline_of_its_group() {
    let mut b = bench();
    let lines = 1 << 1 | 1 << 3 | 1 << 4 | 1 << 15;
    b.set(EXTI + exti::reg::IMR1, lines);
    for line in [5, 6, 7] {
        assert_eq!(b.itline(line), Ok(0), "line {line}");
    }
    b.write(EXTI + exti::reg::SWIER1, lines).run(10);
    assert_eq!(b.itline(5), Ok(0b10), "EXTI1");
    assert_eq!(b.itline(6), Ok(0b10), "EXTI3");
    assert_eq!(b.itline(7), Ok(1 | 1 << 11), "EXTI4 and EXTI15");
    b.write(EXTI + exti::reg::RPR1, 1 << 4).run(10);
    assert_eq!(b.itline(7), Ok(1 << 11), "EXTI4 cleared");
}

/// DMA1 channels 2 and 3 show at bits 0 and 1 of ITLINE10, each while its
/// transfer complete flag requests the line: here memory-to-memory
/// transfers of a byte.
///
/// RM0490 rev 6 section 9.1.14.
#[test]
fn dma1_channels_2_and_3_show_at_bits_0_and_1_of_itline10() {
    let mut b = bench();
    for (channel, bits) in [(3, 0b10), (2, 0b11)] {
        let at = DMA1 + dma::reg::STRIDE * (channel - 1);
        b.write(at + dma::reg::CPAR, 0x2000_0100).write(at + dma::reg::CMAR, 0x2000_0200);
        b.write(at + dma::reg::CNDTR, 1);
        b.write(at + dma::reg::CCR, dma::MEM2MEM | dma::TCIE | dma::EN).run(10);
        assert_eq!(b.itline(10), Ok(bits), "channel {channel}");
    }
}

/// TIM1's break, update and trigger flags show at bits 3, 2 and 1 of
/// ITLINE13, each while it requests the line: here set with BG, UG and TG.
/// The commutation, at bit 0, is refused by the timer model, so its bit
/// never rises.
///
/// RM0490 rev 6 section 9.1.17.
#[test]
fn tim1_break_update_and_trigger_show_at_bits_3_to_1_of_itline13() {
    let mut b = bench();
    b.write(TIM1 + timer::reg::DIER, timer::UIE | timer::TIE | timer::BIE);
    assert_eq!(b.itline(13), Ok(0));
    b.write(TIM1 + timer::reg::EGR, timer::UG).run(10);
    assert_eq!(b.itline(13), Ok(0b0100), "TIM1_UPD");
    b.write(TIM1 + timer::reg::EGR, timer::TG).run(10);
    assert_eq!(b.itline(13), Ok(0b0110), "TIM1_TRG");
    b.write(TIM1 + timer::reg::EGR, timer::BG).run(10);
    assert_eq!(b.itline(13), Ok(0b1110), "TIM1_BRK");
}
