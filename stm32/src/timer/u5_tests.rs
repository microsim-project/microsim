//! Tests of the timers of the STM32U545, on the whole chip, for what differs
//! from the other series: RM0456 rev 7 chapters 54 to 57.

use microsim_core::Lines;
use microsim_core::sim::Time;

use super::*;
use crate::rcc::u5::pll_tests::at_160_mhz;
use crate::rcc::u5::tests::{chip, pass, refusal_of};
use crate::stm32u545::Standalone;

const RCC: u32 = 0x4602_0C00;
const RCC_CFGR2: u32 = RCC + 0x20;
/// RCC_APB1ENR1 and its bits, section 11.8.33.
const APB1ENR1: u32 = 0x9C;

/// A timer, by its base (table 6), the offset and the bit of its RCC enable
/// bit (sections 11.8.33 and 11.8.35) and its first interrupt (table 186).
#[derive(Clone, Copy)]
struct Timer {
    name: &'static str,
    base: u32,
    enable: (u32, u32),
    irq: u32,
}

const fn timer(name: &'static str, base: u32, enable: (u32, u32), irq: u32) -> Timer {
    Timer { name, base, enable, irq }
}

const TIM6: Timer = timer("TIM6", 0x4000_1000, (APB1ENR1, 4), 49);
const TIM7: Timer = timer("TIM7", 0x4000_1400, (APB1ENR1, 5), 50);

impl Timer {
    /// Clock the timer.
    fn enable(self, mcu: &mut Standalone) {
        let (offset, bit) = self.enable;
        let enabled = mcu.read(RCC + offset, Size::Word).unwrap();
        mcu.write(RCC + offset, Size::Word, enabled | 1 << bit).unwrap();
    }

    fn write(
        self,
        mcu: &mut Standalone,
        offset: u32,
        value: u32,
    ) -> Result<(), microsim_core::Fault> {
        mcu.write(self.base + offset, Size::Word, value)
    }

    fn set(self, mcu: &mut Standalone, registers: &[(u32, u32)]) {
        for &(offset, value) in registers {
            self.write(mcu, offset, value).unwrap();
        }
    }

    fn read(self, mcu: &mut Standalone, offset: u32) -> u32 {
        mcu.read(self.base + offset, Size::Word).unwrap()
    }

    /// Whether the timer refuses `value` at `offset` with `what`.
    #[track_caller]
    fn refuses(self, mcu: &mut Standalone, offset: u32, value: u32, what: &'static str) {
        assert_eq!(self.write(mcu, offset, value), refusal_of(self.name, what), "{value:#x}");
    }
}

fn interrupts(mcu: &mut Standalone) -> Lines {
    *mcu.chip.io.interrupts(mcu.cycles())
}

/// RM0456 rev 7 sections 57.3.4 and 57.3.11, and table 186.
#[test]
fn the_basic_timers_of_the_u545_interrupt_at_160_mhz() {
    for timer in [TIM6, TIM7] {
        let mut mcu = at_160_mhz();
        timer.enable(&mut mcu);
        // 160 MHz / 16 / 1000 is 10 kHz.
        timer.set(
            &mut mcu,
            &[
                (reg::PSC, 15),
                (reg::ARR, 999),
                (reg::EGR, UG),
                (reg::SR, 0),
                (reg::DIER, UIE),
                (reg::CR1, CEN),
            ],
        );
        for _ in 0..3 {
            pass(&mut mcu, Time::from_us(99));
            assert_eq!(interrupts(&mut mcu), Lines::NONE);
            pass(&mut mcu, Time::from_us(1) + Time::from_ns(100));
            assert_eq!(interrupts(&mut mcu), Lines::line(timer.irq));
            timer.set(&mut mcu, &[(reg::SR, 0)]);
        }
    }
}

/// RM0456 rev 7 section 11.4.15: with an APB prescaler other than 1, the timer
/// clock is "twice (×2) the APB domain frequency".
#[test]
fn a_timer_of_the_u545_runs_at_twice_a_divided_pclk1() {
    // PPRE1, section 11.8.9, and the timer's clock in kHz.
    for (ppre1, khz) in [(0, 4000), (0b100, 4000), (0b101, 2000), (0b110, 1000), (0b111, 500)] {
        let mut mcu = chip();
        mcu.write(RCC_CFGR2, Size::Word, ppre1 << 4).unwrap();
        TIM6.enable(&mut mcu);
        TIM6.set(&mut mcu, &[(reg::CR1, CEN)]);
        pass(&mut mcu, Time::from_ms(1));
        assert!(TIM6.read(&mut mcu, reg::CNT).abs_diff(khz) <= 1, "{ppre1:03b}");
    }
}

/// RM0456 rev 7 section 57.3.4: DITHEN has "the actual ARR value slightly
/// changed" over 16 periods, and only then is ARR 20 bits (section 57.4.8).
#[test]
fn dithering_is_refused() {
    let mut mcu = chip();
    TIM6.enable(&mut mcu);
    TIM6.refuses(&mut mcu, reg::CR1, 1 << 12, "a timer's dithering mode (TIMx_CR1 DITHEN)");
    TIM6.refuses(&mut mcu, reg::ARR, 1 << 16, "a reserved bit of TIMx_ARR");
}

/// RM0456 rev 7 section 57.4: "The peripheral registers can be accessed by
/// half-words (16-bit) or words (32-bit)." What the bridge makes of the upper
/// half of ARR, which has bits for dithering, is not said.
#[test]
fn a_timer_of_the_u545_takes_half_words_where_the_upper_half_is_reserved() {
    let mut mcu = chip();
    TIM6.enable(&mut mcu);
    for (offset, value) in [(reg::PSC, 0x1234), (reg::CNT, 0x4321), (reg::CR1, ARPE)] {
        mcu.write(TIM6.base + offset, Size::Half, value).unwrap();
        assert_eq!(TIM6.read(&mut mcu, offset), value);
    }
    let half = mcu.write(TIM6.base + reg::ARR, Size::Half, 0x1234);
    assert_eq!(half, refusal_of("TIM6", HALF_OF_32_BITS));
}
