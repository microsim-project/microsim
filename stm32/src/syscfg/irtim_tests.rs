//! IRTIM tests, on a whole STM32C031 whose core sleeps while the test reads
//! and writes registers, as a debugger would, and looks at IR_OUT on PB9.
//!
//! TIM17's CH1 is the carrier and TIM16's CH1 the envelope after reset. The
//! tests force the channels' outputs high or low, with OC1M at forced active
//! or forced inactive, CC1E and MOE set and CC1P clear (RM0490 rev 6 section
//! 19.6), so that they need no counting.

use microsim_arm::mcu::Standalone;
use microsim_asm::thumb_asm;
use microsim_core::sim::Stop;
use microsim_core::sim::net::Level;
use microsim_loader::{EM_ARM, parse_elf};

use super::*;
use crate::stm32c031::device;

const SYSCFG: u32 = 0x4001_0000;
const RCC_IOPENR: u32 = 0x4002_1034;
const RCC_APBENR1: u32 = 0x4002_103C;
const RCC_APBENR2: u32 = 0x4002_1040;
const GPIOB_MODER: u32 = 0x5000_0400;
const TIM16: u32 = 0x4001_4400;
const TIM17: u32 = 0x4001_4800;
const USART1: u32 = 0x4001_3800;
const USART2: u32 = 0x4000_4400;

// RM0490 rev 6 section 20.6: TIMx_CR1, TIMx_CCMR1, TIMx_CCER, TIMx_PSC,
// TIMx_ARR, TIMx_CCR1 and TIMx_BDTR, with CEN, OC1M's forced inactive,
// forced active and PWM mode 1, CC1E and MOE.
const TIM_CR1: u32 = 0x00;
const TIM_CCMR1: u32 = 0x18;
const TIM_CCER: u32 = 0x20;
const TIM_PSC: u32 = 0x28;
const TIM_ARR: u32 = 0x2C;
const TIM_CCR1: u32 = 0x34;
const TIM_BDTR: u32 = 0x44;
const CEN: u32 = 1 << 0;
const FORCED_INACTIVE: u32 = 0b100 << 4;
const FORCED_ACTIVE: u32 = 0b101 << 4;
const PWM_1: u32 = 0b110 << 4;
const CC1E: u32 = 1 << 0;
const MOE: u32 = 1 << 15;

// RM0490 rev 6 sections 26.8.1 and 26.8.5: USART_CR1 and USART_BRR, with UE
// and TE.
const USART_CR1: u32 = 0x00;
const USART_BRR: u32 = 0x0C;
const UE: u32 = 1 << 0;
const TE: u32 = 1 << 3;

/// IR_MOD's values, RM0490 rev 6 section 9.1.1.
const ENVELOPE_TIM16: u32 = 0b00 << 6;
const ENVELOPE_USART1: u32 = 0b01 << 6;
const ENVELOPE_USART2: u32 = 0b10 << 6;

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

/// An STM32C031 in an LQFP48 with SYSCFG, GPIOB, TIM16, TIM17, USART1 and
/// USART2 clocked, and PB9 in alternate-function mode at AF0, IR_OUT (DS13867
/// rev 4 table 14).
fn bench() -> Bench {
    let mut mcu = Standalone::new(device()).unwrap();
    mcu.load(&parse_elf(SLEEP, EM_ARM).unwrap()).unwrap();
    let mut b = Bench { mcu };
    // RM0490 rev 6 sections 6.4.12 to 6.4.15: GPIOBEN; USART2EN; SYSCFGEN,
    // USART1EN, TIM16EN and TIM17EN.
    b.write(RCC_IOPENR, 1 << 1);
    let apbenr1 = b.mcu.read(RCC_APBENR1, Size::Word).unwrap();
    b.write(RCC_APBENR1, apbenr1 | 1 << 17);
    let apbenr2 = b.mcu.read(RCC_APBENR2, Size::Word).unwrap();
    b.write(RCC_APBENR2, apbenr2 | 1 | 1 << 14 | 1 << 17 | 1 << 18);
    // GPIOB_AFRH resets with PB9 at AF0.
    let moder = b.mcu.read(GPIOB_MODER, Size::Word).unwrap();
    b.write(GPIOB_MODER, moder & !(0b11 << 18) | 0b10 << 18);
    b.settle();
    b
}

impl Bench {
    fn write(&mut self, addr: u32, value: u32) {
        self.mcu.write(addr, Size::Word, value).unwrap();
    }

    /// Let the chip run for a few cycles, for the change to reach the pin.
    fn settle(&mut self) -> &mut Self {
        let cycle = self.mcu.cycles() + 10;
        self.at(cycle)
    }

    /// Let the chip run up to `cycle`.
    fn at(&mut self, cycle: u64) -> &mut Self {
        let time = self.mcu.time_of_cycle(cycle);
        assert_eq!(self.mcu.advance_to(time), Ok(Stop::Deadline));
        self
    }

    /// Set SYSCFG_CFGR1's IR_MOD and IR_POL.
    fn cfgr1(&mut self, value: u32) -> &mut Self {
        self.write(SYSCFG + reg::CFGR1, value);
        self.settle()
    }

    /// Force the output of `timer`'s CH1 high or low.
    fn force(&mut self, timer: u32, high: bool) -> &mut Self {
        self.write(timer + TIM_CCMR1, if high { FORCED_ACTIVE } else { FORCED_INACTIVE });
        self.write(timer + TIM_CCER, CC1E);
        self.write(timer + TIM_BDTR, MOE);
        self.settle()
    }

    /// Enable the transmitter of `usart`, whose TX then idles high.
    fn transmit(&mut self, usart: u32) -> &mut Self {
        self.write(usart + USART_BRR, 104);
        self.write(usart + USART_CR1, UE | TE);
        self.settle()
    }

    fn ir_out(&self) -> Level {
        self.mcu.nets().level(self.mcu.pad("PB9").unwrap())
    }
}

/// IR_OUT is low while both the carrier and the envelope are high, and high
/// otherwise: a NAND gate. AN4834 rev 2 figure 8, for other STM32 series,
/// draws an AND gate instead. RM0490 rev 6 figure 217, which the model
/// follows, draws a NAND gate, and IR_OUT idling high between the bursts. No
/// hardware test settles which the STM32C031 has.
#[test]
fn ir_out_is_low_while_the_carrier_and_the_envelope_are_high() {
    let mut b = bench();
    for (carrier, envelope, level) in [
        (false, false, Level::High),
        (false, true, Level::High),
        (true, false, Level::High),
        (true, true, Level::Low),
    ] {
        b.force(TIM17, carrier).force(TIM16, envelope);
        assert_eq!(b.ir_out(), level, "carrier {carrier}, envelope {envelope}");
    }
}

/// IR_POL inverts IR_OUT. RM0490 rev 6 section 9.1.1 and figure 217.
#[test]
fn ir_pol_inverts_ir_out() {
    let mut b = bench();
    b.cfgr1(ENVELOPE_TIM16 | IR_POL);
    for (carrier, envelope, level) in [
        (false, false, Level::Low),
        (false, true, Level::Low),
        (true, false, Level::Low),
        (true, true, Level::High),
    ] {
        b.force(TIM17, carrier).force(TIM16, envelope);
        assert_eq!(b.ir_out(), level, "carrier {carrier}, envelope {envelope}");
    }
}

/// IR_MOD selects TIM16's CH1, USART1's TX or USART2's TX as the envelope.
/// RM0490 rev 6 section 9.1.1 and chapter 21.
#[test]
fn ir_mod_selects_the_envelope() {
    let mut b = bench();
    b.force(TIM17, true).force(TIM16, false).transmit(USART1).transmit(USART2);
    assert_eq!(b.ir_out(), Level::High, "TIM16's CH1, low");
    b.cfgr1(ENVELOPE_USART1);
    assert_eq!(b.ir_out(), Level::Low, "USART1's TX, idling high");
    b.cfgr1(ENVELOPE_USART2);
    assert_eq!(b.ir_out(), Level::Low, "USART2's TX, idling high");
    b.cfgr1(ENVELOPE_TIM16);
    assert_eq!(b.ir_out(), Level::High, "TIM16's CH1 again");
}

/// An input that is neither high nor low, such as a USART's TX while its
/// transmitter is disabled, leaves IR_OUT at a level nobody knows, unless
/// the other input is low, as a NAND gate's output is then high whatever
/// the input.
#[test]
fn an_input_at_no_known_level_leaves_ir_out_unknown_unless_the_other_is_low() {
    let mut b = bench();
    b.cfgr1(ENVELOPE_USART1).force(TIM17, true);
    assert_eq!(b.ir_out(), Level::Unknown);
    b.force(TIM17, false);
    assert_eq!(b.ir_out(), Level::High);
}

/// With the envelope high, IR_OUT follows the carrier inverted, cycle by
/// cycle: here TIM17 in PWM mode 1 with ARR = 9 and CCR1 = 5, so high for 5
/// cycles in 10 (RM0490 rev 6 section 20.4.10). With the envelope low it
/// stays high.
#[test]
fn ir_out_follows_a_pwm_carrier_while_the_envelope_is_high() {
    let mut b = bench();
    b.force(TIM16, true);
    b.write(TIM17 + TIM_PSC, 0);
    b.write(TIM17 + TIM_ARR, 9);
    b.write(TIM17 + TIM_CCR1, 5);
    b.write(TIM17 + TIM_CCMR1, PWM_1);
    b.write(TIM17 + TIM_CCER, CC1E);
    b.write(TIM17 + TIM_BDTR, MOE);
    b.write(TIM17 + TIM_CR1, CEN);
    b.settle();
    let levels = |b: &mut Bench| {
        let start = b.mcu.cycles();
        (1..=20).map(|cycle| b.at(start + cycle).ir_out()).collect::<Vec<_>>()
    };
    let low = |levels: &[Level]| levels.iter().filter(|&&level| level == Level::Low).count();
    let burst = levels(&mut b);
    assert_eq!(low(&burst), 10, "{burst:?}");
    assert!(burst.iter().all(|&level| level != Level::Unknown), "{burst:?}");
    b.force(TIM16, false);
    let idle = levels(&mut b);
    assert!(idle.iter().all(|&level| level == Level::High), "{idle:?}");
}
