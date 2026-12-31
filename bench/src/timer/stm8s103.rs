//! The STM8S103's TIM2, which counts fMASTER, 16 MHz.

use microsim_asm::stm8_asm;
use microsim_core::param::Param;
use microsim_core::peripheral::Size;
use microsim_loader::ihex_parse;
use microsim_stm8::chip::Config;
use microsim_stm8::stm8s103::{Standalone, device};

use super::{idle as run_idle, pwm as run_pwm};
use crate::benchmark::Run;

fn chip(hex: &str) -> Standalone {
    let config = Config::new(device()).skip_start_up().params(Param::Typical);
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&ihex_parse(hex).unwrap()).unwrap();
    mcu
}

/// TIM2_CH1, on PD4.
pub fn pwm() -> Run {
    run_pwm(chip(PWM), "PD4", 16_000_000, 1000)
}

pub fn idle() -> Run {
    // TIM2_CNTR, whose high byte latches the low one.
    run_idle(chip(IDLE), |mcu| {
        let [high, low] = [0x530C, 0x530D].map(|address| mcu.read(address, Size::Byte).unwrap());
        high << 8 | low
    })
}

const PWM: &str = stm8_asm!(
    "
        int start
    start:
        clr 0x50C6              ; CLK_CKDIVR: 16 MHz
        mov 0x5307, #0x68       ; TIM2_CCMR1: PWM mode 1, OC1PE
        mov 0x530A, #0x01       ; TIM2_CCER1: CC1E
        mov 0x530F, #0x03       ; TIM2_ARR = 999
        mov 0x5310, #0xE7
        mov 0x5311, #0x00       ; TIM2_CCR1 = 250
        mov 0x5312, #0xFA
        mov 0x5306, #0x01       ; TIM2_EGR: UG
        mov 0x5300, #0x01       ; TIM2_CR1: CEN
    sleep:
        wfi
        jra sleep
    "
);

const IDLE: &str = stm8_asm!(
    "
        int start
    start:
        clr 0x50C6              ; CLK_CKDIVR: 16 MHz
        mov 0x5300, #0x01       ; TIM2_CR1: CEN
    sleep:
        wfi
        jra sleep
    "
);
