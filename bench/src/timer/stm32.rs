//! The STM32C031's TIM3, a general-purpose timer that counts 12 MHz, and the
//! STM32U545's LPTIM1, a low-power timer that counts MSIK, 4 MHz.

use microsim_asm::thumb_asm;
use microsim_core::param::Param;
use microsim_core::peripheral::Size;
use microsim_loader::{EM_ARM, elf_parse};
use microsim_stm32::{stm32c031, stm32u545};

use super::{idle, pwm};
use crate::benchmark::Run;

fn stm32c031(elf: &[u8]) -> stm32c031::Standalone {
    let config = stm32c031::Config::new(stm32c031::device()).skip_start_up();
    let config = config.params(Param::Typical);
    let mut mcu = stm32c031::Standalone::new(config).unwrap();
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    mcu
}

/// TIM3_CH1, on PA6.
pub fn tim3_pwm() -> Run {
    pwm(stm32c031(TIM3_PWM), "PA6", 12_000_000, 1000)
}

pub fn tim3_idle() -> Run {
    // TIM3_CNT
    idle(stm32c031(TIM3_IDLE), |mcu| mcu.read(0x4000_0424, Size::Word).unwrap())
}

/// LPTIM1_CH1, on PB2.
pub fn lptim1_pwm() -> Run {
    let config = stm32u545::Config::new(stm32u545::device()).skip_start_up();
    let config = config.params(Param::Typical);
    let mut mcu = stm32u545::Standalone::new(config).unwrap();
    mcu.load(&elf_parse(LPTIM1_PWM, EM_ARM).unwrap()).unwrap();
    pwm(mcu, "PB2", 4_000_000, 1000)
}

const TIM3_PWM: &[u8] = thumb_asm!(
    "
        .p2align 2
        .word 0x20000400, reset
        .thumb_func
    reset:
        ldr r0, =0x40021034     @ RCC_IOPENR: GPIOA
        movs r1, #1
        str r1, [r0]
        movs r1, #2
        str r1, [r0, #0x08]     @ RCC_APBENR1: TIM3
        ldr r4, =0x50000000     @ GPIOA
        ldr r1, =0x01000000
        str r1, [r4, #0x20]     @ AFRL: PA6 AF1
        ldr r1, [r4]            @ MODER: PA6 alternate
        ldr r2, =0x1000
        bics r1, r2
        str r1, [r4]
        ldr r3, =0x40000400     @ TIM3
        movs r1, #0x68
        str r1, [r3, #0x18]     @ CCMR1: PWM mode 1, OC1PE
        movs r1, #1
        str r1, [r3, #0x20]     @ CCER: CC1E
        ldr r1, =999
        str r1, [r3, #0x2C]     @ ARR
        movs r1, #250
        str r1, [r3, #0x34]     @ CCR1
        movs r1, #1
        str r1, [r3, #0x14]     @ EGR: UG
        str r1, [r3]            @ CR1: CEN
    1:  wfi
        b 1b
    "
);

const TIM3_IDLE: &[u8] = thumb_asm!(
    "
        .p2align 2
        .word 0x20000400, reset
        .thumb_func
    reset:
        ldr r0, =0x4002103C     @ RCC_APBENR1: TIM3
        movs r1, #2
        str r1, [r0]
        ldr r3, =0x40000400     @ TIM3
        movs r1, #1
        str r1, [r3]            @ CR1: CEN
    1:  wfi
        b 1b
    "
);

const LPTIM1_PWM: &[u8] = thumb_asm!(
    cpu = "cortex-m33",
    "
        .p2align 2
        .word 0x20000400, reset
        .thumb_func
    reset:
        ldr r0, =0x46020C00     @ RCC
        ldr r1, [r0, #0x8C]
        orr r1, r1, #2
        str r1, [r0, #0x8C]     @ AHB2ENR1: GPIOB
        ldr r1, [r0, #0xA8]
        orr r1, r1, #0x800
        str r1, [r0, #0xA8]     @ APB3ENR: LPTIM1
        ldr r4, =0x42020400     @ GPIOB
        mov r1, #0x100
        str r1, [r4, #0x20]     @ AFRL: PB2 AF1
        ldr r1, [r4]
        bic r1, r1, #0x10
        str r1, [r4]            @ MODER: PB2 alternate
        ldr r3, =0x46004400     @ LPTIM1
        movs r1, #2
        str r1, [r3, #0x2C]     @ CCMR1: CC1E
        movs r1, #1
        str r1, [r3, #0x10]     @ CR: ENABLE
        movw r1, #999
        str r1, [r3, #0x18]     @ ARR
        movw r1, #749
        str r1, [r3, #0x14]     @ CCR1: low up to it
    1:  ldr r1, [r3]            @ ISR
        and r1, r1, #0x18
        cmp r1, #0x18           @ ARROK and CMP1OK
        bne 1b
        movs r1, #5
        str r1, [r3, #0x10]     @ CR: CNTSTRT
    2:  wfi
        b 2b
    "
);
