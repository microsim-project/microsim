//! DMA1: reference manual V1.9 chapter 8.
//!
//! Its registers are those of the STM32s' DMA under other names, and so is the
//! model: see [`microsim_stm32::dma`], also for what is not modelled. Each of
//! the seven channels ORs fixed requests of the peripherals, two of which at
//! once are a fault. The arbiter goes by priority alone (section 8.2.1), so a
//! memory-to-memory transfer holds back the channels below it until its end.
//!
//! The manual does not give the cycles of a transfer. The model's are those of
//! the STM32s'.
//!
//! The ports, AFIO, EXTI, the timers, the USART, SPI1, I2C1 and the ADC can be
//! a transfer's source or destination. RCC, the flash's registers and the DMA's
//! own are a fault.
// TODO: measure on hardware: the cycles of a transfer, whether a
// memory-to-memory transfer really holds back other channels, whether a channel
// can be enabled again with TEIF set, as the model has it, or without a new
// DMA_CNTRx after it was stopped, which the model refuses, and whether
// DMA_CNTRx and DMA_PADDRx take a write while EN is set. Section 8.2.1 says no,
// but ch32fun's examples tim1_capture_dma and dma_scheduled_io count on it.

use microsim_stm32::dma::{Traits, add_fixed, reg};
use microsim_stm32::{Context, Description, ModelledRegister, PeripheralDescription};

const TRAITS: Traits = Traits {
    blocks: false,
    // Section 8.2.1 has the flag when the number left "is reduced to less than
    // half of the initial set value", but ch32fun's example dma_gpio writes the
    // first half of its buffer then, as with an STM32, which has it at half.
    // TODO: measure on hardware: after which item HTIF rises, also of an odd
    // number and of one.
    half: |items| items.div_ceil(2),
    alternates: false,
    error_locks: false,
    rewrites_disabled: false,
    // Section 8.3.2 has bits 31:28 read-only. ch32fun's example dma_spi writes
    // all ones.
    clears_all: true,
    extra_pwr_cycles: |_, _| 0,
};

/// The requests of each channel, from channel 1: table 8-2.
const REQUESTS: [&[(&str, &str)]; 7] = [
    &[("ADC1", ""), ("TIM2", "CH3")],
    &[("SPI1", "RX"), ("TIM1", "CH1"), ("TIM2", "UP")],
    &[("SPI1", "TX"), ("TIM1", "CH2")],
    &[("USART1", "TX"), ("TIM1", "CH4"), ("TIM1", "TRIG"), ("TIM1", "COM")],
    &[("USART1", "RX"), ("TIM1", "UP"), ("TIM2", "CH1")],
    &[("I2C1", "TX"), ("TIM1", "CH3")],
    &[("I2C1", "RX"), ("TIM2", "CH2"), ("TIM2", "CH4")],
];

const fn register(name: &'static str, offset: u32) -> ModelledRegister {
    ModelledRegister { name, offset, reset: Some(0) }
}

/// The registers of table 8-3.
pub const REGISTERS: &[ModelledRegister] = &[
    register("INTFR", reg::ISR),
    register("INTFCR", reg::IFCR),
    register("CFGR1", reg::CCR),
    register("CNTR1", reg::CNDTR),
    register("PADDR1", reg::CPAR),
    register("MADDR1", reg::CMAR),
    register("CFGR2", reg::CCR + reg::STRIDE),
    register("CNTR2", reg::CNDTR + reg::STRIDE),
    register("PADDR2", reg::CPAR + reg::STRIDE),
    register("MADDR2", reg::CMAR + reg::STRIDE),
    register("CFGR3", reg::CCR + 2 * reg::STRIDE),
    register("CNTR3", reg::CNDTR + 2 * reg::STRIDE),
    register("PADDR3", reg::CPAR + 2 * reg::STRIDE),
    register("MADDR3", reg::CMAR + 2 * reg::STRIDE),
    register("CFGR4", reg::CCR + 3 * reg::STRIDE),
    register("CNTR4", reg::CNDTR + 3 * reg::STRIDE),
    register("PADDR4", reg::CPAR + 3 * reg::STRIDE),
    register("MADDR4", reg::CMAR + 3 * reg::STRIDE),
    register("CFGR5", reg::CCR + 4 * reg::STRIDE),
    register("CNTR5", reg::CNDTR + 4 * reg::STRIDE),
    register("PADDR5", reg::CPAR + 4 * reg::STRIDE),
    register("MADDR5", reg::CMAR + 4 * reg::STRIDE),
    register("CFGR6", reg::CCR + 5 * reg::STRIDE),
    register("CNTR6", reg::CNDTR + 5 * reg::STRIDE),
    register("PADDR6", reg::CPAR + 5 * reg::STRIDE),
    register("MADDR6", reg::CMAR + 5 * reg::STRIDE),
    register("CFGR7", reg::CCR + 6 * reg::STRIDE),
    register("CNTR7", reg::CNDTR + 6 * reg::STRIDE),
    register("PADDR7", reg::CPAR + 6 * reg::STRIDE),
    register("MADDR7", reg::CMAR + 6 * reg::STRIDE),
];

/// Add DMA1.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_fixed(description, chip, cx, &REQUESTS, TRAITS);
}

#[cfg(test)]
mod tests;
