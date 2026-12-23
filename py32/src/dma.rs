//! The DMA: PY32F030 Reference Manual V1.6 chapter 11.
//!
//! Its registers are the STM32C0's, and so is the model (see
//! [`microsim_stm32::dma`], also for what is not modelled). What differs:
//!
//! - There is no DMAMUX. SYSCFG_CFGR3 picks the request that each channel
//!   serves (section 10.1.3, see [`crate::syscfg`]), and any channel can serve
//!   any. After reset that is the ADC's for all of them.
//! - HTIF does not rise for a block of one item (section 11.3.6).
//! - The arbiter goes by priority alone (section 11.3.2), so a memory-to-memory
//!   transfer holds back the channels below it until its end.
//! - A transfer error disables the channel (section 11.3.5), and nothing keeps
//!   firmware from enabling it again with TEIF still set.
// TODO: measure on hardware: the cycles of a transfer, for which the manual has
// no numbers and the model takes the STM32's, whether a memory-to-memory
// transfer really holds back other channels, and whether a stopped channel can
// resume without a new DMA_CNDTRx, which the model refuses.

pub use microsim_stm32::dma::REGISTERS;
use microsim_stm32::dma::{Traits, add_with};
use microsim_stm32::dmamux::request_of;
use microsim_stm32::{Context, Description, PeripheralDescription};

const TRAITS: Traits = Traits {
    half: |items| if items == 1 { 0 } else { items.div_ceil(2) },
    alternates: false,
    error_locks: false,
    extra_pwr_cycles: |_, _| 0,
};

/// The requests by their numbers in SYSCFG_CFGR3 (section 10.1.3): the
/// peripheral, and which of its requests. None is reserved.
///
/// Table 11-3 also lists TIM3_CH2, which has no number. Puya's HAL has none
/// either.
const REQUESTS: [Option<(&str, &str)>; 28] = [
    Some(("ADC", "")),
    Some(("SPI1", "TX")),
    Some(("SPI1", "RX")),
    Some(("SPI2", "TX")),
    Some(("SPI2", "RX")),
    Some(("USART1", "TX")),
    Some(("USART1", "RX")),
    Some(("USART2", "TX")),
    Some(("USART2", "RX")),
    Some(("I2C", "TX")),
    Some(("I2C", "RX")),
    Some(("TIM1", "CH1")),
    Some(("TIM1", "CH2")),
    Some(("TIM1", "CH3")),
    Some(("TIM1", "CH4")),
    Some(("TIM1", "COM")),
    Some(("TIM1", "UP")),
    Some(("TIM1", "TRGI")),
    Some(("TIM3", "CH1")),
    Some(("TIM3", "CH3")),
    Some(("TIM3", "CH4")),
    Some(("TIM3", "TRGI")),
    Some(("TIM3", "UP")),
    None,
    Some(("TIM16", "CH1")),
    Some(("TIM16", "UP")),
    Some(("TIM17", "CH1")),
    Some(("TIM17", "UP")),
];

/// The number in SYSCFG_CFGR3 of a peripheral's request.
pub(crate) fn request(peripheral: &str, request: &str) -> u32 {
    let number = REQUESTS.iter().position(|&known| known == Some((peripheral, request)));
    number.expect("the peripheral has the request") as u32
}

/// The requests that SYSCFG_CFGR3 has on `chip`, one bit each. The numbers of
/// peripherals that it lacks are reserved.
pub(crate) fn requests(chip: &Description) -> u32 {
    let has = |peripheral| chip.peripheral(peripheral).is_some();
    std::iter::zip(0.., REQUESTS)
        .filter(|(_, request)| request.is_some_and(|(peripheral, _)| has(peripheral)))
        .fold(0, |requests, (number, _)| requests | 1 << number)
}

/// Add the DMA.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    cx.shared.dma.lines = vec![Some(0); 3];
    let signals = REQUESTS.iter().map(|request| {
        request.map(|(peripheral, request)| match request {
            "" => format!("{peripheral}_DMA"),
            request => request_of(peripheral, request),
        })
    });
    let lines = (0..).zip(signals).filter_map(|(number, signal)| Some((number, signal?)));
    add_with(description, chip, cx, lines, TRAITS);
}

#[cfg(test)]
mod tests;
